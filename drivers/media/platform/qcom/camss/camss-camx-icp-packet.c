// SPDX-License-Identifier: GPL-2.0-only
/* CamX ICP packet bounds and firmware memory mappings. */

#include <linux/dma-buf.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"
#include "camss-camx-icp-priv.h"

#define CAMX_ICP_PACKET_LIMIT		SZ_64K
#define CAMX_ICP_MAX_MAPPINGS		32
#define CAMX_ICP_LEGACY_SLOTS		10
#define CAMX_ICP_MAX_BUFFER_SIZE	SZ_32M

#define CAMX_ICP_FW_COMMAND		8
#define CAMX_ICP_GENERIC_COMMAND	9
#define CAMX_ICP_GENERIC_METADATA	1
#define CAMX_ICP_BLOB_MEM_MAP		3
#define CAMX_ICP_BLOB_MEM_UNMAP		4

enum camx_icp_packet_opcode {
	CAMX_ICP_IPE_UPDATE,
	CAMX_ICP_BPS_UPDATE,
	CAMX_ICP_IPE_SETTINGS,
	CAMX_ICP_BPS_SETTINGS,
};

struct camx_icp_mapping {
	struct list_head entry;
	struct cam_crm_buffer *buffer;
	struct camx_icp_map_entry region;
	u32 addr;
	u32 page_size;
};

static_assert(sizeof(struct camx_icp_plane_config) == 256);
static_assert(sizeof(struct camx_icp_patch) == 16);

static void camx_icp_mapping_free(struct camx_icp_device *dev,
				  struct camx_icp_mapping *mapping, bool unmap)
{
	if (unmap)
		camss_icp_session_map(dev->hw, &dev->session, mapping->addr, mapping->page_size, false);
	list_del(&mapping->entry);
	cam_crm_mem_put(mapping->buffer);
	kfree(mapping);
}

void camx_icp_release_mappings(struct camx_icp_device *dev)
{
	struct camx_icp_mapping *mapping, *next;

	list_for_each_entry_safe(mapping, next, &dev->mappings, entry)
		camx_icp_mapping_free(dev, mapping, true);
}

static struct camx_icp_mapping *
camx_icp_find_mapping(const struct list_head *list, const struct camx_icp_map_entry *region)
{
	struct camx_icp_mapping *mapping;

	list_for_each_entry(mapping, list, entry)
		if (mapping->region.handle == region->handle &&
		    mapping->region.offset == region->offset &&
		    mapping->region.size == region->size)
			return mapping;

	return NULL;
}

static int camx_icp_add_maps(struct camx_icp_device *dev, struct cam_crm_memory *mem,
			     const struct camx_icp_map_set *map)
{
	struct camx_icp_mapping *mapping, *next;
	struct cam_crm_dma_view view;
	LIST_HEAD(added);
	unsigned int i, existing = 0;
	int ret;

	list_for_each_entry(mapping, &dev->mappings, entry)
		existing++;
	if (map->count > CAMX_ICP_MAX_MAPPINGS - existing)
		return -ENOSPC;

	for (i = 0; i < map->count; i++) {
		const struct camx_icp_map_entry *region = &map->entries[i];

		if (camx_icp_find_mapping(&dev->mappings, region) ||
		    camx_icp_find_mapping(&added, region)) {
			ret = -EALREADY;
			goto rollback;
		}

		mapping = kzalloc(sizeof(*mapping), GFP_KERNEL_ACCOUNT);
		if (!mapping) {
			ret = -ENOMEM;
			goto rollback;
		}

		mapping->buffer = cam_crm_mem_get(mem, region->handle);
		if (!mapping->buffer) {
			kfree(mapping);
			ret = -ENOENT;
			goto rollback;
		}

		list_add_tail(&mapping->entry, &added);
		mapping->region = *region;
		ret = cam_crm_mem_dma_view(mapping->buffer, CAM_CRM_ICP_DMA_TOKEN,
					    DMA_TO_DEVICE, region->offset, region->size, &view);
		if (ret)
			goto rollback;

		mapping->page_size = PAGE_ALIGN(region->size);
		if (upper_32_bits(view.iova) || !PAGE_ALIGNED(view.iova) ||
		    mapping->page_size > view.dmabuf->size - region->offset) {
			ret = -ERANGE;
			goto rollback;
		}

		ret = camss_icp_session_map(dev->hw, &dev->session, view.iova,
					     mapping->page_size, true);
		if (ret)
			goto rollback;

		mapping->addr = view.iova;
	}
	list_splice_tail(&added, &dev->mappings);

	return 0;

rollback:
	list_for_each_entry_safe_reverse(mapping, next, &added, entry)
		camx_icp_mapping_free(dev, mapping, mapping->addr != 0);
	return ret;
}

static int camx_icp_remove_maps(struct camx_icp_device *dev, const struct camx_icp_map_set *map)
{
	struct camx_icp_mapping *entries[CAMX_ICP_MAX_MAPPINGS];
	unsigned int i, j;
	int first = 0;

	for (i = 0; i < map->count; i++) {
		entries[i] = camx_icp_find_mapping(&dev->mappings, &map->entries[i]);
		if (!entries[i])
			return -ENOENT;
		for (j = 0; j < i; j++)
			if (entries[i] == entries[j])
				return -EINVAL;
	}

	for (i = 0; i < map->count; i++) {
		struct camx_icp_mapping *mapping = entries[i];
		int ret;

		ret = camss_icp_session_map(dev->hw, &dev->session, mapping->addr,
					     mapping->page_size, false);
		if (ret && !first)
			first = ret;
		camx_icp_mapping_free(dev, mapping, false);
	}

	return first;
}

static int camx_icp_stream_settings(struct camx_icp_device *dev,
				    struct cam_crm_memory *mem,
				    const struct camx_icp_packet *packet)
{
	const struct camx_cmd_buf *desc = packet->generic;
	const struct camx_icp_map_set *map;
	const u8 *blob;
	size_t needed;
	u8 *data __free(kfree) = NULL;
	u32 header, type, size;
	int ret;
	unsigned int i;

	if (!desc || packet->firmware || packet->header.num_io_configs ||
	    packet->header.num_patches || atomic_read(&dev->pending) ||
	    desc->length < sizeof(header) + sizeof(*map) || desc->length > PAGE_SIZE)
		return -EINVAL;

	data = kmalloc(desc->length, GFP_KERNEL_ACCOUNT);
	if (!data)
		return -ENOMEM;

	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, desc->length, data);
	if (ret)
		return ret;

	header = get_unaligned_le32(data);
	type = header & 0xff;
	size = header >> 8;
	blob = data + sizeof(header);
	if ((type != CAMX_ICP_BLOB_MEM_MAP && type != CAMX_ICP_BLOB_MEM_UNMAP) ||
	    size != desc->length - sizeof(header)) {
		pr_warn_ratelimited("camss: invalid ICP blob type %u size %u in %u bytes\n",
				    type, size, desc->length);
		return -EINVAL;
	}

	map = (const struct camx_icp_map_set *)blob;
	needed = struct_size(map, entries, map->count);
	/* Version zero also uses a fixed array with a shorter active prefix. */
	if (!map->count || map->count > CAMX_ICP_MAX_MAPPINGS ||
	    needed > size ||
	    (needed != size &&
	     (map->version || size != struct_size(map, entries, CAMX_ICP_LEGACY_SLOTS)))) {
		pr_warn_ratelimited("camss: invalid ICP map version %u count %u in %u bytes\n",
				    map->version, map->count, size);
		return -EINVAL;
	}
	for (i = 0; i < map->count; i++) {
		const struct camx_icp_map_entry *entry = &map->entries[i];

		/* The legacy map flags are unused by the firmware interface. */
		if (entry->handle <= 0 || (map->version && entry->flags) ||
		    !entry->size || entry->size > CAMX_ICP_MAX_BUFFER_SIZE ||
		    !PAGE_ALIGNED(entry->offset)) {
			pr_warn_ratelimited("camss: invalid ICP entry %u of %u offset %u size %u flags %#x\n",
					    i, map->count, entry->offset,
					    entry->size, entry->flags);
			return -EINVAL;
		}
	}

	if (type == CAMX_ICP_BLOB_MEM_MAP)
		return camx_icp_add_maps(dev, mem, map);

	return camx_icp_remove_maps(dev, map);
}

static const void *camx_icp_packet_table(const void *payload, size_t len,
					 u32 offset, u32 count, size_t item_size)
{
	if (!IS_ALIGNED(offset, sizeof(u32)) || offset > len ||
	    array_size(count, item_size) > len - offset)
		return NULL;

	return payload + offset;
}

static int camx_icp_packet_decode(struct camx_icp_packet *parsed,
				  const struct camx_packet *packet)
{
	const void *payload = packet + 1;
	size_t len = packet->size - sizeof(*packet);
	const struct camx_cmd_buf *cmd;
	unsigned int i;

	if (!packet->num_cmd_buf || packet->num_cmd_buf > 2 ||
	    packet->num_io_configs > CAMSS_ICP_IPE_PORTS ||
	    packet->num_patches > CAMX_ICP_MAX_PATCHES)
		return -EINVAL;

	cmd = camx_icp_packet_table(payload, len, packet->cmd_buf_offset,
				    packet->num_cmd_buf, sizeof(*cmd));
	if (!cmd)
		return -EINVAL;
	parsed->io = camx_icp_packet_table(payload, len, packet->io_configs_offset,
					   packet->num_io_configs, sizeof(*parsed->io));
	parsed->patches = camx_icp_packet_table(payload, len, packet->patch_offset,
						packet->num_patches, sizeof(*parsed->patches));
	if (!parsed->io || !parsed->patches)
		return -EINVAL;

	for (i = 0; i < packet->num_cmd_buf; i++) {
		if (!cmd[i].handle || cmd[i].length > cmd[i].size ||
		    !IS_ALIGNED(cmd[i].offset | cmd[i].length, sizeof(u32)))
			return -EINVAL;
		if (cmd[i].type == CAMX_ICP_FW_COMMAND && !parsed->firmware)
			parsed->firmware = &cmd[i];
		else if (cmd[i].type == CAMX_ICP_GENERIC_COMMAND &&
			 cmd[i].metadata == CAMX_ICP_GENERIC_METADATA && !parsed->generic)
			parsed->generic = &cmd[i];
		else
			return -EINVAL;
	}

	parsed->header = *packet;
	return 0;
}

int camx_icp_configure(struct camx_icp_device *dev, struct cam_crm_memory *mem,
		       const struct cam_config_dev_cmd *config)
{
	struct camx_icp_packet parsed = {};
	struct camx_packet header, *snapshot;
	bool bps = dev->session.engine == CAMSS_ICP_BPS;
	u8 opcode;
	int ret;

	if (config->packet_handle > U32_MAX || !IS_ALIGNED(config->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, config->packet_handle, config->offset, sizeof(header),
			       sizeof(header), &header);
	if (ret)
		return ret;
	if (header.size < sizeof(header) || header.size > CAMX_ICP_PACKET_LIMIT)
		return -EINVAL;

	snapshot = kvmalloc(header.size, GFP_KERNEL_ACCOUNT);
	if (!snapshot)
		return -ENOMEM;

	ret = camss_camx_read(mem, config->packet_handle, config->offset, header.size,
			       header.size, snapshot);
	if (ret)
		goto free;
	if (snapshot->size != header.size) {
		ret = -EINVAL;
		goto free;
	}

	ret = camx_icp_packet_decode(&parsed, snapshot);
	if (ret)
		goto free;
	opcode = snapshot->op_code;
	if (opcode == (bps ? CAMX_ICP_BPS_SETTINGS : CAMX_ICP_IPE_SETTINGS))
		ret = camx_icp_stream_settings(dev, mem, &parsed);
	else if (opcode == (bps ? CAMX_ICP_BPS_UPDATE : CAMX_ICP_IPE_UPDATE))
		ret = camx_icp_queue_frame(dev, mem, &parsed);
	else
		ret = -EINVAL;

free:
	kvfree(snapshot);
	return ret;
}
