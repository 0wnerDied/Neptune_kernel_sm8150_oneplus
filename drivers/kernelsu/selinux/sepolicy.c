// SPDX-License-Identifier: GPL-2.0-only
#include "ss/avtab.h"
#include "ss/constraint.h"
#include "ss/ebitmap.h"
#include "ss/hashtab.h"
#include "ss/policydb.h"
#include "ss/services.h"
#include <linux/gfp.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "sepolicy.h"
#include "klog.h" // IWYU pragma: keep
#include "ss/symtab.h"

#define KSU_SUPPORT_ADD_TYPE

//////////////////////////////////////////////////////
// Declaration
//////////////////////////////////////////////////////

static struct avtab_node *get_avtab_node(struct policydb *db,
					 struct avtab_key *key,
					 struct avtab_extended_perms *xperms);

static bool is_redundant_avtab_node(struct avtab_node *node);

static bool remove_avtab_node(struct policydb *db, struct avtab_node *node);

static bool add_rule(struct policydb *db, const char *s, const char *t,
		     const char *c, const char *p, int effect, bool invert);

static bool add_rule_raw(struct policydb *db, struct type_datum *src,
			 struct type_datum *tgt, struct class_datum *cls,
			 struct perm_datum *perm, int effect, bool invert);

static void add_xperm_rule_raw(struct policydb *db, struct type_datum *src,
			       struct type_datum *tgt, struct class_datum *cls,
			       u16 low, uint16_t high, int effect, bool invert);
static bool add_xperm_rule(struct policydb *db, const char *s, const char *t,
			   const char *c, const char *range, int effect,
			   bool invert);

static bool add_type_rule(struct policydb *db, const char *s, const char *t,
			  const char *c, const char *d, int effect);

static bool add_filename_trans(struct policydb *db, const char *s,
			       const char *t, const char *c, const char *d,
			       const char *o);

static bool add_genfscon(struct policydb *db, const char *fs_name,
			 const char *path, const char *context);

static bool add_type(struct policydb *db, const char *type_name, bool attr);

static bool set_type_state(struct policydb *db, const char *type_name,
			   bool permissive);

static void add_typeattribute_raw(struct policydb *db, struct type_datum *type,
				  struct type_datum *attr);

static bool add_typeattribute(struct policydb *db, const char *type,
			      const char *attr);

static const struct policydb *ksu_original_types_policy;
static u32 ksu_original_types_limit;
static u32 ksu_original_types_generation;

//////////////////////////////////////////////////////
// Implementation
//////////////////////////////////////////////////////

// Invert is adding rules for auditdeny; in other cases, invert is removing
// rules
static inline bool strip_av(int effect, bool invert)
{
	return (effect == AVTAB_AUDITDENY) == !invert;
}

static struct avtab_node *get_avtab_node(struct policydb *db,
					 struct avtab_key *key,
					 struct avtab_extended_perms *xperms)
{
	struct avtab_node *node;

	/* AVTAB_XPERMS entries are not necessarily unique */
	if (key->specified & AVTAB_XPERMS) {
		bool match = false;

		node = avtab_search_node(&db->te_avtab, key);
		while (node) {
			if (node->datum.u.xperms->specified ==
				    xperms->specified &&
			    node->datum.u.xperms->driver == xperms->driver) {
				match = true;
				break;
			}
			node = avtab_search_node_next(node, key->specified);
		}
		if (!match)
			node = NULL;
	} else {
		node = avtab_search_node(&db->te_avtab, key);
	}

	if (!node) {
		struct avtab_datum avdatum = {};
		/*
		 * AUDITDENY, aka DONTAUDIT, are &= assigned, versus |= for
		 * others. Initialize the data accordingly.
		 */
		if (key->specified & AVTAB_XPERMS) {
			avdatum.u.xperms = xperms;
		} else {
			avdatum.u.data =
				key->specified == AVTAB_AUDITDENY ? ~0U : 0U;
		}
		/* this is used to get the node - insertion is actually unique */
		node = avtab_insert_nonunique(&db->te_avtab, key, &avdatum);
		if (!node)
			return NULL;

		// extra size: add_type() can grow policy without updating db->len
		int grow_size = sizeof(struct avtab_key);

		grow_size += sizeof(struct avtab_datum);
		if (key->specified & AVTAB_XPERMS) {
			grow_size += sizeof(avdatum.u.xperms->specified) +
				     sizeof(avdatum.u.xperms->driver) +
				     sizeof(avdatum.u.xperms->perms.p);
		}
		db->len += grow_size;
	}

	return node;
}

static bool is_redundant_avtab_node(struct avtab_node *node)
{
	if (node->key.specified & AVTAB_XPERMS)
		return !node->datum.u.xperms;
	if (!(node->key.specified & AVTAB_AV))
		return false;
	if (node->key.specified & AVTAB_AUDITDENY)
		return node->datum.u.data == ~0U;
	return node->datum.u.data == 0U;
}

static bool remove_avtab_node(struct policydb *db, struct avtab_node *node)
{
	int i;
	int ret;
	// https://github.com/torvalds/linux/blob/v6.1/security/selinux/ss/avtab.c#L619
	int shrink_size =
		sizeof(node->key.source_type) + sizeof(node->key.target_type) +
		sizeof(node->key.target_class) + sizeof(node->key.specified);
	struct avtab removed = {};
	struct avtab_node *n;
	struct avtab_node *prev;

	ret = avtab_alloc(&removed, 1);
	if (ret < 0)
		return false;

	for (i = 0; i < db->te_avtab.nslot; i++) {
		prev = NULL;
		for (n = db->te_avtab.htable[i]; n; prev = n, n = n->next) {
			if (n != node)
				continue;

			if (prev)
				prev->next = n->next;
			else
				db->te_avtab.htable[i] = n->next;

			if (db->te_avtab.nel > 0)
				db->te_avtab.nel--;

			if (n->key.specified & AVTAB_XPERMS)
				// specified and driver are u8, perms.p holds 8 u32s
				shrink_size +=
					sizeof(n->datum.u.xperms->specified) +
					sizeof(n->datum.u.xperms->driver) +
					sizeof(n->datum.u.xperms->perms.p);
			else
				// data is u32
				shrink_size += sizeof(n->datum.u.data);
			n->next = NULL;
			removed.htable[0] = n;
			removed.nel = 1;
			avtab_destroy(&removed);
			if (db->len >= shrink_size)
				db->len -= shrink_size;
			return true;
		}
	}

	avtab_destroy(&removed);
	return false;
}

static bool add_rule(struct policydb *db, const char *s, const char *t,
		     const char *c, const char *p, int effect, bool invert)
{
	struct type_datum *src = NULL, *tgt = NULL;
	struct class_datum *cls = NULL;
	struct perm_datum *perm = NULL;

	if (s) {
		src = symtab_search(&db->p_types, s);
		if (!src) {
			pr_info("source type %s does not exist\n", s);
			return false;
		}
	}

	if (t) {
		tgt = symtab_search(&db->p_types, t);
		if (!tgt) {
			pr_info("target type %s does not exist\n", t);
			return false;
		}
	}

	if (c) {
		cls = symtab_search(&db->p_classes, c);
		if (!cls) {
			pr_info("class %s does not exist\n", c);
			return false;
		}
	}

	if (p) {
		if (!c) {
			pr_info("No class is specified, cannot add perm [%s]\n",
				p);
			return false;
		}

		perm = symtab_search(&cls->permissions, p);
		if (!perm && cls->comdatum)
			perm = symtab_search(&cls->comdatum->permissions, p);
		if (!perm) {
			pr_info("perm %s does not exist in class %s\n", p, c);
			return false;
		}
	}
	return add_rule_raw(db, src, tgt, cls, perm, effect, invert);
}

static bool add_rule_raw(struct policydb *db, struct type_datum *src,
			 struct type_datum *tgt, struct class_datum *cls,
			 struct perm_datum *perm, int effect, bool invert)
{
	bool success = true;

	if (!src) {
		struct hashtab_node *node;

		if (strip_av(effect, invert)) {
			for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
				for (node = db->p_types.table.htable[__i]; node;
				     node = node->next) {
					struct type_datum *d = node->datum;

					success &= add_rule_raw(db, d, tgt, cls,
								perm, effect,
								invert);
				}
		} else {
			for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
				for (node = db->p_types.table.htable[__i]; node;
				     node = node->next) {
					struct type_datum *type =
						(struct type_datum
							 *)(node->datum);
					if (type->attribute) {
						success &= add_rule_raw(db, type,
									tgt, cls,
									perm,
									effect,
									invert);
					}
				}
		}
	} else if (!tgt) {
		struct hashtab_node *node;

		if (strip_av(effect, invert)) {
			for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
				for (node = db->p_types.table.htable[__i]; node;
				     node = node->next) {
					struct type_datum *d = node->datum;

					success &= add_rule_raw(db, src, d, cls,
								perm, effect,
								invert);
				}
		} else {
			for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
				for (node = db->p_types.table.htable[__i]; node;
				     node = node->next) {
					struct type_datum *type =
						(struct type_datum
							 *)(node->datum);
					if (type->attribute) {
						success &= add_rule_raw(db, src,
									type, cls,
									perm,
									effect,
									invert);
					}
				}
		}
	} else if (!cls) {
		struct hashtab_node *node;

		for (u32 __i = 0; __i < db->p_classes.table.size; ++__i)
			for (node = db->p_classes.table.htable[__i]; node;
			     node = node->next) {
				struct class_datum *c = node->datum;

				success &= add_rule_raw(db, src, tgt, c, perm,
							effect, invert);
			}
	} else {
		struct avtab_key key;
		struct avtab_node *node;

		key.source_type = src->value;
		key.target_type = tgt->value;
		key.target_class = cls->value;
		key.specified = effect;

		if (invert && effect != AVTAB_AUDITDENY) {
			node = avtab_search_node(&db->te_avtab, &key);
			if (!node)
				return true;
		} else {
			node = get_avtab_node(db, &key, NULL);
			if (!node)
				return false;
		}

		if (invert) {
			if (perm)
				node->datum.u.data &=
					~(1U << (perm->value - 1));
			else
				node->datum.u.data = 0U;
		} else {
			if (perm)
				node->datum.u.data |= 1U << (perm->value - 1);
			else
				node->datum.u.data = ~0U;
		}
		if (is_redundant_avtab_node(node))
			return remove_avtab_node(db, node);
	}

	return success;
}

static inline u8 ioctl_driver(u16 x)
{
	return (x >> 8) & 0xFF;
}

static inline u8 ioctl_func(u16 x)
{
	return x & 0xFF;
}

static inline int xperm_test(u8 x, const u32 *p)
{
	return 1 & (p[x >> 5] >> (x & 0x1f));
}

static inline void xperm_set(u8 x, u32 *p)
{
	p[x >> 5] |= (1U << (x & 0x1f));
}

static inline void xperm_clear(u8 x, u32 *p)
{
	p[x >> 5] &= ~(1U << (x & 0x1f));
}

static void add_xperm_rule_raw(struct policydb *db, struct type_datum *src,
			       struct type_datum *tgt, struct class_datum *cls,
			       u16 low, uint16_t high, int effect, bool invert)
{
	if (!src) {
		struct hashtab_node *node;

		for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
			for (node = db->p_types.table.htable[__i]; node;
			     node = node->next) {
				struct type_datum *type =
					(struct type_datum *)(node->datum);
				if (type->attribute) {
					add_xperm_rule_raw(db, type, tgt, cls,
							   low, high, effect,
							   invert);
				}
			}
	} else if (!tgt) {
		struct hashtab_node *node;

		for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
			for (node = db->p_types.table.htable[__i]; node;
			     node = node->next) {
				struct type_datum *type =
					(struct type_datum *)(node->datum);
				if (type->attribute) {
					add_xperm_rule_raw(db, src, type, cls,
							   low, high, effect,
							   invert);
				}
			}
	} else if (!cls) {
		struct hashtab_node *node;

		for (u32 __i = 0; __i < db->p_classes.table.size; ++__i)
			for (node = db->p_classes.table.htable[__i]; node;
			     node = node->next) {
				struct class_datum *c = node->datum;

				add_xperm_rule_raw(db, src, tgt, c, low, high,
						   effect, invert);
			}
	} else {
		struct avtab_key key;

		key.source_type = src->value;
		key.target_type = tgt->value;
		key.target_class = cls->value;
		key.specified = effect;

		struct avtab_datum *datum;
		struct avtab_node *node;
		struct avtab_extended_perms xperms;

		memset(&xperms, 0, sizeof(xperms));
		if (ioctl_driver(low) != ioctl_driver(high)) {
			xperms.specified = AVTAB_XPERMS_IOCTLDRIVER;
			xperms.driver = 0;
		} else {
			xperms.specified = AVTAB_XPERMS_IOCTLFUNCTION;
			xperms.driver = ioctl_driver(low);
		}
		int i;

		if (xperms.specified == AVTAB_XPERMS_IOCTLDRIVER) {
			for (i = ioctl_driver(low); i <= ioctl_driver(high);
			     ++i) {
				if (invert)
					xperm_clear(i, xperms.perms.p);
				else
					xperm_set(i, xperms.perms.p);
			}
		} else {
			for (i = ioctl_func(low); i <= ioctl_func(high); ++i) {
				if (invert)
					xperm_clear(i, xperms.perms.p);
				else
					xperm_set(i, xperms.perms.p);
			}
		}

		node = get_avtab_node(db, &key, &xperms);
		if (!node) {
			pr_warn("%s cannot found node!\n", __func__);
			return;
		}
		datum = &node->datum;

		// Allow updating permission bits of existing xperms
		for (i = 0; i < ARRAY_SIZE(xperms.perms.p); i++)
			datum->u.xperms->perms.p[i] |= xperms.perms.p[i];
	}
}

static bool add_xperm_rule(struct policydb *db, const char *s, const char *t,
			   const char *c, const char *range, int effect,
			   bool invert)
{
	struct type_datum *src = NULL, *tgt = NULL;
	struct class_datum *cls = NULL;

	if (s) {
		src = symtab_search(&db->p_types, s);
		if (!src) {
			pr_info("source type %s does not exist\n", s);
			return false;
		}
	}

	if (t) {
		tgt = symtab_search(&db->p_types, t);
		if (!tgt) {
			pr_info("target type %s does not exist\n", t);
			return false;
		}
	}

	if (c) {
		cls = symtab_search(&db->p_classes, c);
		if (!cls) {
			pr_info("class %s does not exist\n", c);
			return false;
		}
	}

	u16 low, high;

	if (range) {
		if (strchr(range, '-')) {
			if (sscanf(range, "%hx-%hx", &low, &high) != 2)
				return false;
		} else {
			if (kstrtou16(range, 16, &low))
				return false;
			high = low;
		}
	} else {
		low = 0;
		high = 0xFFFF;
	}

	add_xperm_rule_raw(db, src, tgt, cls, low, high, effect, invert);
	return true;
}

static bool add_type_rule(struct policydb *db, const char *s, const char *t,
			  const char *c, const char *d, int effect)
{
	struct type_datum *src, *tgt, *def;
	struct class_datum *cls;

	src = symtab_search(&db->p_types, s);
	if (!src) {
		pr_info("source type %s does not exist\n", s);
		return false;
	}
	tgt = symtab_search(&db->p_types, t);
	if (!tgt) {
		pr_info("target type %s does not exist\n", t);
		return false;
	}
	cls = symtab_search(&db->p_classes, c);
	if (!cls) {
		pr_info("class %s does not exist\n", c);
		return false;
	}
	def = symtab_search(&db->p_types, d);
	if (!def) {
		pr_info("default type %s does not exist\n", d);
		return false;
	}

	struct avtab_key key;

	key.source_type = src->value;
	key.target_type = tgt->value;
	key.target_class = cls->value;
	key.specified = effect;

	struct avtab_node *node = get_avtab_node(db, &key, NULL);

	if (!node)
		return false;
	node->datum.u.data = def->value;

	return true;
}

// 5.9.0 : static inline int hashtab_insert(struct hashtab *h, void *key, void
// *datum, struct hashtab_key_params key_params) 5.8.0: int
// hashtab_insert(struct hashtab *h, void *k, void *d);
static u32 filenametr_hash(const void *k)
{
	const struct filename_trans_key *ft = k;
	unsigned long hash;
	unsigned int byte_num;
	unsigned char focus;

	hash = ft->ttype ^ ft->tclass;

	byte_num = 0;
	while ((focus = ft->name[byte_num++]))
		hash = partial_name_hash(focus, hash);
	return hash;
}

static int filenametr_cmp(const void *k1, const void *k2)
{
	const struct filename_trans_key *ft1 = k1;
	const struct filename_trans_key *ft2 = k2;
	int v;

	v = ft1->ttype - ft2->ttype;
	if (v)
		return v;

	v = ft1->tclass - ft2->tclass;
	if (v)
		return v;

	return strcmp(ft1->name, ft2->name);
}

static const struct hashtab_key_params filenametr_key_params = {
	.hash = filenametr_hash,
	.cmp = filenametr_cmp,
};

static bool add_filename_trans(struct policydb *db, const char *s,
			       const char *t, const char *c, const char *d,
			       const char *o)
{
	struct type_datum *src, *tgt, *def;
	struct class_datum *cls;
	struct filename_trans_key *new_key = NULL;
	int rc;

	src = symtab_search(&db->p_types, s);
	if (!src) {
		pr_warn("source type %s does not exist\n", s);
		return false;
	}
	tgt = symtab_search(&db->p_types, t);
	if (!tgt) {
		pr_warn("target type %s does not exist\n", t);
		return false;
	}
	cls = symtab_search(&db->p_classes, c);
	if (!cls) {
		pr_warn("class %s does not exist\n", c);
		return false;
	}
	def = symtab_search(&db->p_types, d);
	if (!def) {
		pr_warn("default type %s does not exist\n", d);
		return false;
	}

	struct filename_trans_key key;

	key.ttype = tgt->value;
	key.tclass = cls->value;
	key.name = (char *)o;

	struct filename_trans_datum *last = NULL;

	struct filename_trans_datum *trans =
		policydb_filenametr_search(db, &key);
	while (trans) {
		if (ebitmap_get_bit(&trans->stypes, src->value - 1)) {
			// Duplicate, overwrite existing data and return
			trans->otype = def->value;
			return true;
		}
		if (trans->otype == def->value)
			break;
		last = trans;
		trans = trans->next;
	}

	if (!trans) {
		trans = kzalloc_obj(*trans, GFP_KERNEL);
		if (!trans)
			goto out;
		new_key = kzalloc_obj(*new_key, GFP_KERNEL);
		if (!new_key)
			goto free_trans;
		*new_key = key;
		new_key->name = kstrdup(key.name, GFP_KERNEL);
		if (!new_key->name)
			goto free_key;
		trans->next = last;
		trans->otype = def->value;
		rc = hashtab_insert(&db->filename_trans, new_key, trans,
				    filenametr_key_params);
		if (rc) {
			pr_err("%s: hashtab_insert failed: %d\n", __func__, rc);
			goto free_name;
		}
	}

	db->compat_filename_trans_count++;
	return ebitmap_set_bit(&trans->stypes, src->value - 1, 1) == 0;

free_name:
	kfree(new_key->name);
free_key:
	kfree(new_key);
free_trans:
	kfree(trans);
out:
	return false;
}

static bool add_genfscon(struct policydb *db, const char *fs_name,
			 const char *path, const char *context)
{
	return false;
}

// https://github.com/torvalds/linux/commit/590b9d576caec6b4c46bba49ed36223a399c3fc5#diff-cc9aa90e094e6e0f47bd7300db4f33cf4366b98b55d8753744f31eb69c691016R844-R845
// https://github.com/torvalds/linux/commit/de2860f4636256836450c6543be744a50118fc66#diff-fa19cdd9c3369d7f59aa2e8404628109408dbf8e1b568d1157a27328f75b8410R638-R652

static bool add_type(struct policydb *db, const char *type_name, bool attr)
{
	struct type_datum *type = symtab_search(&db->p_types, type_name);

	if (type) {
		pr_warn("Type %s already exists\n", type_name);
		return true;
	}

	u32 value = ++db->p_types.nprim;

	type = kzalloc_obj(*type, GFP_KERNEL);
	if (!type)
		return false;

	type->primary = 1;
	type->value = value;
	type->attribute = attr;

	char *key = kstrdup(type_name, GFP_KERNEL);

	if (!key)
		return false;

	if (symtab_insert(&db->p_types, key, type)) {
		pr_err("%s: insert symtab failed.\n", __func__);
		return false;
	}

	struct ebitmap *new_type_attr_map_array =
		kvrealloc(db->type_attr_map_array,
			  value * sizeof(struct ebitmap), GFP_KERNEL);

	if (!new_type_attr_map_array)
		return false;

	struct type_datum **new_type_val_to_struct =
		kvrealloc(db->type_val_to_struct,
			  sizeof(*db->type_val_to_struct) * value, GFP_KERNEL);

	if (!new_type_val_to_struct)
		return false;

	char **new_val_to_name_types = kvrealloc(db->sym_val_to_name[SYM_TYPES],
						 sizeof(char *) * value,
						 GFP_KERNEL);
	if (!new_val_to_name_types)
		return false;

	db->type_attr_map_array = new_type_attr_map_array;
	ebitmap_init(&db->type_attr_map_array[value - 1]);
	ebitmap_set_bit(&db->type_attr_map_array[value - 1], value - 1, 1);

	db->type_val_to_struct = new_type_val_to_struct;
	db->type_val_to_struct[value - 1] = type;

	db->sym_val_to_name[SYM_TYPES] = new_val_to_name_types;
	db->sym_val_to_name[SYM_TYPES][value - 1] = key;

	int i;

	for (i = 0; i < db->p_roles.nprim; ++i) {
		ebitmap_set_bit(&db->role_val_to_struct[i]->types, value - 1,
				1);
	}

	return true;
}

static bool set_type_state(struct policydb *db, const char *type_name,
			   bool permissive)
{
	struct type_datum *type;

	if (!type_name) {
		struct hashtab_node *node;

		for (u32 __i = 0; __i < db->p_types.table.size; ++__i)
			for (node = db->p_types.table.htable[__i]; node;
			     node = node->next) {
				type = (struct type_datum *)(node->datum);
				if (ebitmap_set_bit(&db->permissive_map,
						    type->value, permissive))
					pr_info("Could not set bit in permissive map\n");
			}
	} else {
		type = (struct type_datum *)symtab_search(&db->p_types,
							  type_name);
		if (!type) {
			pr_info("type %s does not exist\n", type_name);
			return false;
		}
		if (ebitmap_set_bit(&db->permissive_map, type->value,
				    permissive)) {
			pr_info("Could not set bit in permissive map\n");
			return false;
		}
	}
	return true;
}

static void add_typeattribute_raw(struct policydb *db, struct type_datum *type,
				  struct type_datum *attr)
{
	struct ebitmap *sattr = &db->type_attr_map_array[type->value - 1];

	ebitmap_set_bit(sattr, attr->value - 1, 1);

	struct hashtab_node *node;
	struct constraint_node *n;
	struct constraint_expr *e;

	for (u32 __i = 0; __i < db->p_classes.table.size; ++__i)
		for (node = db->p_classes.table.htable[__i]; node;
		     node = node->next) {
			struct class_datum *cls =
				(struct class_datum *)(node->datum);

			for (n = cls->constraints; n; n = n->next) {
				for (e = n->expr; e; e = e->next) {
					if (e->expr_type == CEXPR_NAMES &&
					    ebitmap_get_bit(&e->type_names->types,
							    attr->value - 1)) {
						ebitmap_set_bit(&e->names,
								type->value - 1,
								1);
					}
				}
			}
		}
}

static bool add_typeattribute(struct policydb *db, const char *type,
			      const char *attr)
{
	struct type_datum *type_d = symtab_search(&db->p_types, type);

	if (!type_d) {
		pr_info("type %s does not exist\n", type);
		return false;
	} else if (type_d->attribute) {
		pr_info("type %s is an attribute\n", attr);
		return false;
	}

	struct type_datum *attr_d = symtab_search(&db->p_types, attr);

	if (!attr_d) {
		pr_info("attribute %s does not exist\n", type);
		return false;
	} else if (!attr_d->attribute) {
		pr_info("type %s is not an attribute\n", attr);
		return false;
	}

	add_typeattribute_raw(db, type_d, attr_d);
	return true;
}

//////////////////////////////////////////////////////////////////////////

// Operation on types
bool ksu_type(struct policydb *db, const char *name, const char *attr)
{
	return add_type(db, name, false) && add_typeattribute(db, name, attr);
}

bool ksu_attribute(struct policydb *db, const char *name)
{
	return add_type(db, name, true);
}

bool ksu_permissive(struct policydb *db, const char *type)
{
	return set_type_state(db, type, true);
}

bool ksu_enforce(struct policydb *db, const char *type)
{
	return set_type_state(db, type, false);
}

bool ksu_typeattribute(struct policydb *db, const char *type, const char *attr)
{
	return add_typeattribute(db, type, attr);
}

bool ksu_exists(struct policydb *db, const char *type)
{
	return symtab_search(&db->p_types, type);
}

bool ksu_set_original_types(struct policydb *db, struct policydb *orig_db,
			    u32 policy_generation)
{
	if (!db || !orig_db || !policy_generation ||
	    orig_db->p_types.nprim > db->p_types.nprim) {
		WRITE_ONCE(ksu_original_types_generation, 0);
		WRITE_ONCE(ksu_original_types_policy, NULL);
		WRITE_ONCE(ksu_original_types_limit, 0);
		return false;
	}

	WRITE_ONCE(ksu_original_types_limit, orig_db->p_types.nprim);
	WRITE_ONCE(ksu_original_types_generation, policy_generation);
	WRITE_ONCE(ksu_original_types_policy, db);
	return true;
}

bool ksu_advance_original_types(struct policydb *db, struct policydb *old_db,
				u32 old_policy_generation,
				u32 policy_generation)
{
	u32 original_types_limit = READ_ONCE(ksu_original_types_limit);
	u32 original_types_generation =
		READ_ONCE(ksu_original_types_generation);

	if (!db || !old_db || !old_policy_generation || !policy_generation ||
	    !original_types_limit || !original_types_generation ||
	    old_policy_generation != original_types_generation ||
	    READ_ONCE(ksu_original_types_policy) != old_db ||
	    db->p_types.nprim < original_types_limit) {
		WRITE_ONCE(ksu_original_types_generation, 0);
		WRITE_ONCE(ksu_original_types_policy, NULL);
		WRITE_ONCE(ksu_original_types_limit, 0);
		return false;
	}

	WRITE_ONCE(ksu_original_types_generation, policy_generation);
	WRITE_ONCE(ksu_original_types_policy, db);
	return true;
}

int ksu_type_is_original(struct policydb *db, u32 policy_generation,
			 u32 type_value)
{
	const struct policydb *original_types_policy =
		READ_ONCE(ksu_original_types_policy);
	u32 original_types_limit = READ_ONCE(ksu_original_types_limit);
	u32 original_types_generation =
		READ_ONCE(ksu_original_types_generation);

	if (!db || !policy_generation || original_types_policy != db ||
	    original_types_generation != policy_generation ||
	    !original_types_limit || type_value > db->p_types.nprim)
		return -1;

	return type_value && type_value <= original_types_limit ? 1 : 0;
}

// Access vector rules
bool ksu_allow(struct policydb *db, const char *src, const char *tgt,
	       const char *cls, const char *perm)
{
	return add_rule(db, src, tgt, cls, perm, AVTAB_ALLOWED, false);
}

bool ksu_deny(struct policydb *db, const char *src, const char *tgt,
	      const char *cls, const char *perm)
{
	return add_rule(db, src, tgt, cls, perm, AVTAB_ALLOWED, true);
}

bool ksu_auditallow(struct policydb *db, const char *src, const char *tgt,
		    const char *cls, const char *perm)
{
	return add_rule(db, src, tgt, cls, perm, AVTAB_AUDITALLOW, false);
}

bool ksu_dontaudit(struct policydb *db, const char *src, const char *tgt,
		   const char *cls, const char *perm)
{
	return add_rule(db, src, tgt, cls, perm, AVTAB_AUDITDENY, true);
}

// Extended permissions access vector rules
bool ksu_allowxperm(struct policydb *db, const char *src, const char *tgt,
		    const char *cls, const char *range)
{
	return add_xperm_rule(db, src, tgt, cls, range, AVTAB_XPERMS_ALLOWED,
			      false);
}

bool ksu_auditallowxperm(struct policydb *db, const char *src, const char *tgt,
			 const char *cls, const char *range)
{
	return add_xperm_rule(db, src, tgt, cls, range, AVTAB_XPERMS_AUDITALLOW,
			      false);
}

bool ksu_dontauditxperm(struct policydb *db, const char *src, const char *tgt,
			const char *cls, const char *range)
{
	return add_xperm_rule(db, src, tgt, cls, range, AVTAB_XPERMS_DONTAUDIT,
			      false);
}

// Type rules
bool ksu_type_transition(struct policydb *db, const char *src, const char *tgt,
			 const char *cls, const char *def, const char *obj)
{
	if (obj)
		return add_filename_trans(db, src, tgt, cls, def, obj);
	return add_type_rule(db, src, tgt, cls, def, AVTAB_TRANSITION);
}

bool ksu_type_change(struct policydb *db, const char *src, const char *tgt,
		     const char *cls, const char *def)
{
	return add_type_rule(db, src, tgt, cls, def, AVTAB_CHANGE);
}

bool ksu_type_member(struct policydb *db, const char *src, const char *tgt,
		     const char *cls, const char *def)
{
	return add_type_rule(db, src, tgt, cls, def, AVTAB_MEMBER);
}

// File system labeling
bool ksu_genfscon(struct policydb *db, const char *fs_name, const char *path,
		  const char *ctx)
{
	return add_genfscon(db, fs_name, path, ctx);
}

// ======== sepolicy ========

void ksu_destroy_sepolicy(struct selinux_policy *pol)
{
	policydb_destroy(&pol->policydb);
	kfree(pol);
}

struct selinux_policy *ksu_dup_sepolicy(struct selinux_policy *old_pol)
{
	int ret;
	size_t len;
	struct selinux_policy *new_pol;
	void *data;
	struct policy_file fp;

	// Some device policy db seems not marking type itself in type_attr_map_array
	// policydb_read() adds self-map entries, so old_pol->policydb.len may be smaller
	// preserve one ebitmap entry for this condition to avoid trigger -EINVAL
	len = old_pol->policydb.len + (size_t)old_pol->policydb.p_types.nprim *
					      (sizeof(u32) + sizeof(u64));

	data = vmalloc(len);
	if (!data) {
		ret = -ENOMEM;
		goto out_free_data;
	}

	fp.data = data;
	fp.len = len;

	ret = policydb_write(&old_pol->policydb, &fp);
	if (ret) {
		pr_err("sepolicy: policydb_write: %d\n", ret);
		goto out_free_data;
	}
	len -= fp.len;
	// https://android.googlesource.com/kernel/common/+/35a7845718734ae638b85b420534cb859498dab6%5E%21
	new_pol = kmemdup(old_pol, sizeof(*old_pol), GFP_KERNEL);
	if (!new_pol) {
		ret = -ENOMEM;
		pr_err("sepolicy: dup old pol\n");
		goto out_free_data;
	}
	memset(&new_pol->policydb, 0, sizeof(new_pol->policydb));

	// rewind fp
	fp.data = data;
	fp.len = len;

	ret = policydb_read(&new_pol->policydb, &fp);
	if (ret) {
		pr_err("sepolicy: policydb_read: %d\n", ret);
		goto out_free_policydb;
	}
	new_pol->policydb.len = len;
	kvfree(data);

	return new_pol;

out_free_policydb:
	kfree(new_pol);

out_free_data:
	kvfree(data);

	return ERR_PTR(ret);
}
