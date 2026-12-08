// SPDX-License-Identifier: GPL-2.0

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <linux/ion.h>
#include "kselftest.h"

#define ION_SYSTEM_HEAP_ID	25
#define ION_SECURE_HEAP_ID	9
#define ION_FLAG_SECURE		0x80000000U

static_assert(sizeof(struct ion_allocation_data) == 24, "ION allocation ABI");
static_assert(sizeof(struct ion_heap_query) == 24, "ION query ABI");
static_assert(sizeof(struct ion_heap_data) == 52, "ION heap ABI");

static void test_heap_query(int fd)
{
	struct ion_heap_data heap;
	struct ion_heap_query query = {};
	bool valid;

	valid = !ioctl(fd, ION_IOC_HEAP_QUERY, &query) && query.cnt == 1;
	query.heaps = (uintptr_t)&heap;
	valid = valid && !ioctl(fd, ION_IOC_HEAP_QUERY, &query) &&
		heap.heap_id == ION_SYSTEM_HEAP_ID &&
		heap.type == ION_HEAP_TYPE_SYSTEM &&
		!strncmp(heap.name, "system", sizeof(heap.name));
	ksft_test_result(valid, "ION system heap query\n");
}

static void test_allocation(int fd, unsigned int flags)
{
	struct ion_allocation_data alloc = {
		.len = getpagesize(),
		.heap_id_mask = 1U << ION_SYSTEM_HEAP_ID,
		.flags = flags,
	};
	const char *type = flags ? "cached" : "uncached";
	int ret = ioctl(fd, ION_IOC_ALLOC, &alloc);
	char *map;
	bool valid;

	if (ret) {
		ksft_test_result_fail("ION %s allocation: %s\n", type,
				      strerror(errno));
		return;
	}

	map = mmap(NULL, alloc.len, PROT_READ | PROT_WRITE, MAP_SHARED, alloc.fd, 0);
	valid = map != MAP_FAILED && fcntl(alloc.fd, F_GETFD) == FD_CLOEXEC;
	if (map != MAP_FAILED) {
		valid = valid && map[0] == 0 && map[alloc.len - 1] == 0;
		munmap(map, alloc.len);
	}
	close(alloc.fd);
	ksft_test_result(valid, "ION %s allocation fills zeroed DMA-BUF\n", type);
}

static void test_protected(int fd)
{
	struct ion_allocation_data alloc = {
		.len = getpagesize(),
		.heap_id_mask = 1U << ION_SECURE_HEAP_ID,
		.flags = ION_FLAG_SECURE,
	};
	int ret = ioctl(fd, ION_IOC_ALLOC, &alloc);

	ksft_test_result(ret == -1 && errno == ENODEV, "ION protected heap is unavailable\n");
	if (!ret)
		close(alloc.fd);

	alloc.heap_id_mask |= 1U << ION_SYSTEM_HEAP_ID;
	ret = ioctl(fd, ION_IOC_ALLOC, &alloc);
	ksft_test_result(ret == -1 && errno == EINVAL, "ION protected flag rejects fallback\n");
	if (!ret)
		close(alloc.fd);
}

int main(void)
{
	int fd;

	ksft_print_header();
	fd = open("/dev/ion", O_RDONLY | O_CLOEXEC);
	if (fd < 0 && errno == ENOENT)
		ksft_exit_skip("The Qualcomm ION compatibility device is unavailable\n");
	if (fd < 0)
		ksft_exit_fail_msg("Open /dev/ion: %s\n", strerror(errno));

	ksft_set_plan(5);
	test_heap_query(fd);
	test_allocation(fd, ION_FLAG_CACHED);
	test_allocation(fd, 0);
	test_protected(fd);
	close(fd);

	ksft_finished();
}
