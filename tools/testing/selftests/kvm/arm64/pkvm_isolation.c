// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_isolation - a protected VM's memory from the host's side: the host
 * kernel never reads or writes the guest's data in it, a normal VM can't map
 * it, and dropping the host's own mapping of it leaves the guest's data in
 * place.
 *
 * Copyright (C) 2026 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <sys/mman.h>
#include <sys/uio.h>
#include <unistd.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

#define PAGE_SIZE	MIN_PAGE_SIZE

#define DATA_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define DATA_GPA	BIT_ULL(30)
#define DATA_PAGES	16
#define DATA_SIZE	((size_t)DATA_PAGES * PAGE_SIZE)

#define GUEST_VAL	0x0badf00ddeadbeefUL
#define HOST_VAL	0x0123456789abcdefUL

/* pkvm_pgtable_stage2_map() fails a share without a WARN (upstream c243222701690). */
#define SHARE_FAILS_WITHOUT_WARN	true

static volatile u64 *page_va(int idx)
{
	return (volatile u64 *)(DATA_GPA + (u64)idx * PAGE_SIZE);
}

/* The host acts on the guest's memory at the sync, then the guest checks it. */
static void guest_code(void)
{
	int i;

	pkvm_guest_init();

	for (i = 0; i < DATA_PAGES; i++)
		*page_va(i) = GUEST_VAL + i;

	GUEST_SYNC(0);

	for (i = 0; i < DATA_PAGES; i++)
		GUEST_ASSERT_EQ(*page_va(i), GUEST_VAL + i);

	GUEST_DONE();
}

static void guest_np_read(void)
{
	*page_va(0);
	GUEST_DONE();
}

/* The host kernel's copy to or from private memory faults, and the uaccess fixup fails it. */
static void host_write_from_private(void *hva)
{
	ssize_t ret;
	int fds[2];

	TEST_ASSERT(!pipe(fds), "pipe: errno %d", errno);

	ret = write(fds[1], hva, PAGE_SIZE);
	TEST_ASSERT(ret == -1 && errno == EFAULT,
		    "write() from private memory: rc %zd errno %d", ret, errno);

	close(fds[0]);
	close(fds[1]);
}

static void host_read_into_private(void *hva)
{
	u64 val = HOST_VAL;
	ssize_t ret;
	int fds[2];

	TEST_ASSERT(!pipe(fds), "pipe: errno %d", errno);
	TEST_ASSERT_EQ(write(fds[1], &val, sizeof(val)), sizeof(val));

	ret = read(fds[0], hva, sizeof(val));
	TEST_ASSERT(ret == -1 && errno == EFAULT,
		    "read() into private memory: rc %zd errno %d", ret, errno);

	close(fds[0]);
	close(fds[1]);
}

/* The host's long-term pins keep the guest's pages and their locked-memory charge. */
static void host_dontneed(void *hva)
{
	size_t locked = pkvm_host_locked_vm();

	TEST_ASSERT(!madvise(hva, DATA_SIZE, MADV_DONTNEED), "madvise: errno %d", errno);
	TEST_ASSERT_EQ(pkvm_host_locked_vm(), locked);

	/* The host's mapping now has a fresh page, which the guest doesn't see. */
	TEST_ASSERT_EQ(*(u64 *)hva, 0);
	*(u64 *)hva = HOST_VAL;
}

static void host_munmap(void *hva)
{
	size_t locked = pkvm_host_locked_vm();

	TEST_ASSERT(!munmap(hva, DATA_SIZE), "munmap: errno %d", errno);
	TEST_ASSERT_EQ(pkvm_host_locked_vm(), locked);
}

/* A normal VM's fault on private memory fails, and the protected guest keeps its data. */
static void host_np_vm_on_private(void *hva)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int ret;

	vm = vm_create_with_one_vcpu(&vcpu, guest_np_read);
	vm_set_user_memory_region(vm, DATA_MEMSLOT, 0, DATA_GPA, vm->page_size, hva);
	virt_map(vm, DATA_GPA, DATA_GPA, 1);

	ret = _vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == EPERM,
		    "normal VM's fault on private memory: rc %d errno %d", ret, errno);

	kvm_vm_free(vm);
}

static void (*host_action)(void *hva);

static void on_sync(struct kvm_vm *vm, struct ucall *uc)
{
	host_action(addr_gpa2hva(vm, DATA_GPA));
}

static struct kvm_vm *vm_create_with_data(struct kvm_vcpu **vcpu)
{
	struct kvm_vm *vm = pkvm_vm_create_with_one_vcpu(vcpu, guest_code);

	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, DATA_GPA, DATA_MEMSLOT,
				    DATA_PAGES, 0);
	virt_map(vm, DATA_GPA, DATA_GPA, DATA_PAGES);
	return vm;
}

static void test_host_access(void (*action)(void *hva), const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = vm_create_with_data(&vcpu);

	host_action = action;
	pkvm_run_loop(vcpu, on_sync);

	kvm_vm_free(vm);
	TEST_ASSERT_EQ(pkvm_host_locked_vm(), 0);

	ksft_test_result_pass("%s\n", name);
}

/*
 * The host never reads the guest's data: a kernel copy from private memory
 * reads zeros, and the guest's next access to the page fails.
 */
static void test_process_vm_readv(void)
{
	u64 buf[2] = { HOST_VAL, HOST_VAL };
	struct iovec local = { .iov_base = buf, .iov_len = sizeof(buf) };
	struct kvm_vcpu *vcpu;
	struct iovec remote;
	struct kvm_vm *vm;
	struct ucall uc;
	ssize_t ret;
	int i;

	vm = vm_create_with_data(&vcpu);
	vcpu_run(vcpu);
	TEST_ASSERT_EQ(get_ucall(vcpu, &uc), UCALL_SYNC);

	remote = (struct iovec){ .iov_base = addr_gpa2hva(vm, DATA_GPA), .iov_len = sizeof(buf) };
	ret = process_vm_readv(getpid(), &local, 1, &remote, 1, 0);
	TEST_ASSERT_EQ(ret, sizeof(buf));
	for (i = 0; i < ARRAY_SIZE(buf); i++)
		TEST_ASSERT(!buf[i], "process_vm_readv() of private memory read 0x%lx", buf[i]);

	/* The guest's next access is its read of that page. */
	ret = _vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == EFAULT,
		    "guest access after process_vm_readv(): rc %zd errno %d", ret, errno);

	kvm_vm_free(vm);
	TEST_ASSERT_EQ(pkvm_host_locked_vm(), 0);

	ksft_test_result_pass("process_vm_readv() of private memory reads no guest data\n");
}

static const struct {
	void (*action)(void *hva);
	const char *name;
} host_accesses[] = {
	{ host_write_from_private, "write() from private memory fails with EFAULT" },
	{ host_read_into_private, "read() into private memory fails with EFAULT" },
	{ host_dontneed, "MADV_DONTNEED of private memory leaves the guest's data" },
	{ host_munmap, "munmap() of private memory leaves the guest's data" },
};

int main(void)
{
	const char *np_vm = "a normal VM's fault on private memory fails with EPERM";
	int i;

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(ARRAY_SIZE(host_accesses) + 2);

	for (i = 0; i < ARRAY_SIZE(host_accesses); i++)
		test_host_access(host_accesses[i].action, host_accesses[i].name);

	test_process_vm_readv();

	if (SHARE_FAILS_WITHOUT_WARN)
		test_host_access(host_np_vm_on_private, np_vm);
	else
		ksft_test_result_skip("%s: the host WARNs when the share fails\n", np_vm);

	ksft_finished();
}
