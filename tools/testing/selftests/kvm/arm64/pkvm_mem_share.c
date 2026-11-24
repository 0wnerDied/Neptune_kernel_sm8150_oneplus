// SPDX-License-Identifier: GPL-2.0
/*
 * pkvm_mem_share - protected-VM memory hypercalls: MEM_SHARE, MEM_UNSHARE,
 * MEM_RELINQUISH and HYP_MEMINFO, and the poisoning of guest memory at teardown.
 *
 * Copyright (C) 2025 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <errno.h>
#include <linux/arm-smccc.h>
#include <setjmp.h>
#include <signal.h>
#include <stdio.h>

#include <kvm_util.h>
#include <processor.h>
#include <test_util.h>

#include "pkvm.h"

#define PAGE_SIZE	MIN_PAGE_SIZE

#define GUEST_MEMSLOT	(PKVM_IDMAP_MEMSLOT + 1)
#define GPA_BASE	BIT_ULL(30)
#define GVA_BASE	GPA_BASE
#define GPA_PAGES	16
#define GPA_SIZE	((size_t)GPA_PAGES * PAGE_SIZE)

/* Each case uses its own pages of the guest memslot. */
#define P_SHARE			0
#define P_SHARE_LEGACY		1
#define P_RANGE			2
#define RANGE_N			2
#define P_RELINQ_POISON		4
#define P_RELINQ_NOPOISON	5
#define P_RELINQ_NOMAP		6	/* never faulted in */
#define P_RELINQ_TWICE		7
#define P_SHARE_AFTER_RELINQ	8
#define P_SHARED_AT_TEARDOWN	9
#define P_RANGE_UNFAULTED	10	/* never touched before the share */
#define RANGE_UNFAULTED_N	4

/* Recognisable value the host must still see in a page that isn't poisoned. */
#define NOPOISON_VAL		0x0badf00ddeadbeefUL

/* An aligned IPA outside every memslot. */
#define OUTSIDE_IPA		BIT_ULL(31)

/* A stage-2 block mapping: 2M. */
#define BLOCK_PAGES		512
#define BLOCK_SIZE		(BLOCK_PAGES * PAGE_SIZE)

/* One page in each 2M block of a memslot centred on 512G. */
#define PRESSURE_MEMSLOT	(GUEST_MEMSLOT + 1)
#define PRESSURE_PAGES		64
#define PRESSURE_SIZE		((u64)PRESSURE_PAGES * BLOCK_SIZE)
#define PRESSURE_GPA		(BIT_ULL(39) - PRESSURE_SIZE / 2)
#define PRESSURE_GVA		BIT_ULL(32)

/* __pkvm_guest_relinquish_to_host() rejects an unaligned IPA. */
#define RELINQUISH_CHECKS_ALIGNMENT	true

/* A fault in a block that already has pages mapped maps one page. */
#define SPLIT_BLOCK_REFAULTS		true

/*
 * Enable once the host rejects a page that isn't swap-backed for a protected
 * VM, as android17-6.18 does. Until then it maps hugetlb pages.
 */
#define HUGETLB_REFUSED			false

/* Two THP-backed blocks, split by a share in the first and a relinquish in the second. */
#define SPLIT_PAGES		(2 * BLOCK_PAGES)
#define P_SPLIT_SHARE		7
#define P_SPLIT_RELINQ		(BLOCK_PAGES + 9)

/*
 * Three THP-backed blocks: a range from inside the first into the second,
 * and the third shared whole.
 */
#define RBLK_PAGES		(3 * BLOCK_PAGES)
#define P_RBLK_CROSS		(BLOCK_PAGES - 12)
#define RBLK_CROSS_N		24
#define P_RBLK_WHOLE		(2 * BLOCK_PAGES)
#define P_RBLK_HOLE		(P_RBLK_WHOLE + 100)

/* Commands that act on a page take its index. */
enum guest_cmd {
	CMD_HOST_INC_SHARED = 1,
	CMD_HOST_ACCESS_PRIVATE,
	CMD_HOST_CHECK_POISON,
	CMD_HOST_CHECK_NO_POISON,
	CMD_HOST_RECORD_LOCKED,
	CMD_HOST_CHECK_BLOCKS,
	CMD_HOST_RECORD_NR,
};

#define HOST_CMD(cmd, idx)	GUEST_SYNC_ARGS(cmd, idx, 0, 0, 0)

static u64 page_ipa(int idx)
{
	return GPA_BASE + (u64)idx * PAGE_SIZE;
}

static volatile u64 *page_va(int idx)
{
	return (volatile u64 *)(GVA_BASE + (u64)idx * PAGE_SIZE);
}

static unsigned long hvc_share(u64 ipa, u64 nr_pages, u64 arg3, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MEM_SHARE_FUNC_ID, ipa, nr_pages, arg3, nr_out);
}

static unsigned long hvc_unshare(u64 ipa, u64 nr_pages, u64 arg3, unsigned long *nr_out)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MEM_UNSHARE_FUNC_ID, ipa, nr_pages, arg3, nr_out);
}

static unsigned long hvc_relinquish(u64 ipa, u64 arg2, u64 flags)
{
	return pkvm_hvc(ARM_SMCCC_VENDOR_HYP_KVM_MEM_RELINQUISH_FUNC_ID, ipa, arg2, flags, NULL);
}

static void test_meminfo(void)
{
	u32 meminfo = ARM_SMCCC_VENDOR_HYP_KVM_HYP_MEMINFO_FUNC_ID;
	unsigned long a1;

	GUEST_ASSERT_EQ(pkvm_hvc(meminfo, 0, 0, 0, &a1), PAGE_SIZE);
	GUEST_ASSERT_EQ(a1, KVM_FUNC_HAS_RANGE);

	GUEST_ASSERT_EQ(pkvm_hvc(meminfo, 1, 0, 0, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(pkvm_hvc(meminfo, 0, 1, 0, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(pkvm_hvc(meminfo, 0, 0, 1, NULL), PVM_INVAL);
}

static void test_arg_validation(void)
{
	u64 ipa = page_ipa(P_SHARE);

	/* arg3 and unaligned-IPA rejections happen before any page walk. */
	GUEST_ASSERT_EQ(hvc_share(ipa, 1, 1, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_share(ipa + 0x80, 1, 0, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_unshare(ipa, 1, 1, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_unshare(ipa + 0x80, 1, 0, NULL), PVM_INVAL);

	/* An IPA past the guest's IPA space is rejected, not faulted in. */
	GUEST_ASSERT_EQ(hvc_share(BIT_ULL(48), 1, 0, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_unshare(BIT_ULL(48), 1, 0, NULL), PVM_INVAL);

	GUEST_ASSERT_EQ(hvc_relinquish(ipa, 1, 0), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_relinquish(ipa, 0, 2), PVM_INVAL);
}

static void test_share_unshare(void)
{
	volatile u64 *val = page_va(P_SHARE);
	u64 ipa = page_ipa(P_SHARE);
	unsigned long nr;

	*val = 42;

	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_SHARE);
	GUEST_ASSERT_EQ(*val, 42);

	GUEST_ASSERT_EQ(hvc_share(ipa, 1, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);

	GUEST_ASSERT_EQ(hvc_share(ipa, 1, 0, NULL), PVM_INVAL);

	HOST_CMD(CMD_HOST_INC_SHARED, P_SHARE);
	GUEST_ASSERT_EQ(*val, 43);

	GUEST_ASSERT_EQ(hvc_unshare(ipa, 1, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);

	GUEST_ASSERT_EQ(hvc_unshare(ipa, 1, 0, NULL), PVM_INVAL);

	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_SHARE);
	GUEST_ASSERT_EQ(*val, 43);
}

/* A page count of 0 is the legacy single-page form. */
static void test_share_unshare_legacy(void)
{
	u64 ipa = page_ipa(P_SHARE_LEGACY);

	GUEST_ASSERT_EQ(hvc_share(ipa, 0, 0, NULL), PVM_SUCCESS);
	GUEST_ASSERT_EQ(hvc_share(ipa, 0, 0, NULL), PVM_INVAL);
	GUEST_ASSERT_EQ(hvc_unshare(ipa, 0, 0, NULL), PVM_SUCCESS);
	GUEST_ASSERT_EQ(hvc_unshare(ipa, 0, 0, NULL), PVM_INVAL);
}

/* Hyp may share or unshare fewer pages than asked: re-issue for the rest. */
static void range_call(u32 func_id, u64 ipa, u64 nr_pages)
{
	unsigned long nr;

	while (nr_pages) {
		GUEST_ASSERT_EQ(pkvm_hvc(func_id, ipa, nr_pages, 0, &nr), PVM_SUCCESS);
		GUEST_ASSERT(nr >= 1 && nr <= nr_pages);
		ipa += nr * PAGE_SIZE;
		nr_pages -= nr;
	}
}

#define share_range(ipa, n)	range_call(ARM_SMCCC_VENDOR_HYP_KVM_MEM_SHARE_FUNC_ID, ipa, n)
#define unshare_range(ipa, n)	range_call(ARM_SMCCC_VENDOR_HYP_KVM_MEM_UNSHARE_FUNC_ID, ipa, n)

static void test_share_range(void)
{
	int i;

	for (i = 0; i < RANGE_N; i++)
		*page_va(P_RANGE + i) = i + 1;

	share_range(page_ipa(P_RANGE), RANGE_N);
	unshare_range(page_ipa(P_RANGE), RANGE_N);
}

/* Pages the guest never touched are faulted in by the share itself. */
static void test_share_range_unfaulted(void)
{
	int i;

	share_range(page_ipa(P_RANGE_UNFAULTED), RANGE_UNFAULTED_N);
	for (i = 0; i < RANGE_UNFAULTED_N; i++)
		HOST_CMD(CMD_HOST_INC_SHARED, P_RANGE_UNFAULTED + i);
	unshare_range(page_ipa(P_RANGE_UNFAULTED), RANGE_UNFAULTED_N);

	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RANGE_UNFAULTED);
	for (i = 0; i < RANGE_UNFAULTED_N; i++)
		GUEST_ASSERT_EQ(*page_va(P_RANGE_UNFAULTED + i), 1);
}

static void test_relinquish(void)
{
	unsigned long nr;

	/* Poison relinquish: host sees a zeroed page, writes 1, guest reads 1. */
	*page_va(P_RELINQ_POISON) = 42;
	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_RELINQ_POISON), 0, 0), PVM_SUCCESS);
	HOST_CMD(CMD_HOST_CHECK_POISON, P_RELINQ_POISON);
	GUEST_ASSERT_EQ(*page_va(P_RELINQ_POISON), 1);

	/* NO_POISON relinquish: host still sees the guest's last contents. */
	*page_va(P_RELINQ_NOPOISON) = NOPOISON_VAL;
	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_RELINQ_NOPOISON), 0,
				       KVM_FUNC_MEM_RELINQUISH_NO_POISON), PVM_SUCCESS);
	HOST_CMD(CMD_HOST_CHECK_NO_POISON, P_RELINQ_NOPOISON);

	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_RELINQ_NOMAP), 0, 0), PVM_SUCCESS);

	*page_va(P_RELINQ_TWICE) = 7;
	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_RELINQ_TWICE), 0, 0), PVM_SUCCESS);
	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_RELINQ_TWICE), 0, 0), PVM_SUCCESS);

	/* Sharing an IPA after relinquishing it succeeds (host re-donates). */
	*page_va(P_SHARE_AFTER_RELINQ) = 9;
	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_SHARE_AFTER_RELINQ), 0, 0), PVM_SUCCESS);
	GUEST_ASSERT_EQ(hvc_share(page_ipa(P_SHARE_AFTER_RELINQ), 1, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);
	GUEST_ASSERT_EQ(hvc_unshare(page_ipa(P_SHARE_AFTER_RELINQ), 1, 0, &nr), PVM_SUCCESS);
}

/* Dirty every page so teardown poisoning is observable as a zeroed region. */
static void guest_dirty_region(void)
{
	volatile u64 *p = (volatile u64 *)GVA_BASE;
	size_t i;

	for (i = 0; i < GPA_SIZE / sizeof(*p); i++)
		p[i] = NOPOISON_VAL;
}

static void guest_code(void)
{
	pkvm_guest_init();

	test_meminfo();
	test_arg_validation();
	test_share_unshare();
	test_share_unshare_legacy();
	test_share_range();
	test_share_range_unfaulted();
	test_relinquish();

	guest_dirty_region();

	/* Teardown reclaims a page left shared without poisoning it. */
	GUEST_ASSERT_EQ(hvc_share(page_ipa(P_SHARED_AT_TEARDOWN), 1, 0, NULL), PVM_SUCCESS);

	GUEST_DONE();
}

static void guest_share_outside(void)
{
	hvc_share(OUTSIDE_IPA, 1, 0, NULL);
	GUEST_DONE();
}

/*
 * Each fault requires a fresh stage-2 last-level table, and the first one above
 * 512G a fresh table at every level below the root.
 */
static void guest_memcache_pressure(void)
{
	volatile u64 *p = (volatile u64 *)PRESSURE_GVA;
	int i;

	pkvm_guest_init();

	for (i = 0; i < PRESSURE_PAGES; i++)
		p[i * PAGE_SIZE / sizeof(*p)] = i + 1;
	for (i = 0; i < PRESSURE_PAGES; i++)
		GUEST_ASSERT_EQ(p[i * PAGE_SIZE / sizeof(*p)], i + 1);

	GUEST_DONE();
}

/* Set in the guest's copy by the host before the first run. */
static bool split_refault;

static void guest_split(void)
{
	unsigned long nr;
	int i;

	pkvm_guest_init();

	/* With THP behind the memslot, the first touch maps each block whole. */
	HOST_CMD(CMD_HOST_RECORD_LOCKED, 0);
	*page_va(0) = 0;
	*page_va(BLOCK_PAGES) = BLOCK_PAGES;
	HOST_CMD(CMD_HOST_CHECK_BLOCKS, 2);

	for (i = 0; i < SPLIT_PAGES; i++)
		*page_va(i) = i;

	GUEST_ASSERT_EQ(hvc_share(page_ipa(P_SPLIT_SHARE), 1, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);
	HOST_CMD(CMD_HOST_INC_SHARED, P_SPLIT_SHARE);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_SPLIT_SHARE + 1);
	GUEST_ASSERT_EQ(hvc_unshare(page_ipa(P_SPLIT_SHARE), 1, 0, &nr), PVM_SUCCESS);

	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_SPLIT_RELINQ), 0, 0), PVM_SUCCESS);
	HOST_CMD(CMD_HOST_CHECK_POISON, P_SPLIT_RELINQ);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_SPLIT_RELINQ + 1);

	for (i = 0; i < SPLIT_PAGES; i++) {
		u64 want = i == P_SPLIT_SHARE ? i + 1 : i == P_SPLIT_RELINQ ? 1 : i;

		if (i != P_SPLIT_RELINQ || split_refault)
			GUEST_ASSERT_EQ(*page_va(i), want);
	}

	GUEST_DONE();
}

static void guest_range_blocks(void)
{
	unsigned long nr;
	int i;

	pkvm_guest_init();

	HOST_CMD(CMD_HOST_RECORD_LOCKED, 0);
	for (i = 0; i < RBLK_PAGES; i += BLOCK_PAGES)
		*page_va(i) = i;
	HOST_CMD(CMD_HOST_CHECK_BLOCKS, 3);

	for (i = 0; i < RBLK_PAGES; i++)
		*page_va(i) = i;

	share_range(page_ipa(P_RBLK_CROSS), RBLK_CROSS_N);
	for (i = 0; i < RBLK_CROSS_N; i++)
		HOST_CMD(CMD_HOST_INC_SHARED, P_RBLK_CROSS + i);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RBLK_CROSS - 1);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RBLK_CROSS + RBLK_CROSS_N);
	unshare_range(page_ipa(P_RBLK_CROSS), RBLK_CROSS_N);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RBLK_CROSS);

	/* Unsharing one page of a block shared whole splits a guest-shared block. */
	GUEST_ASSERT_EQ(hvc_share(page_ipa(P_RBLK_WHOLE), BLOCK_PAGES, 0, &nr), PVM_SUCCESS);
	HOST_CMD(CMD_HOST_RECORD_NR, nr);
	share_range(page_ipa(P_RBLK_WHOLE) + nr * PAGE_SIZE, BLOCK_PAGES - nr);
	HOST_CMD(CMD_HOST_INC_SHARED, P_RBLK_HOLE);
	GUEST_ASSERT_EQ(hvc_unshare(page_ipa(P_RBLK_HOLE), 1, 0, &nr), PVM_SUCCESS);
	GUEST_ASSERT_EQ(nr, 1);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RBLK_HOLE);
	HOST_CMD(CMD_HOST_INC_SHARED, P_RBLK_WHOLE);
	HOST_CMD(CMD_HOST_INC_SHARED, P_RBLK_HOLE + 1);
	unshare_range(page_ipa(P_RBLK_WHOLE), P_RBLK_HOLE - P_RBLK_WHOLE);
	unshare_range(page_ipa(P_RBLK_HOLE + 1), RBLK_PAGES - P_RBLK_HOLE - 1);
	HOST_CMD(CMD_HOST_ACCESS_PRIVATE, P_RBLK_WHOLE);

	for (i = 0; i < RBLK_PAGES; i++) {
		bool crossed = i >= P_RBLK_CROSS && i < P_RBLK_CROSS + RBLK_CROSS_N;
		bool incd = i == P_RBLK_WHOLE || i == P_RBLK_HOLE || i == P_RBLK_HOLE + 1;

		GUEST_ASSERT_EQ(*page_va(i), i + crossed + incd);
	}

	GUEST_DONE();
}

static void guest_touch_one_page(void)
{
	pkvm_guest_init();

	*page_va(0) = 1;

	GUEST_DONE();
}

static void guest_relinquish_unaligned(void)
{
	pkvm_guest_init();

	GUEST_ASSERT_EQ(hvc_relinquish(page_ipa(P_SHARE) + 0x80, 0, 0), PVM_INVAL);

	GUEST_DONE();
}

static sigjmp_buf sigsegv_jmpbuf;
static volatile void *sigsegv_expected;

static u64 *host_page(struct kvm_vm *vm, int idx)
{
	struct userspace_mem_region *region = memslot2region(vm, GUEST_MEMSLOT);

	return (u64 *)((char *)region->host_mem + (size_t)idx * PAGE_SIZE);
}

static void sigsegv_handler(int sig, siginfo_t *si, void *ctx)
{
	TEST_ASSERT(si->si_addr == sigsegv_expected,
		    "SIGSEGV at %p, expected %p", si->si_addr, sigsegv_expected);
	siglongjmp(sigsegv_jmpbuf, 1);
}

static void host_access_private(struct kvm_vm *vm, int idx)
{
	struct sigaction old, sa = {
		.sa_sigaction	= sigsegv_handler,
		.sa_flags	= SA_SIGINFO,
	};
	volatile u64 *p = host_page(vm, idx);
	bool faulted = false;

	sigsegv_expected = (void *)p;
	sigaction(SIGSEGV, &sa, &old);
	if (sigsetjmp(sigsegv_jmpbuf, 1) == 0)
		(*p)++;
	else
		faulted = true;
	sigaction(SIGSEGV, &old, NULL);

	TEST_ASSERT(faulted, "Host accessed private guest memory without faulting");
}

static size_t locked_before;
static bool blocks_mapped;
static u64 whole_share_nr;

static void on_sync(struct kvm_vm *vm, struct ucall *uc)
{
	u64 *p = host_page(vm, uc->args[2]);

	switch (uc->args[1]) {
	case CMD_HOST_INC_SHARED:
		(*p)++;
		break;
	case CMD_HOST_ACCESS_PRIVATE:
		host_access_private(vm, uc->args[2]);
		break;
	case CMD_HOST_CHECK_POISON:
		TEST_ASSERT_EQ(*p, 0);
		*p = 1;
		break;
	case CMD_HOST_CHECK_NO_POISON:
		TEST_ASSERT_EQ(*p, NOPOISON_VAL);
		break;
	case CMD_HOST_RECORD_LOCKED:
		locked_before = pkvm_host_locked_vm();
		break;
	case CMD_HOST_CHECK_BLOCKS:
		/* The host accounts a block mapping in full when it maps it. */
		blocks_mapped = pkvm_host_locked_vm() - locked_before >= uc->args[2] * BLOCK_SIZE;
		break;
	case CMD_HOST_RECORD_NR:
		whole_share_nr = uc->args[2];
		break;
	default:
		TEST_FAIL("Unexpected guest command %lu", uc->args[1]);
	}
}

static void assert_page(struct kvm_vm *vm, int idx, u64 val, const char *when)
{
	u64 *p = host_page(vm, idx);
	size_t i;

	for (i = 0; i < PAGE_SIZE / sizeof(*p); i++)
		TEST_ASSERT(p[i] == val, "Guest page %d holds 0x%lx, not 0x%lx, %s",
			    idx, p[i], val, when);
}

static void test_run(enum vm_mem_backing_src_type src_type, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int i;

	if (vm_guest_mode_params[VM_MODE_DEFAULT].page_size != PAGE_SIZE) {
		ksft_test_result_skip("%s: guest page size is not %u\n", name, PAGE_SIZE);
		return;
	}

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_code);
	vm_userspace_mem_region_add(vm, src_type, GPA_BASE, GUEST_MEMSLOT, GPA_PAGES, 0);
	virt_map(vm, GVA_BASE, GPA_BASE, GPA_PAGES);
	for (i = 0; i < GPA_PAGES; i++)
		assert_page(vm, i, 0, "before the first run");

	pkvm_run_loop(vcpu, on_sync);

	kvm_vm_release(vm);
	for (i = 0; i < GPA_PAGES; i++)
		assert_page(vm, i, i == P_SHARED_AT_TEARDOWN ? NOPOISON_VAL : 0, "after teardown");
	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

/*
 * Sharing an unbacked IPA is not a guest-visible rejection: EL2 requests that
 * the host fault the page in, which fails, so KVM_RUN itself fails.
 */
static void test_share_outside_memslot(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int ret;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_share_outside);

	ret = _vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == EFAULT,
		    "share of an unbacked IPA did not fail KVM_RUN with -EFAULT (ret=%d, errno=%d)",
		    ret, errno);

	kvm_vm_free(vm);

	ksft_test_result_pass("share of an unbacked IPA fails KVM_RUN\n");
}

static void test_memcache_pressure(void)
{
	const char *name = "faults that each require fresh stage-2 tables";
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	int i;

	if (vm_guest_mode_params[VM_MODE_DEFAULT].page_size != PAGE_SIZE) {
		ksft_test_result_skip("%s: guest page size is not %u\n", name, PAGE_SIZE);
		return;
	}

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_memcache_pressure);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS, PRESSURE_GPA, PRESSURE_MEMSLOT,
				    PRESSURE_SIZE / PAGE_SIZE, 0);
	for (i = 0; i < PRESSURE_PAGES; i++)
		virt_pg_map(vm, PRESSURE_GVA + i * PAGE_SIZE, PRESSURE_GPA + i * BLOCK_SIZE);

	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

static void test_split(bool refault, const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	if (vm_guest_mode_params[VM_MODE_DEFAULT].page_size != PAGE_SIZE) {
		ksft_test_result_skip("%s: guest page size is not %u\n", name, PAGE_SIZE);
		return;
	}
	if (!thp_configured()) {
		ksft_test_result_skip("%s: THP not configured\n", name);
		return;
	}

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_split);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS_THP, GPA_BASE, GUEST_MEMSLOT,
				    SPLIT_PAGES, 0);
	virt_map(vm, GVA_BASE, GPA_BASE, SPLIT_PAGES);
	write_guest_global(vm, split_refault, refault);

	pkvm_run_loop(vcpu, on_sync);
	kvm_vm_free(vm);

	if (blocks_mapped)
		ksft_test_result_pass("%s\n", name);
	else
		ksft_test_result_skip("%s: no 2M THP behind the memslot\n", name);
}

static void test_range_blocks(const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	if (vm_guest_mode_params[VM_MODE_DEFAULT].page_size != PAGE_SIZE) {
		ksft_test_result_skip("%s: guest page size is not %u\n", name, PAGE_SIZE);
		return;
	}
	if (!thp_configured()) {
		ksft_test_result_skip("%s: THP not configured\n", name);
		return;
	}

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_range_blocks);
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS_THP, GPA_BASE, GUEST_MEMSLOT,
				    RBLK_PAGES, 0);
	virt_map(vm, GVA_BASE, GPA_BASE, RBLK_PAGES);

	pkvm_run_loop(vcpu, on_sync);
	kvm_vm_free(vm);

	if (!blocks_mapped) {
		ksft_test_result_skip("%s: no 2M THP behind the memslot\n", name);
		return;
	}
	/* Mapped as a block, a range covering it shares it whole. */
	TEST_ASSERT_EQ(whole_share_nr, BLOCK_PAGES);
	ksft_test_result_pass("%s\n", name);
}

/* Free pages in the default hugetlb pool. */
static unsigned long hugetlb_free_pages(void)
{
	unsigned long nr = 0;
	char line[64];
	FILE *f;

	f = fopen("/proc/meminfo", "r");
	TEST_ASSERT(f, "fopen /proc/meminfo");

	while (fgets(line, sizeof(line), f)) {
		if (sscanf(line, "HugePages_Free: %lu", &nr) == 1)
			break;
	}
	fclose(f);

	return nr;
}

/* Hugetlb pages aren't swap-backed, so the first fault on them fails. */
static void test_hugetlb_refused(const char *name)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;
	size_t npages;
	int ret;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_touch_one_page);
	npages = get_backing_src_pagesz(VM_MEM_SRC_ANONYMOUS_HUGETLB) / vm->page_size;
	vm_userspace_mem_region_add(vm, VM_MEM_SRC_ANONYMOUS_HUGETLB, GPA_BASE, GUEST_MEMSLOT,
				    npages, 0);
	virt_map(vm, GVA_BASE, GPA_BASE, 1);

	ret = _vcpu_run(vcpu);
	TEST_ASSERT(ret == -1 && errno == EIO,
		    "hugetlb-backed memslot: KVM_RUN rc %d errno %d", ret, errno);

	kvm_vm_free(vm);

	ksft_test_result_pass("%s\n", name);
}

static void test_relinquish_unaligned(void)
{
	struct kvm_vcpu *vcpu;
	struct kvm_vm *vm;

	vm = pkvm_vm_create_with_one_vcpu(&vcpu, guest_relinquish_unaligned);
	pkvm_run_loop(vcpu, NULL);
	kvm_vm_free(vm);

	ksft_test_result_pass("unaligned relinquish fails\n");
}

int main(void)
{
	const char *refault = "a page relinquished from a split block faults back in";
	const char *hugetlb = "hugetlb memory rejected for a protected VM";

	TEST_REQUIRE(kvm_check_cap(KVM_CAP_ARM_PROTECTED_VM));

	ksft_print_header();
	ksft_set_plan(9);

	test_run(VM_MEM_SRC_ANONYMOUS, "share/unshare/relinquish, anonymous memory");

	if (thp_configured())
		test_run(VM_MEM_SRC_ANONYMOUS_THP, "share/unshare/relinquish, THP (best-effort)");
	else
		ksft_test_result_skip("share/unshare/relinquish, THP: not configured\n");

	if (!HUGETLB_REFUSED)
		ksft_test_result_skip("%s: the host maps hugetlb pages into it\n", hugetlb);
	else if (!hugetlb_free_pages())
		ksft_test_result_skip("%s: no hugetlb pages free\n", hugetlb);
	else
		test_hugetlb_refused(hugetlb);

	test_share_outside_memslot();
	test_memcache_pressure();

	if (RELINQUISH_CHECKS_ALIGNMENT)
		test_relinquish_unaligned();
	else
		ksft_test_result_skip("unaligned relinquish fails: EL2 does not check alignment\n");

	test_split(false, "share and relinquish of one page split a 2M block");
	if (SPLIT_BLOCK_REFAULTS)
		test_split(true, refault);
	else
		ksft_test_result_skip("%s: the host doesn't map one page into a split block\n",
				      refault);

	test_range_blocks("ranged share across 2M blocks, and a block shared whole then split");

	ksft_finished();
}
