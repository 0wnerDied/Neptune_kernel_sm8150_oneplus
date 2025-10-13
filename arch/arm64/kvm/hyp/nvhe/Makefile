# SPDX-License-Identifier: GPL-2.0

lib-objs := clear_page.o copy_page.o memcpy.o memset.o tishift.o
lib-objs := $(addprefix ../../../lib/, $(lib-objs))

CFLAGS_switch.nvhe.o += -Wno-override-init

hyp-obj-y := timer-sr.o sysreg-sr.o debug-sr.o switch.o tlb.o hyp-init.o host.o \
	 hyp-main.o hyp-smp.o psci-relay.o alloc.o early_alloc.o page_alloc.o \
	 cache.o setup.o mm.o mem_protect.o sys_regs.o pkvm.o stacktrace.o ffa.o \
	 iommu.o serial.o power/hvc.o
hyp-obj-y += ../vgic-v3-sr.o ../aarch32.o ../vgic-v2-cpuif-proxy.o ../entry.o \
	 ../hyp-entry.o ../exception.o ../pgtable.o ../vgic-v5-sr.o
hyp-obj-y += ../../config.o
hyp-obj-y += ../../../kernel/smccc-call.o
hyp-obj-$(CONFIG_LIST_HARDENED) += list_debug.o
hyp-obj-$(CONFIG_NVHE_EL2_TRACING) += clock.o trace.o events.o
hyp-obj-$(CONFIG_PKVM_FTRACE) += ftrace.o
hyp-obj-$(CONFIG_MODULES) += modules.o
hyp-obj-y += $(lib-objs)

KBUILD_CFLAGS += -D __NO_FORTIFY

HYP_SMMU_V3_DRV_PATH := ../../../../../drivers/iommu/arm/arm-smmu-v3

# Built-in only, the module builds the hypervisor part from pkvm/nested/Kbuild.
ifeq ($(CONFIG_ARM_SMMU_V3_PKVM),y)
hyp-obj-y += $(HYP_SMMU_V3_DRV_PATH)/pkvm/nested/arm-smmu-v3-hyp.o \
	$(HYP_SMMU_V3_DRV_PATH)/arm-smmu-v3-common-lib.o ../../../../../lib/hweight.o \
	$(HYP_SMMU_V3_DRV_PATH)/../../io-pgtable-arm.o \
	$(HYP_SMMU_V3_DRV_PATH)/pkvm/arm-smmu-v3-lib-hyp.o
endif

ifeq ($(CONFIG_ARM_SMMU_V3_PKVM_PV),y)
hyp-obj-y += $(HYP_SMMU_V3_DRV_PATH)/pkvm/pv/arm-smmu-v3-pv.o \
	$(HYP_SMMU_V3_DRV_PATH)/arm-smmu-v3-common-lib.o ../../../../../lib/hweight.o \
	$(HYP_SMMU_V3_DRV_PATH)/../../io-pgtable-arm.o \
	$(HYP_SMMU_V3_DRV_PATH)/pkvm/arm-smmu-v3-lib-hyp.o
endif

# Path to simple_ring_buffer.c
CFLAGS_trace.nvhe.o += -I$(srctree)/kernel/trace/

$(obj)/hyp.lds: $(src)/hyp.lds.S FORCE
	$(call if_changed_dep,cpp_lds_S)

include $(srctree)/arch/arm64/kvm/hyp/nvhe/Makefile.nvhe

CFLAGS_REMOVE_trace.nvhe.o := -fpatchable-function-entry=2
CFLAGS_REMOVE_events.nvhe.o := -fpatchable-function-entry=2
CFLAGS_REMOVE_ftrace.nvhe.o := -fpatchable-function-entry=2
CFLAGS_REMOVE_setup.nvhe.o := -fpatchable-function-entry=2
CFLAGS_REMOVE_stacktrace.nvhe.o := -fpatchable-function-entry=2

obj-y := kvm_nvhe.o

ifeq ($(CONFIG_UBSAN_KVM_EL2),y)
UBSAN_SANITIZE := y
# Always use brk and not hooks
ccflags-y += $(CFLAGS_UBSAN_TRAP)
endif
