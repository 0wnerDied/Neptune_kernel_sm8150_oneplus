# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_ARM_SMMU_V3) += arm_smmu_v3.o
arm_smmu_v3-y := arm-smmu-v3.o arm-smmu-v3-common-lib.o arm-smmu-v3-common.o
arm_smmu_v3-$(CONFIG_ARM_SMMU_V3_IOMMUFD) += arm-smmu-v3-iommufd.o
arm_smmu_v3-$(CONFIG_ARM_SMMU_V3_SVA) += arm-smmu-v3-sva.o
arm_smmu_v3-$(CONFIG_TEGRA241_CMDQV) += tegra241-cmdqv.o

obj-$(CONFIG_ARM_SMMU_V3_PKVM) += arm_smmu_v3_kvm.o
arm_smmu_v3_kvm-y := arm-smmu-v3-pkvm-init.o

# As a module, the hypervisor part is linked in from pkvm/nested/Kbuild.
ifeq ($(CONFIG_ARM_SMMU_V3_PKVM),m)
arm_smmu_v3_kvm-y += pkvm/nested/kvm_nvhe.o
$(obj)/pkvm/nested/kvm_nvhe.o: FORCE
	$(Q)$(MAKE) $(build)=$(obj)/pkvm/nested $(obj)/pkvm/nested/kvm_nvhe.o
clean-files += pkvm/nested/hyp.lds pkvm/nested/hyp-reloc.S
endif

obj-$(CONFIG_ARM_SMMU_V3_KUNIT_TEST) += arm-smmu-v3-test.o
