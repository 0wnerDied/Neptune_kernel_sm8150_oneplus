hyp-obj-y := pkvm-smc.o
include $(srctree)/arch/arm64/kvm/hyp/nvhe/Makefile.module

# For HYP_EVENT_FILE, included from <nvhe/trace/define_events.h>.
ccflags-y += -I$(src)
