# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src)/st -I$(src)/st/inc

obj-$(CONFIG_STMVL53L1) += stmvl53l1.o
stmvl53l1-y := laser.o platform.o ipp.o
stmvl53l1-y += st/src/vl53l1_api.o st/src/vl53l1_api_core.o
stmvl53l1-y += st/src/vl53l1_api_strings.o st/src/vl53l1_error_strings.o
stmvl53l1-y += st/src/vl53l1_core.o st/src/vl53l1_register_funcs.o
stmvl53l1-y += st/src/vl53l1_api_preset_modes.o st/src/vl53l1_api_calibration.o
stmvl53l1-y += st/src/vl53l1_silicon_core.o st/src/vl53l1_zone_presets.o
stmvl53l1-y += st/src/vl53l1_nvm.o st/src/vl53l1_api_debug.o
stmvl53l1-y += st/src/vl53l1_core_support.o st/src/vl53l1_wait.o
stmvl53l1-y += st/src/vl53l1_nvm_debug.o
