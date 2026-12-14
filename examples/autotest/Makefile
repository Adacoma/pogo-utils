# Use the existing SDK PFFS rules for firmware and native builds.
MAKEFILE_DIR := autotest
POGOUTILS_EXCLUDED_SRCS := magnetometer_calibration.c magnetometer_calibration_flash_store.c
override SIM_LOCAL_FLASH_SRCS :=
include ../magnetometer_heading_detection/Makefile

ifneq ($(CLANG),1)
ifneq ($(strip $(CC_normal)),)
GCC_PATH := $(patsubst %/include,%,$(shell $(CC_normal) $(CPUFLAGS) -print-file-name=include))
endif
endif

# Override test rounds and outputs from the command line after a clean build.
SIM_CFLAGS += $(AUTOTEST_CPPFLAGS)
POGOBIN_CFLAGS += $(AUTOTEST_CPPFLAGS)
