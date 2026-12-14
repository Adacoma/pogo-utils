# Share the flash shell's SDK PFFS simulator and firmware link rules.
MAKEFILE_DIR := probe
POGOUTILS_EXCLUDED_SRCS := magnetometer_calibration.c magnetometer_calibration_flash_store.c
override SIM_LOCAL_FLASH_SRCS :=
include ../magnetometer_heading_detection/Makefile

# The SDK's initial GCC_PATH lookup can see the host compiler. Use the actual
# cross compiler's header directory when the firmware tool rules are loaded.
ifneq ($(CLANG),1)
ifneq ($(strip $(CC_normal)),)
GCC_PATH := $(patsubst %/include,%,$(shell $(CC_normal) $(CPUFLAGS) -print-file-name=include))
endif
endif

# Override capture capacity the same way for native and firmware builds.
SIM_CFLAGS += $(PROBE_CPPFLAGS)
POGOBIN_CFLAGS += $(PROBE_CPPFLAGS)
