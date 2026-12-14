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

# Optional mixed simulation using the same diagnostic sender as the firmware.
ifeq ($(PROBE_AUTOTEST_DEMO),1)
SIM_CFLAGS += -DPROBE_AUTOTEST_DEMO -DAUTOTEST_SAVE=0 -DAUTOTEST_BROADCAST=1 -DAUTOTEST_MOTORS=0
AUTOTEST_DEMO_OBJECT := build/sim/autotest_runner.o
SIM_OBJECTS += $(AUTOTEST_DEMO_OBJECT)
$(SIM_TARGET): $(AUTOTEST_DEMO_OBJECT)
$(AUTOTEST_DEMO_OBJECT): ../autotest/runner.c | $(BUILD_DIR)/sim
	$(SIM_CC) $(SIM_CFLAGS) -c $< -o $@
-include $(AUTOTEST_DEMO_OBJECT:.o=.d)
endif
