# Share go_straight's SDK, PFFS and firmware size rules.
override MAKEFILE_DIR := run_and_tumble
POGOUTILS_EXCLUDED_SRCS := magnetometer_calibration.c \
    magnetometer_calibration_flash_store.c
include ../go_straight/Makefile

# Use matching control headers and objects even if the installed archive is older.
SIM_LOCAL_CONTROL_SRCS := kinematics.c heading_PID.c calibrated_motors.c \
    wall_avoidance_magnetometer.c magnetometer_heading_detection.c
SIM_LOCAL_CONTROL_OBJECTS := $(patsubst %.c,$(BUILD_DIR)/sim/%_local.o,$(SIM_LOCAL_CONTROL_SRCS))
SIM_OBJECTS += $(SIM_LOCAL_CONTROL_OBJECTS)
$(SIM_TARGET): $(SIM_LOCAL_CONTROL_OBJECTS)
$(SIM_LOCAL_CONTROL_OBJECTS): Makefile $(MAKEFILE_PATH)
-include $(SIM_LOCAL_CONTROL_OBJECTS:.o=.d)
