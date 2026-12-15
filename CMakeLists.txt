cmake_minimum_required(VERSION 3.16)
project(pogo-utils VERSION 0.1.0 LANGUAGES C CXX)
include(GNUInstallDirs)

set(CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake/modules" ${CMAKE_MODULE_PATH})

# Set C++ and C standards
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)


# PFFS has one maintained implementation in the Pogobot SDK. Native builds
# compile those sources for Pogosim; firmware links them from libpogobot.a.
set(POGO_SDK "${CMAKE_CURRENT_SOURCE_DIR}/pogobot-sdk" CACHE PATH "Pogobot SDK with PFFS v4 headers and portable sources")
set(PFFS_SOURCE_DIR "${POGO_SDK}/src/pffs")
if(NOT EXISTS "${PFFS_SOURCE_DIR}/flash_file_read.c")
    message(FATAL_ERROR "Refresh the Pogobot SDK with PFFS support; set -DPOGO_SDK=/path/to/sdk")
endif()
set(PFFS_CORE_SOURCES
    ${PFFS_SOURCE_DIR}/flash_file_read.c ${PFFS_SOURCE_DIR}/flash_file_secure.c
    ${PFFS_SOURCE_DIR}/flash_file_name.c ${PFFS_SOURCE_DIR}/flash_file_write.c
    ${PFFS_SOURCE_DIR}/flash_file_status.c ${PFFS_SOURCE_DIR}/flash_log.c)
# Make the public forwarding headers available to library consumers and tests.
include_directories(${POGO_SDK}/includes)

# Collect source files
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_SOURCE_DIR}/src/*.c"
)
list(FILTER SOURCES EXCLUDE REGEX "/(pogobot-sdk|examples)/.*$")

# Create library target
add_library(${PROJECT_NAME} ${SOURCES} ${PFFS_CORE_SOURCES})
target_compile_definitions(${PROJECT_NAME} PRIVATE POGOBOT_PFFS_SIMULATOR)

# Include directories
target_include_directories(${PROJECT_NAME}
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${POGO_SDK}/includes
)

target_compile_definitions(${PROJECT_NAME}
    PUBLIC
        DATA_DIR="${CMAKE_INSTALL_FULL_DATADIR}/${PROJECT_NAME}"
)

# Link libraries
target_link_libraries(${PROJECT_NAME}
    PUBLIC
)

# Set compile options
#target_compile_options(${PROJECT_NAME}
#    PRIVATE
#        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wunused-parameter -O3 -msse4.1 -mpclmul -march=native>
#        $<$<CXX_COMPILER_ID:MSVC>:/W4 /O2 /arch:AVX2>
#)

#target_compile_options(${PROJECT_NAME}
#    PRIVATE
#        $<$<CXX_COMPILER_ID:GNU>:-Wall -Wextra -Wunused-parameter -O3 -msse4.1 -mpclmul -march=native>
#        $<$<CXX_COMPILER_ID:Clang>:-Wall -Wextra -Wunused-parameter -O3 -msse4.1 -mpclmul -march=native>
#        $<$<CXX_COMPILER_ID:MSVC>:/W4 /O2 /arch:AVX2>
#)

target_compile_options(${PROJECT_NAME}
    PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:
            $<$<CONFIG:Release>:-Wall -Wextra -Wunused-parameter -Os -DNDEBUG>
            $<$<CONFIG:Debug>:-Wall -Wextra -Wunused-parameter -g -Og -DDEBUG>
        >
)

# Install rules
install(TARGETS ${PROJECT_NAME}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}  # Shared libraries (.so, .dylib)
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}  # Static libraries (.a)
    #RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}  # Executables (if any)
)

# Install header files
install(DIRECTORY ${CMAKE_SOURCE_DIR}/src/pogo-utils/  # Path to the header files
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/${PROJECT_NAME}  # Install location
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"  # Only install public headers
    PATTERN "*_internal.h" EXCLUDE
)

install(DIRECTORY ${POGO_SDK}/includes/pffs/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/pffs FILES_MATCHING PATTERN "*.h")

# Generate and install CMake config files
include(CMakePackageConfigHelpers)
write_basic_package_version_file(
    "${PROJECT_NAME}ConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}
)

include(CTest)
if(BUILD_TESTING)
    # Pure host regression fixtures: no simulation, hardware or serial device.
    add_executable(test_numeric_regressions tests/test_numeric_regressions.c
        src/pogo-utils/MLP_int8_dyn_act.c src/pogo-utils/fixp.c)
    target_include_directories(test_numeric_regressions PRIVATE ${CMAKE_SOURCE_DIR})
    target_link_libraries(test_numeric_regressions PRIVATE m)
    add_test(NAME numeric_regressions COMMAND test_numeric_regressions)

    add_executable(test_optimizer_regressions tests/test_optimizer_regressions.c
        src/pogo-utils/optim.c src/pogo-utils/tiny_alloc.c
        src/pogo-utils/oneplusone_es.c src/pogo-utils/spsa.c src/pogo-utils/pgpe.c
        src/pogo-utils/sep_cmaes.c src/pogo-utils/social_learning.c src/pogo-utils/hit.c)
    target_include_directories(test_optimizer_regressions PRIVATE ${CMAKE_SOURCE_DIR})
    target_link_libraries(test_optimizer_regressions PRIVATE m)
    add_test(NAME optimizer_regressions COMMAND test_optimizer_regressions)

    add_executable(test_ssr_regressions tests/test_ssr_regressions.c src/pogo-utils/ssr_colors.c)
    target_include_directories(test_ssr_regressions PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/control_stubs ${CMAKE_SOURCE_DIR})
    target_link_libraries(test_ssr_regressions PRIVATE m)
    add_test(NAME ssr_regressions COMMAND test_ssr_regressions)

    # Reuse the SSR fixture with an array smaller than the five default classes.
    add_executable(test_ssr_small_classes tests/test_ssr_regressions.c src/pogo-utils/ssr_colors.c)
    target_include_directories(test_ssr_small_classes PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/control_stubs ${CMAKE_SOURCE_DIR})
    target_compile_definitions(test_ssr_small_classes PRIVATE SSR_MAX_CLASSES=2)
    target_link_libraries(test_ssr_small_classes PRIVATE m)
    add_test(NAME ssr_small_classes COMMAND test_ssr_small_classes)

    add_executable(test_legacy_avoidance tests/test_legacy_avoidance.c
        src/pogo-utils/wall_avoidance.c src/pogo-utils/wall_avoidance_heading.c)
    target_include_directories(test_legacy_avoidance PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/control_stubs ${CMAKE_SOURCE_DIR})
    target_link_libraries(test_legacy_avoidance PRIVATE m)
    add_test(NAME legacy_avoidance COMMAND test_legacy_avoidance)
    set_tests_properties(legacy_avoidance PROPERTIES TIMEOUT 5)

    # Check the run/tumble policy with the actual motion pipeline and fake I/O.
    add_executable(test_run_and_tumble tests/test_run_and_tumble.c
        src/pogo-utils/kinematics.c src/pogo-utils/heading_PID.c
        src/pogo-utils/calibrated_motors.c src/pogo-utils/wall_avoidance_magnetometer.c)
    target_include_directories(test_run_and_tumble PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/control_stubs ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(test_run_and_tumble PRIVATE m)
    add_test(NAME run_and_tumble COMMAND test_run_and_tumble)

    add_executable(test_vote_gossip tests/test_vote_gossip.c)
    target_include_directories(test_vote_gossip PRIVATE ${CMAKE_SOURCE_DIR})
    add_test(NAME vote_gossip COMMAND test_vote_gossip)

    # Exercise the actual firmware transfer engine and Python host client over
    # pipes with strict NOR mocks. No serial device or simulator is launched.
    find_package(Python3 3.8 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
            add_test(NAME compile_capacities COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/tests/test_compile_capacities.py
                ${CMAKE_C_COMPILER} ${CMAKE_SOURCE_DIR})
            add_test(NAME esn_configuration COMMAND ${Python3_EXECUTABLE}
                ${CMAKE_SOURCE_DIR}/tests/test_esn_configuration.py
                ${CMAKE_C_COMPILER} ${CMAKE_SOURCE_DIR})
            # Catch stale source/object paths in the shared example Makefiles
            # without requiring simulator libraries or running any example.
            find_program(POGO_TEST_MAKE NAMES gmake make)
            if(POGO_TEST_MAKE)
                add_test(NAME example_makefiles COMMAND ${Python3_EXECUTABLE}
                    ${CMAKE_SOURCE_DIR}/tests/test_example_makefiles.py
                    ${CMAKE_C_COMPILER} ${CMAKE_CXX_COMPILER} ${POGO_TEST_MAKE}
                    ${CMAKE_SOURCE_DIR})
                set_tests_properties(example_makefiles PROPERTIES TIMEOUT 60)
            endif()
        endif()
        add_executable(pffs_transfer_bridge tests/pffs_transfer_bridge.c
            examples/flash_file/transfer.c ${PFFS_SOURCE_DIR}/flash_log.c
            ${PFFS_SOURCE_DIR}/flash_file_read.c ${PFFS_SOURCE_DIR}/flash_file_secure.c
            ${PFFS_SOURCE_DIR}/flash_file_name.c ${PFFS_SOURCE_DIR}/flash_file_write.c)
        target_include_directories(pffs_transfer_bridge BEFORE PRIVATE
            ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR})
        target_compile_definitions(pffs_transfer_bridge PRIVATE REAL_ROBOT)
        add_test(NAME pffs_transfer COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/tests/test_pffs_transfer.py $<TARGET_FILE:pffs_transfer_bridge>)
        set_tests_properties(pffs_transfer PROPERTIES TIMEOUT 60)

        # Parse a multi-page JSON snapshot read back through the SDK.
        add_executable(test_probe_capture tests/test_probe_capture.c
            examples/probe/capture.c ${PFFS_CORE_SOURCES})
        target_include_directories(test_probe_capture BEFORE PRIVATE
            ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR})
        target_compile_definitions(test_probe_capture PRIVATE POGOBOT_PFFS_SIMULATOR)
        add_test(NAME probe_capture COMMAND ${Python3_EXECUTABLE}
            ${CMAKE_SOURCE_DIR}/tests/test_probe_json.py $<TARGET_FILE:test_probe_capture>)
    endif()

    # The formatting core is standalone: no SDK, flash, LUTs, or libc printf
    # dependency from production objects. Tests supply a capturing transport.
    add_executable(test_print_format tests/test_print_format.c
        src/pogo-utils/print_format.c src/pogo-utils/fixp_print.c)
    target_include_directories(test_print_format PRIVATE ${CMAKE_SOURCE_DIR})
    add_test(NAME print_format COMMAND test_print_format)

    # Exercise report saving and recovery from a lost IR chunk using the real probe.
    add_executable(test_autotest tests/test_autotest.c examples/autotest/runner.c
        examples/probe/capture.c ${PFFS_CORE_SOURCES})
    target_include_directories(test_autotest BEFORE PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/autotest_stubs ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR})
    target_compile_definitions(test_autotest PRIVATE
        POGOBOT_PFFS_SIMULATOR AUTOTEST_SAVE=1 AUTOTEST_BROADCAST=1)
    add_test(NAME autotest_report COMMAND test_autotest)

    # Check both formatting-time I/O absence and one-page service limits on
    # the physical NOR branch, without executing firmware or a simulation.
    add_executable(test_print_log_nor tests/test_print_log_nor.c
        src/pogo-utils/print_format.c src/pogo-utils/print_log.c
        ${PFFS_SOURCE_DIR}/flash_file_read.c ${PFFS_SOURCE_DIR}/flash_file_secure.c
        ${PFFS_SOURCE_DIR}/flash_file_name.c ${PFFS_SOURCE_DIR}/flash_file_write.c
        ${PFFS_SOURCE_DIR}/flash_log.c)
    target_include_directories(test_print_log_nor BEFORE PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR})
    target_compile_definitions(test_print_log_nor PRIVATE REAL_ROBOT)
    add_test(NAME print_log_nor COMMAND test_print_log_nor)

    # Run the real example startup with NOR mocks, including its opt-in clear
    # policy. No Pogosim scheduler, hardware or serial transport is involved.
    foreach(PRINT_LOG_CLEAR IN ITEMS 0 1)
        set(PRINT_LOG_EXAMPLE_TEST test_print_log_example_${PRINT_LOG_CLEAR})
        add_executable(${PRINT_LOG_EXAMPLE_TEST} tests/test_print_log_example.c
            src/pogo-utils/print_format.c src/pogo-utils/print_log.c ${PFFS_CORE_SOURCES})
        target_include_directories(${PRINT_LOG_EXAMPLE_TEST} BEFORE PRIVATE
            ${CMAKE_SOURCE_DIR}/tests/print_log_example_stubs
            ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR})
        target_compile_definitions(${PRINT_LOG_EXAMPLE_TEST} PRIVATE
            REAL_ROBOT PRINT_LOG_CLEAR_ON_BOOT=${PRINT_LOG_CLEAR})
        add_test(NAME print_log_example_${PRINT_LOG_CLEAR} COMMAND ${PRINT_LOG_EXAMPLE_TEST})
    endforeach()

    add_executable(test_flash_file
        tests/test_flash_file.c)
    target_link_libraries(test_flash_file
        PRIVATE ${PROJECT_NAME})
    add_test(NAME flash_file
        COMMAND test_flash_file)

    # Compile the physical erase branch against a strict NOR page-program
    # model; the regular simulator mock permits overwriting without erase.
    add_executable(test_flash_file_nor
        tests/test_flash_file_nor.c
        ${PFFS_SOURCE_DIR}/flash_file_read.c
        ${PFFS_SOURCE_DIR}/flash_file_secure.c
        ${PFFS_SOURCE_DIR}/flash_file_name.c
        ${PFFS_SOURCE_DIR}/flash_file_write.c
        ${PFFS_SOURCE_DIR}/flash_file_status.c)
    target_include_directories(test_flash_file_nor BEFORE PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR})
    target_compile_definitions(test_flash_file_nor PRIVATE REAL_ROBOT)
    add_test(NAME flash_file_nor COMMAND test_flash_file_nor)

    # Exercise append logging against the same one-way NOR programming model.
    add_executable(test_flash_log_nor
        tests/test_flash_log_nor.c
        ${PFFS_SOURCE_DIR}/flash_file_read.c
        ${PFFS_SOURCE_DIR}/flash_file_secure.c
        ${PFFS_SOURCE_DIR}/flash_file_name.c
        ${PFFS_SOURCE_DIR}/flash_file_write.c
        ${PFFS_SOURCE_DIR}/flash_log.c)
    target_include_directories(test_flash_log_nor BEFORE PRIVATE
        ${CMAKE_SOURCE_DIR}/tests/stubs ${CMAKE_SOURCE_DIR})
    target_compile_definitions(test_flash_log_nor PRIVATE REAL_ROBOT)
    add_test(NAME flash_log_nor COMMAND test_flash_log_nor)

    add_executable(test_magnetometer_calibration_flash
        tests/test_magnetometer_calibration_flash.c)
    target_link_libraries(test_magnetometer_calibration_flash
        PRIVATE ${PROJECT_NAME} m)
    add_test(NAME magnetometer_calibration_flash
        COMMAND test_magnetometer_calibration_flash)
endif()

###### BUILD EXAMPLES ######
# Find all subdirectories in examples
file(GLOB EXAMPLE_DIRS RELATIVE ${CMAKE_SOURCE_DIR}/examples ${CMAKE_SOURCE_DIR}/examples/*)

# Create a custom target that will build all examples
add_custom_target(examples #ALL
#    DEPENDS ${PROJECT_NAME}
    COMMENT "Building all examples"
)

# For each example directory
foreach(EXAMPLE ${EXAMPLE_DIRS})
    if(IS_DIRECTORY ${CMAKE_SOURCE_DIR}/examples/${EXAMPLE})
        # Create a custom target for this specific example
        add_custom_target(example_${EXAMPLE}
            COMMAND ${CMAKE_COMMAND} -E echo "Building example: ${EXAMPLE}"
            COMMAND make clean
            COMMAND make sim
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/examples/${EXAMPLE}
            DEPENDS ${PROJECT_NAME}
            COMMENT "Building example ${EXAMPLE}"
        )
        
        # Add this example target as a dependency of the main examples target
        add_dependencies(examples example_${EXAMPLE})
    endif()
endforeach()
