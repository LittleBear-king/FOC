cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME STM32G4_GPIO)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C and C++ languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

set(ODRIVE_FIRMWARE_DIR ${CMAKE_SOURCE_DIR}/../ODrive-master/Firmware)

add_library(odrive_motorcontrol OBJECT
    Odriver/MotorControl/arm_sin_f32.c
    Odriver/MotorControl/arm_cos_f32.c
    Odriver/MotorControl/utils.cpp
    Odriver/MotorControl/trapTraj.cpp
    Odriver/MotorControl/acim_estimator.cpp
    Odriver/MotorControl/open_loop_controller.cpp
    Odriver/MotorControl/foc.cpp
)

target_include_directories(odrive_motorcontrol PRIVATE
    Odriver/Port
    Odriver/MotorControl
    Drivers/CMSIS/DSP/Include
    ${ODRIVE_FIRMWARE_DIR}
    ${ODRIVE_FIRMWARE_DIR}/fibre-cpp/include
)

target_compile_definitions(odrive_motorcontrol PRIVATE
    ARM_MATH_CM4
    __FPU_PRESENT=1
    __TARGET_FPU_VFP
)

target_link_libraries(odrive_motorcontrol PRIVATE
    stm32cubemx
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    App/Common/Src/common_math.c
    App/Common/Src/common_pi.c
    App/Common/Src/common_filter.c
    App/Common/Src/common_ramp.c
    App/Common/Src/common_crc.c
    App/Common/Src/common_perf.c
    App/FOC/Runtime/Src/foc_motor.c
    App/FOC/Angle/Src/foc_angle.c
    App/FOC/Math/Src/foc_math.c
    App/FOC/Config/Src/foc_parameters.c
    App/FOC/Control/Src/foc_control.c
    App/FOC/Control/Src/foc_modulation.c
    App/FOC/Control/Src/foc_deadtime.c
    App/FOC/Control/Src/foc_torque.c
    App/FOC/Control/Src/foc_position.c
    App/FOC/Control/Src/foc_trajectory.c
    App/FOC/Observer/Src/foc_observer.c
    App/FOC/Observer/Src/foc_observer_flux_pll.c
    App/FOC/Observer/Src/foc_observer_smo.c
    App/FOC/Observer/Src/foc_observer_hfi.c
    App/FOC/Startup/Src/foc_startup.c
    App/FOC/CurrentSense/Src/foc_current_sense.c
    App/FOC/Sensor/Src/foc_hall.c
    App/FOC/Sensor/Src/foc_encoder.c
    App/FOC/Safety/Src/foc_safety.c
    App/FOC/Calibration/Src/foc_identification.c
    App/FOC/Calibration/Src/foc_pid_autotune.c
    App/FOC/MultiAxis/Src/foc_sync.c
    App/FOC/NVM/Src/foc_nvm.c
    App/Protocol/CANopen/Src/co_core.c
    App/Platform/STM32G4/Src/foc_platform_stm32g4.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App/Common/Inc
    App/FOC/Inc
    App/FOC/Config/Inc
    App/FOC/Angle/Inc
    App/FOC/Math/Inc
    App/FOC/Control/Inc
    App/FOC/Observer/Inc
    App/FOC/Startup/Inc
    App/FOC/CurrentSense/Inc
    App/FOC/Sensor/Inc
    App/FOC/Safety/Inc
    App/FOC/Calibration/Inc
    App/FOC/MultiAxis/Inc
    App/FOC/NVM/Inc
    App/Platform/STM32G4/Inc
    App/Protocol/CANopen/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM4
    __FPU_PRESENT=1
    __TARGET_FPU_VFP
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
