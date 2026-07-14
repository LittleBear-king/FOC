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

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Odriver/Drivers/STM32/stm32_gpio.cpp
    Odriver/Drivers/STM32/stm32_spi_arbiter.cpp
    Odriver/Drivers/STM32/stm32_system.cpp
    App/FOC/Sensor/Src/kth7824.c
    Odriver/Port/nvm_g4_flash.c
    Odriver/Port/canopen_node_g4.cpp
    Odriver/Port/canopen_node_g4_driver.c
    Middlewares/Third_Party/CANopenNode/CANopen.c
    Middlewares/Third_Party/CANopenNode/301/CO_NMT_Heartbeat.c
    Middlewares/Third_Party/CANopenNode/301/CO_Emergency.c
    Middlewares/Third_Party/CANopenNode/301/CO_SDOserver.c
    Middlewares/Third_Party/CANopenNode/301/CO_PDO.c
    Middlewares/Third_Party/CANopenNode/301/CO_ODinterface.c
    Middlewares/Third_Party/CANopenNode/301/CO_fifo.c
    Tools/CANopenOD/generated/OD.c
    Odriver/communication/communication.cpp
    Odriver/Port/i2c_stub.cpp
    Odriver/communication/interface_uart.cpp
    Odriver/communication/interface_usb.cpp
    Odriver/Port/can_stub.cpp
    Odriver/autogen/version.c
    Odriver/MotorControl/acim_estimator.cpp
    Odriver/MotorControl/axis.cpp
    Odriver/MotorControl/controller.cpp
    Odriver/MotorControl/encoder.cpp
    Odriver/MotorControl/endstop.cpp
    Odriver/MotorControl/foc.cpp
    Odriver/MotorControl/low_level.cpp
    Odriver/MotorControl/mechanical_brake.cpp
    Odriver/MotorControl/motor.cpp
    Odriver/MotorControl/open_loop_controller.cpp
    Odriver/MotorControl/oscilloscope.cpp
    Odriver/MotorControl/pwm_input.cpp
    Odriver/MotorControl/sensorless_estimator.cpp
    Odriver/MotorControl/thermistor.cpp
    Odriver/MotorControl/trapTraj.cpp
    Odriver/MotorControl/utils.cpp
    Odriver/MotorControl/main.cpp
    Odriver/Port/board.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Tools/CANopenOD/generated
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
    Odriver
    Odriver/Port
    Odriver/MotorControl
    Odriver/communication
    Odriver/fibre-cpp/include
    Middlewares/Third_Party/CANopenNode
    Middlewares/Third_Party/CANopenNode/example
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM4
    __FPU_PRESENT=1
    __TARGET_FPU_VFP
)

target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-frtti>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
