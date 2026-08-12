cmake_minimum_required(VERSION 3.22)

# ============================================================================
# AT32M412 平台构建
# 由顶层 CMakeLists.txt 在 ODRIVE_PLATFORM=AT32 时通过 add_subdirectory 引入。
# 顶层已创建 ${CMAKE_PROJECT_NAME} 可执行目标并启用 C/CXX/ASM。
# ============================================================================

# ----------------------------------------------------------------------------
# AT32 固件库驱动（vendor 的第三方代码，用 glob 收集全部驱动源）
# ----------------------------------------------------------------------------
file(GLOB AT32_Firmware_Src
    "${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/drivers/src/*.c")

# ----------------------------------------------------------------------------
# AT32 启动/系统/BSP 源
# ----------------------------------------------------------------------------
set(AT32_Platform_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/cmsis/cm4/device_support/system_at32m412_416.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/cmsis/cm4/device_support/startup/gcc/startup_at32m412_416.s
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/BSP/at32m412_416_clock.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform/at32m412.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform/at32_main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform/at32/syscalls.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform/at32/sysmem.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Drivers/KTH7824/kth7824.c
)

# ----------------------------------------------------------------------------
# 平台无关算法（与 STM32 构建共享，不修改）
# ----------------------------------------------------------------------------
set(AT32_MotorControl_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/axis.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/encoder.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/endstop.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/foc.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/mechanical_brake.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/motor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/open_loop_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/sensorless_estimator.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/thermistor.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/trapTraj.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl/utils.cpp
)

# ----------------------------------------------------------------------------
# FreeRTOS（复用项目内 Middlewares，Cortex-M4F 移植可直接运行于 AT32M412）
# ----------------------------------------------------------------------------
set(AT32_FreeRTOS_Src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/list.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/queue.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/timers.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

# ----------------------------------------------------------------------------
# 源文件加入可执行目标
# ----------------------------------------------------------------------------
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${AT32_Firmware_Src}
    ${AT32_Platform_Src}
    ${AT32_MotorControl_Src}
    ${AT32_FreeRTOS_Src}
)

# ----------------------------------------------------------------------------
# 包含路径
# ----------------------------------------------------------------------------
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/drivers/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/cmsis/cm4/core_support
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/FirmwareLibrary/cmsis/cm4/device_support
    ${CMAKE_CURRENT_SOURCE_DIR}/../../ThirdParty/AT32/BSP
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform/at32
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Platform
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/MotorControl
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Odriver/Drivers/KTH7824
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/ST/ARM/DSP/Inc
)

# ----------------------------------------------------------------------------
# 编译宏
# ----------------------------------------------------------------------------
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    AT32M412CBT7
    USE_STDPERIPH_DRIVER
    ODRIVE_PLATFORM_AT32
    ARM_MATH_CM4
    __TARGET_FPU_VFP
)

# ----------------------------------------------------------------------------
# 链接：ARM DSP 数学库（Cortex-M4F 通用，与 STM32 构建共用）
# ----------------------------------------------------------------------------
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../Middlewares/ST/ARM/DSP/Lib
)
target_link_libraries(${CMAKE_PROJECT_NAME}
    :libarm_cortexM4lf_math.a
    ${TOOLCHAIN_LINK_LIBRARIES}
)

# newlib-nano 默认不包含浮点格式化；强制链接 %f/%g 支持（串口调试打印需要）
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "-u" "_printf_float")

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
