#pragma once

/*
 * 板级配置选择器。
 *
 * 按编译平台宏选择具体板卡头文件（stm32g431.hpp 或 at32m412.hpp）。
 * 两个头文件均定义 GPIO_COUNT、HW_VERSION_*、DEFAULT_GPIO_MODES、
 * DEFAULT_BRAKE_RESISTANCE 等板级常量，供应用装配层使用。
 */

#ifdef ODRIVE_PLATFORM_AT32
#include <Platform/at32m412.hpp>
#else
#include <Platform/stm32g431.hpp>
#endif
