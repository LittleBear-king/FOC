/**
 * @file    foc.h
 * @brief   FOC 应用层总入口头文件，汇总电机运行时 API。
 *
 * 关键内容:
 * - 包含 foc_motor.h，供上层应用只引入一个 FOC 主头文件。
 */
#ifndef FOC_H
#define FOC_H

/**
 * @file foc.h
 * @brief FOC 固件对应用层的统一公开入口。
 *
 * 普通应用只需要包含本文件即可创建和驱动 foc_motor_t。需要单独测试控制器、
 * 观测器或采样算法时，再直接包含对应功能模块的头文件。
 */

#include "foc_motor.h"

#endif /* FOC_H */
