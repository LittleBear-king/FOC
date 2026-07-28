#ifndef __USERDATA_FUNCTION_H
#define __USERDATA_FUNCTION_H

#include <stdint.h>

#include "board_foc_port.h"

/**
 * @file UserData_Function.h
 * @brief SguanFOC 用户硬件接口适配层。
 *
 * 本文件保持 SguanFOC 原有 hook 函数名不变，只负责把算法库请求转发到
 * 当前 STM32G4 开发板的 board_foc_port 实现。
 *
 * 这样做的好处是：
 * 1. SguanFOC 算法文件尽量不改，后续升级库更容易。
 * 2. ADC、PWM、OPAMP、DMA、定时器等硬件细节集中在 board_foc_port.c。
 * 3. CubeMX 重新生成代码时，不会把算法接口和外设初始化逻辑混在一起。
 */

/**
 * @brief 上电后只需要执行一次的板级初始化。
 *
 * 当前用于启动与采样链路相关的基础外设，例如 OPAMP、ADC 校准、VBUS DMA、
 * TIM6 触发源、TIM1 CH4 电流采样触发源等。
 *
 * 注意：这里不直接开启三相功率 PWM 输出，避免系统刚上电就驱动电机。
 */
static inline void User_Initial_Init(void)
{
    BoardFoc_InitialInit();
}

/**
 * @brief 收到电机启动命令后执行的硬件启动动作。
 *
 * 当前用于开启 TIM1 CH1/CH2/CH3 及互补输出 CH1N/CH2N/CH3N。
 * 在真正启动 PWM 前，底层会先写入三相 50% 占空比，尽量保持零矢量输出。
 */
static inline void User_StartMotor_Init(void)
{
    BoardFoc_StartMotorInit();
}

/**
 * @brief SguanFOC 使用的毫秒级阻塞延时。
 * @param ms 延时时间，单位 ms。
 */
static inline void User_Delay(uint32_t ms)
{
    BoardFoc_DelayMs(ms);
}

/**
 * @brief 读取相电流 ADC 原始值。
 * @param Current_CH SguanFOC 电流通道编号。
 *                   0 表示 U/A 相电流，1 表示 V/B 相电流。
 * @return 12 bit ADC 原始值，理论范围 0~4095。
 *
 * 当前项目按两电阻采样接入 SguanFOC：
 * - Current_CH 0 -> ADC1 injected rank 1，PA2 / ADC1_IN3 / OPAMP1_OUT
 * - Current_CH 1 -> ADC2 injected rank 1，PA6 / ADC2_IN3 / OPAMP2_OUT
 *
 * W/C 相 PA1/PB1 对应的第三路采样暂时不参与 SguanFOC 两电阻算法输入，
 * 后续如果切换到三采样或诊断模式，再在 board_foc_port 中扩展读取接口。
 */
static inline int32_t User_ReadADC_Raw(int32_t Current_CH)
{
    return BoardFoc_ReadPhaseCurrentRaw(Current_CH);
}

/**
 * @brief 读取绝对编码器机械角度。
 * @return 机械角度，单位 rad，范围 0~2π。
 *
 * 当前阶段未接入绝对编码器，返回 0。使用有感闭环前需要在这里接入真实传感器。
 */
static inline float User_Encoder_ReadRad(void)
{
    return BoardFoc_ReadEncoderMechanicalRad();
}

/**
 * @brief 读取霍尔传感器单路电平。
 * @param CH 霍尔通道编号：0、1、2。
 * @return 0 表示低电平，1 表示高电平。
 *
 * 当前阶段未接入霍尔输入，返回 0。使用霍尔模式前需要补齐 GPIO 映射。
 */
static inline uint8_t User_Encoder_ReadHall(uint8_t CH)
{
    (void)CH;
    return 0U;
}

/**
 * @brief 设置三相 PWM 占空比计数值。
 * @param Duty_u U/A 相 TIM1 CH1 比较值。
 * @param Duty_v V/B 相 TIM1 CH2 比较值。
 * @param Duty_w W/C 相 TIM1 CH3 比较值。
 *
 * 输入单位不是百分比，而是 TIM1 CCR 计数值。当前 TIM1 ARR 为 4249，
 * 所以有效范围约为 0~4249。底层会做上限钳位，避免写入超过 ARR 的值。
 */
static inline void User_PwmDuty_Set(uint32_t Duty_u,
                                    uint32_t Duty_v,
                                    uint32_t Duty_w)
{
    BoardFoc_SetPwmDuty(Duty_u, Duty_v, Duty_w);
}

/**
 * @brief 读取母线电压。
 * @return 母线电压，单位 V。
 *
 * 当前由 ADC2 regular + DMA 采集 PA0 / ADC2_IN1，并按硬件分压比换算。
 * 分压比和 VDDA 默认值在 board_foc_port.c 中定义，上板后需要用万用表校准。
 */
static inline float User_VBUS_DataGet(void)
{
    return BoardFoc_GetVbusVoltage();
}

/**
 * @brief 读取驱动器温度。
 * @return 温度，单位 ℃；返回 0xFF800000 表示当前未启用温度检测。
 */
static inline float User_Temperature_DataGet(void)
{
    return 0xFF800000;
}

/**
 * @brief SguanFOC 调试通信发送接口。
 * @param ch 待发送数据指针。
 * @param size 待发送字节数。
 *
 * 当前项目尚未接入 UART/CAN 调试通道，因此这里暂时为空实现。
 */
static inline void User_CorrespondSet(uint8_t *ch, uint16_t size)
{
    (void)ch;
    (void)size;
}

#endif /* __USERDATA_FUNCTION_H */
