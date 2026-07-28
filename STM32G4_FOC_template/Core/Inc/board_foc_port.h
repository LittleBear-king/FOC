/**
 * @file board_foc_port.h
 * @brief 当前 STM32G4 开发板的 SguanFOC 板级移植接口。
 *
 * 本接口是 SguanFOC 算法库与具体硬件之间的边界。
 * SguanFOC 只需要调用 UserData_Function.h 中的 hook，
 * hook 再转发到这里声明的板级函数。
 */

#ifndef BOARD_FOC_PORT_H
#define BOARD_FOC_PORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 上电后执行一次的采样与触发链路初始化。
 */
void BoardFoc_InitialInit(void);

/**
 * @brief 收到启动命令后开启三相互补 PWM 输出。
 */
void BoardFoc_StartMotorInit(void);

/* FOC_BRINGUP_TEST BEGIN: dry-run gates, remove after high-loop bring-up passes. */
/**
 * @brief Set whether BoardFoc_StartMotorInit() is allowed to enable TIM1 power PWM outputs.
 * @param allowed 0 keeps power PWM outputs blocked; non-zero allows them on a later start request.
 */
void BoardFoc_SetMotorPwmOutputAllowed(uint8_t allowed);

/**
 * @brief Set whether the ADC injected callback is allowed to run SguanFOC_High_Loop().
 * @param allowed 0 keeps the high loop blocked; non-zero runs it after each ADC1 injected sample.
 */
void BoardFoc_SetHighLoopAllowed(uint8_t allowed);
/* FOC_BRINGUP_TEST END */

/**
 * @brief 毫秒级阻塞延时。
 * @param ms 延时时间，单位 ms。
 */
void BoardFoc_DelayMs(uint32_t ms);

/**
 * @brief 读取相电流 ADC 原始值。
 * @param current_ch 电流通道编号：0 为 U/A 相，1 为 V/B 相。
 * @return ADC 原始采样值。
 */
int32_t BoardFoc_ReadPhaseCurrentRaw(int32_t current_ch);

/**
 * @brief 设置三相 PWM 比较值。
 * @param duty_u U/A 相 TIM1 CH1 比较值。
 * @param duty_v V/B 相 TIM1 CH2 比较值。
 * @param duty_w W/C 相 TIM1 CH3 比较值。
 */
void BoardFoc_SetPwmDuty(uint32_t duty_u, uint32_t duty_v, uint32_t duty_w);

/**
 * @brief 获取母线电压。
 * @return 母线电压，单位 V。
 */
float BoardFoc_GetVbusVoltage(void);

/**
 * @brief Read the KTH7824 absolute encoder mechanical angle.
 * @return Mechanical angle in rad, wrapped to 0~2*pi when the encoder is valid.
 */
float BoardFoc_ReadEncoderMechanicalRad(void);

/* FOC_BRINGUP_TEST BEGIN: KTH7824 encoder debug observation, remove after encoder bring-up passes. */
void BoardFoc_UpdateEncoderDebug(void);
extern volatile uint16_t BoardFoc_DebugEncoderRawAngle;
extern volatile float BoardFoc_DebugEncoderMechanicalRad;
extern volatile float BoardFoc_DebugEncoderMechanicalSpeedRadS;
extern volatile uint32_t BoardFoc_DebugEncoderSampleCount;
extern volatile uint32_t BoardFoc_DebugEncoderErrorCount;
extern volatile uint8_t BoardFoc_DebugEncoderValid;
/* FOC_BRINGUP_TEST END */

/**
 * @brief ADC 调试观察变量：U/A 相电流原始值，来自 ADC1 JDR1。
 */
extern volatile uint16_t BoardFoc_DebugCurrentU_Raw;

/**
 * @brief ADC 调试观察变量：V/B 相电流原始值，来自 ADC2 JDR1。
 */
extern volatile uint16_t BoardFoc_DebugCurrentV_Raw;

/**
 * @brief ADC 调试观察变量：W/C 相电流原始值，来自 ADC1 JDR2。
 */
extern volatile uint16_t BoardFoc_DebugCurrentW_Raw;

/**
 * @brief ADC 调试观察变量：母线电压原始值，来自 ADC2 regular DMA。
 */
extern volatile uint16_t BoardFoc_DebugVbus_Raw;

/**
 * @brief ADC 调试观察变量：母线电压换算值，单位 V。
 */
extern volatile float BoardFoc_DebugVbus_Voltage;

/**
 * @brief ADC 调试观察变量：注入组采样完成计数，用于确认 PWM 触发采样正在运行。
 */
extern volatile uint32_t BoardFoc_DebugUpdateCount;

#ifdef __cplusplus
}
#endif

#endif /* BOARD_FOC_PORT_H */
