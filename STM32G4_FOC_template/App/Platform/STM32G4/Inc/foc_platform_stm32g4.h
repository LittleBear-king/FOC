#ifndef FOC_PLATFORM_STM32G4_H
#define FOC_PLATFORM_STM32G4_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_current_sense.h"
#include "foc_port.h"

/**
 * @brief 初始化 STM32G4 平台端口。
 *
 * @param port 输出的通用平台端口对象。
 */
void foc_platform_stm32g4_init_port(foc_port_t *port);

/**
 * @brief 启动当前板级 FOC 所需外设链路。
 *
 * 包括 OPAMP 自校准、ADC 校准和注入组、PWM 触发通道、比较器及霍尔捕获。
 */
void foc_platform_stm32g4_start(void);

/**
 * @brief 低频轮询规则 ADC 通道。
 *
 * 当前用于母线电压和外部速度命令采样，应在后台任务中调用，不放入电流快环。
 */
void foc_platform_stm32g4_poll_regular_channels(void);

/**
 * @brief 将 STM32G4 ADC 寄存器读数打包为平台无关的原始样本。
 */
void foc_platform_stm32g4_build_adc_sample(foc_adc_raw_sample_t *sample);

/**
 * @brief 获取最新归一化命令输入。
 */
float foc_platform_stm32g4_get_command_unit(void);

/**
 * @brief 霍尔捕获中断通知入口。
 */
void foc_platform_stm32g4_on_hall_capture(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_PLATFORM_STM32G4_H */
