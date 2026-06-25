/**
 * @file    foc_platform_stm32g4.h
 * @brief   STM32G4 平台适配接口，把 HAL 外设连接到通用 FOC port。
 *
 * 关键函数:
 * - foc_platform_stm32g4_init_port(): 填充 FOC Runtime 所需的平台回调。
 * - foc_platform_stm32g4_start(): 启动 ADC、PWM、比较器和霍尔捕获等外设。
 * - foc_platform_stm32g4_build_adc_sample(): 组装快环使用的原始 ADC 采样。
 */
#ifndef FOC_PLATFORM_STM32G4_H
#define FOC_PLATFORM_STM32G4_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_current_sense.h"
#include "foc_port.h"

typedef struct
{
    uint32_t last_execution_cycles;     /**< 最近一拍快环执行周期数。 */
    uint32_t max_execution_cycles;      /**< 上电以来最大快环执行周期数。 */
    uint32_t last_period_cycles;        /**< 最近两次快环入口间隔周期数。 */
    uint32_t max_period_cycles;         /**< 上电以来最大快环入口间隔周期数。 */
    uint32_t execution_budget_cycles;   /**< 快环执行时间预算。 */
    uint32_t period_limit_cycles;       /**< 相邻快环入口最大允许间隔。 */
    float last_execution_us;            /**< Last fast-loop execution time [us]. */
    float max_execution_us;             /**< Maximum fast-loop execution time [us]. */
    float last_period_us;               /**< Last fast-loop entry period [us]. */
    float max_period_us;                /**< Maximum fast-loop entry period [us]. */
    float execution_budget_us;          /**< Fast-loop execution budget [us]. */
    float period_limit_us;              /**< Fast-loop period limit [us]. */
} foc_platform_control_timing_t;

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
 *
 * @return true 表示全部外设已按安全顺序启动；false 表示启动失败且输出保持关闭。
 */
bool foc_platform_stm32g4_start(void);

/**
 * @brief 标记一次电流快环开始。
 */
void foc_platform_stm32g4_control_timing_begin(void);

/**
 * @brief 标记一次电流快环结束并检查执行时间和入口周期。
 *
 * @return true 表示当前执行时间和相邻入口周期均未超限。
 */
bool foc_platform_stm32g4_control_timing_end(void);

/**
 * @brief 获取快环执行时间和周期抖动统计。
 */
void foc_platform_stm32g4_get_control_timing(foc_platform_control_timing_t *timing);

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
