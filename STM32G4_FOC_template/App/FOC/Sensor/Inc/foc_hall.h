/**
 * @file    foc_hall.h
 * @brief   六步霍尔传感器角度/速度估算接口。
 *
 * 关键函数:
 * - foc_hall_set_initial_state(): 上电时用当前霍尔码建立初始扇区。
 * - foc_hall_on_edge(): 霍尔边沿事件入口，更新方向和速度估算。
 * - foc_hall_get_feedback(): 输出统一的角度/速度反馈结构。
 */
#ifndef FOC_HALL_H
#define FOC_HALL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/**
 * @brief 六步霍尔传感器配置。
 */
typedef struct
{
    int8_t sector_by_state[8];     /**< 三位霍尔码到 0..5 扇区的映射，非法状态填 -1。 */
    float electrical_offset_rad;   /**< 安装角、相序及 Park 坐标约定的总补偿 [rad]。 */
    uint32_t edge_timeout_ms;      /**< 无新边沿超过该时间后把速度估计归零。 */
} foc_hall_config_t;

/**
 * @brief 与 MCU 无关的霍尔角度/速度估算对象。
 */
typedef struct
{
    foc_hall_config_t config;      /**< 静态映射和超时配置。 */
    uint8_t state;                 /**< 当前三位霍尔状态码。 */
    int8_t sector;                 /**< 当前电角扇区 0..5，非法时为 -1。 */
    float angle_rad;               /**< 当前离散电角度 [rad]。 */
    float speed_rad_s;             /**< 相邻边沿周期计算的电角速度 [rad/s]。 */
    uint32_t last_edge_ms;         /**< 最近一次合法状态更新时间 [ms]。 */
    bool valid;                    /**< 当前状态码是否属于已配置的六个合法扇区。 */
} foc_hall_t;

/**
 * @brief 初始化霍尔估算器。
 */
void foc_hall_init(foc_hall_t *hall, const foc_hall_config_t *config);

/**
 * @brief 设置上电时读取到的静态霍尔状态。
 *
 * 静态状态可以提供扇区角度，但在收到相邻边沿前速度保持为零。
 */
void foc_hall_set_initial_state(foc_hall_t *hall,
                                uint8_t hall_state,
                                uint32_t now_ms);

/**
 * @brief 处理一次霍尔边沿。
 *
 * @param edge_period_s 定时器测得的相邻边沿周期 [s]。
 * @return true 表示本次是合法相邻扇区跳变，速度估计已经更新。
 */
bool foc_hall_on_edge(foc_hall_t *hall,
                      uint8_t hall_state,
                      float edge_period_s,
                      uint32_t now_ms);

/**
 * @brief 获取统一传感器反馈，并执行陈旧速度超时处理。
 */
bool foc_hall_get_feedback(foc_hall_t *hall,
                           uint32_t now_ms,
                           foc_sensor_feedback_t *feedback);

#ifdef __cplusplus
}
#endif

#endif /* FOC_HALL_H */
