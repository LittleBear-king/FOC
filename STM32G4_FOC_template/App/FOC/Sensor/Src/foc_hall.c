/**
 * @file    foc_hall.c
 * @brief   霍尔传感器扇区解码、方向判断和速度估算实现。
 *
 * 关键函数:
 * - foc_hall_on_edge(): 根据扇区跳变更新方向、速度和有效性。
 * - foc_hall_get_feedback(): 把霍尔扇区中心角和速度转换为统一反馈输出。
 */
#include "foc_hall.h"

#include <string.h>

#include "common_math.h"

static int8_t foc_hall_sector(const foc_hall_t *hall, uint8_t state)
{
    if (state > 0x07U)
    {
        return -1;
    }

    return hall->config.sector_by_state[state];
}

static float foc_hall_sector_angle(const foc_hall_t *hall, int8_t sector)
{
    float angle = ((float)sector * COMMON_PI_F / 3.0f) +
                  hall->config.electrical_offset_rad;
    return common_math_wrap_0_2pi(angle);
}

static int8_t foc_hall_direction(int8_t previous_sector, int8_t current_sector)
{
    /*
     * 用扇区编号而不是写死 101/100/... 状态序列判断方向。更换霍尔线序时只需修改
     * sector_by_state 映射，速度和方向算法本身保持不变。
     */
    if ((previous_sector < 0) || (current_sector < 0))
    {
        return 0;
    }

    if (current_sector == ((previous_sector + 1) % 6))
    {
        return 1;
    }

    if (current_sector == ((previous_sector + 5) % 6))
    {
        return -1;
    }

    return 0;
}

void foc_hall_init(foc_hall_t *hall, const foc_hall_config_t *config)
{
    (void)memset(hall, 0, sizeof(*hall));
    hall->config = *config;
    hall->sector = -1;
}

void foc_hall_set_initial_state(foc_hall_t *hall,
                                uint8_t hall_state,
                                uint32_t now_ms)
{
    int8_t sector = foc_hall_sector(hall, hall_state);

    hall->state = hall_state;
    hall->sector = sector;
    hall->speed_rad_s = 0.0f;
    hall->valid = sector >= 0;
    hall->last_edge_ms = now_ms;

    if (hall->valid)
    {
        hall->angle_rad = foc_hall_sector_angle(hall, sector);
    }
}

bool foc_hall_on_edge(foc_hall_t *hall,
                      uint8_t hall_state,
                      float edge_period_s,
                      uint32_t now_ms)
{
    int8_t previous_sector = hall->sector;
    int8_t current_sector = foc_hall_sector(hall, hall_state);
    int8_t direction = foc_hall_direction(previous_sector, current_sector);

    hall->state = hall_state;
    hall->sector = current_sector;
    hall->valid = current_sector >= 0;

    if (!hall->valid)
    {
        hall->speed_rad_s = 0.0f;
        return false;
    }

    hall->angle_rad = foc_hall_sector_angle(hall, current_sector);
    hall->last_edge_ms = now_ms;

    if ((direction == 0) || (edge_period_s <= 0.0f))
    {
        /*
         * 非相邻跳变可能来自毛刺、丢边沿或线束异常。保留当前合法扇区角度，但不使用
         * 该周期更新速度，防止错误方向或极大速度进入速度环。
         */
        return false;
    }

    hall->speed_rad_s = ((float)direction * (COMMON_PI_F / 3.0f)) / edge_period_s;
    return true;
}

bool foc_hall_get_feedback(foc_hall_t *hall,
                           uint32_t now_ms,
                           foc_sensor_feedback_t *feedback)
{
    (void)memset(feedback, 0, sizeof(*feedback));

    if (hall->valid &&
        ((now_ms - hall->last_edge_ms) > hall->config.edge_timeout_ms))
    {
        hall->speed_rad_s = 0.0f;
    }

    feedback->valid = hall->valid;
    feedback->electrical_angle_rad = hall->angle_rad;
    feedback->electrical_speed_rad_s = hall->speed_rad_s;
    return feedback->valid;
}
