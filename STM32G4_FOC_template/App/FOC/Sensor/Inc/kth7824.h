/**
 * @file    kth7824.h
 * @brief   KTH7824 SPI absolute magnetic encoder driver.
 */
#ifndef KTH7824_H
#define KTH7824_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

#define KTH7824_RAW_COUNTS_PER_REV      (65536.0f)
#define KTH7824_SPI_DUMMY_FRAME         (0x0000U)
#define KTH7824_DISABLE_WRITE_FRAME     (0xE802U)
#define KTH7824_REGISTER_WRITE_DELAY_MS (20U)

typedef struct kth7824 kth7824_t;

typedef bool (*kth7824_transfer16_fn)(void *user_data,
                                      uint16_t tx_word,
                                      uint16_t *rx_word);
typedef void (*kth7824_select_fn)(void *user_data, bool selected);
typedef void (*kth7824_delay_us_fn)(void *user_data, uint32_t delay_us);
typedef void (*kth7824_delay_ms_fn)(void *user_data, uint32_t delay_ms);

typedef struct
{
    void *user_data;
    kth7824_transfer16_fn transfer16;
    kth7824_select_fn select;
    kth7824_delay_us_fn delay_us;
    kth7824_delay_ms_fn delay_ms;
    float pole_pairs;
    float electrical_offset_rad;
    bool invert_direction;
} kth7824_config_t;

struct kth7824
{
    kth7824_config_t config;

    uint16_t raw_angle;
    uint32_t sample_count;
    uint32_t error_count;
    bool valid;

    float mechanical_angle_rad;
    float mechanical_position_rad;
    float mechanical_speed_rad_s;
    float electrical_angle_rad;
    float electrical_speed_rad_s;

    int32_t turn_count;
    int32_t raw_delta;
    uint16_t last_raw_angle;
    bool seeded;
};

void kth7824_init(kth7824_t *encoder, const kth7824_config_t *config);
void kth7824_reset(kth7824_t *encoder);

bool kth7824_read_raw_angle(kth7824_t *encoder, uint16_t *raw_angle);
bool kth7824_update_elapsed_s(kth7824_t *encoder, float elapsed_s);
bool kth7824_get_feedback_elapsed_s(kth7824_t *encoder,
                                    float elapsed_s,
                                    foc_electrical_angle_feedback_t *feedback);

bool kth7824_read_register(kth7824_t *encoder, uint8_t address, uint8_t *value);
bool kth7824_write_register(kth7824_t *encoder, uint8_t address, uint8_t value);
bool kth7824_disable_register_writes(kth7824_t *encoder);

#ifdef __cplusplus
}
#endif

#endif /* KTH7824_H */
