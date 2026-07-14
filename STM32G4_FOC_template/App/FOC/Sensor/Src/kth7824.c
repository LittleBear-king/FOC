/**
 * @file    kth7824.c
 * @brief   KTH7824 SPI absolute magnetic encoder driver.
 */
#include "kth7824.h"

#include <stddef.h>
#include <string.h>

#include "common_math.h"

#define KTH7824_READ_REGISTER_CMD   (0x4000U)
#define KTH7824_WRITE_REGISTER_CMD  (0x8000U)
#define KTH7824_ADDRESS_MASK        (0x3FU)
#define KTH7824_RESPONSE_DATA_SHIFT (8U)
#define KTH7824_CS_PAUSE_US         (1U)

static bool kth7824_config_valid(const kth7824_t *encoder)
{
    return (encoder != NULL) &&
           (encoder->config.transfer16 != NULL) &&
           (encoder->config.select != NULL);
}

static bool kth7824_transfer_frame(kth7824_t *encoder,
                                   uint16_t tx_word,
                                   uint16_t *rx_word)
{
    bool ok;
    uint16_t rx_dummy = 0U;

    if (!kth7824_config_valid(encoder))
    {
        return false;
    }

    if (rx_word == NULL)
    {
        rx_word = &rx_dummy;
    }

    encoder->config.select(encoder->config.user_data, true);
    ok = encoder->config.transfer16(encoder->config.user_data, tx_word, rx_word);
    encoder->config.select(encoder->config.user_data, false);

    if (encoder->config.delay_us != NULL)
    {
        encoder->config.delay_us(encoder->config.user_data, KTH7824_CS_PAUSE_US);
    }

    if (!ok)
    {
        encoder->error_count++;
        encoder->valid = false;
    }

    return ok;
}

static int32_t kth7824_raw_delta(uint16_t current, uint16_t previous)
{
    int32_t delta = (int32_t)current - (int32_t)previous;

    if (delta > 32768)
    {
        delta -= 65536;
    }
    else if (delta < -32768)
    {
        delta += 65536;
    }

    return delta;
}

static void kth7824_publish_angle(kth7824_t *encoder,
                                  uint16_t raw_angle,
                                  float elapsed_s)
{
    float mechanical_delta_rad = 0.0f;
    float mechanical_angle_rad =
        (float)raw_angle * COMMON_TWO_PI_F / KTH7824_RAW_COUNTS_PER_REV;

    if (encoder->config.invert_direction)
    {
        mechanical_angle_rad = common_math_wrap_0_2pi(
            COMMON_TWO_PI_F - mechanical_angle_rad);
    }

    encoder->raw_angle = raw_angle;
    encoder->mechanical_angle_rad = mechanical_angle_rad;

    if (!encoder->seeded)
    {
        encoder->seeded = true;
        encoder->last_raw_angle = raw_angle;
        encoder->mechanical_position_rad = mechanical_angle_rad;
        encoder->mechanical_speed_rad_s = 0.0f;
        encoder->electrical_speed_rad_s = 0.0f;
        encoder->raw_delta = 0;
    }
    else
    {
        int32_t delta = kth7824_raw_delta(raw_angle, encoder->last_raw_angle);

        if (encoder->config.invert_direction)
        {
            delta = -delta;
        }

        encoder->raw_delta = delta;
        encoder->last_raw_angle = raw_angle;
        mechanical_delta_rad =
            (float)delta * COMMON_TWO_PI_F / KTH7824_RAW_COUNTS_PER_REV;
        encoder->mechanical_position_rad += mechanical_delta_rad;

        while (encoder->mechanical_position_rad >=
               ((float)encoder->turn_count + 1.0f) * COMMON_TWO_PI_F)
        {
            encoder->turn_count++;
        }
        while (encoder->mechanical_position_rad <
               (float)encoder->turn_count * COMMON_TWO_PI_F)
        {
            encoder->turn_count--;
        }

        if (elapsed_s > 0.0f)
        {
            encoder->mechanical_speed_rad_s = mechanical_delta_rad / elapsed_s;
            encoder->electrical_speed_rad_s =
                encoder->mechanical_speed_rad_s * encoder->config.pole_pairs;
        }
    }

    encoder->electrical_angle_rad = common_math_wrap_0_2pi(
        encoder->mechanical_position_rad * encoder->config.pole_pairs +
        encoder->config.electrical_offset_rad);
    encoder->sample_count++;
    encoder->valid = true;
}

void kth7824_init(kth7824_t *encoder, const kth7824_config_t *config)
{
    if (encoder == NULL)
    {
        return;
    }

    (void)memset(encoder, 0, sizeof(*encoder));

    if (config != NULL)
    {
        encoder->config = *config;
    }
}

void kth7824_reset(kth7824_t *encoder)
{
    kth7824_config_t saved_config;

    if (encoder == NULL)
    {
        return;
    }

    saved_config = encoder->config;
    (void)memset(encoder, 0, sizeof(*encoder));
    encoder->config = saved_config;
}

bool kth7824_read_raw_angle(kth7824_t *encoder, uint16_t *raw_angle)
{
    uint16_t rx_word = 0U;

    if (raw_angle == NULL)
    {
        return false;
    }

    if (!kth7824_transfer_frame(encoder, KTH7824_SPI_DUMMY_FRAME, &rx_word))
    {
        return false;
    }

    *raw_angle = rx_word;
    return true;
}

bool kth7824_update_elapsed_s(kth7824_t *encoder, float elapsed_s)
{
    uint16_t raw_angle = 0U;

    if (!kth7824_read_raw_angle(encoder, &raw_angle))
    {
        return false;
    }

    kth7824_publish_angle(encoder, raw_angle, elapsed_s);
    return true;
}

bool kth7824_get_feedback_elapsed_s(kth7824_t *encoder,
                                    float elapsed_s,
                                    foc_electrical_angle_feedback_t *feedback)
{
    if (feedback == NULL)
    {
        return false;
    }

    (void)memset(feedback, 0, sizeof(*feedback));
    feedback->sensor_sector = -1;

    if (!kth7824_update_elapsed_s(encoder, elapsed_s))
    {
        return false;
    }

    feedback->valid = encoder->valid;
    feedback->electrical_angle_rad = encoder->electrical_angle_rad;
    feedback->electrical_speed_rad_s = encoder->electrical_speed_rad_s;
    feedback->sensor_state = (uint8_t)(encoder->raw_angle >> 8);
    feedback->valid_transition_count = encoder->sample_count;
    feedback->invalid_transition_count = encoder->error_count;
    feedback->transition_direction =
        (encoder->raw_delta > 0) ? 1 : ((encoder->raw_delta < 0) ? -1 : 0);
    feedback->transition_valid = encoder->valid;
    return encoder->valid;
}

bool kth7824_read_register(kth7824_t *encoder, uint8_t address, uint8_t *value)
{
    uint16_t command;
    uint16_t response = 0U;

    if (value == NULL)
    {
        return false;
    }

    command = (uint16_t)(KTH7824_READ_REGISTER_CMD |
                         (((uint16_t)address & KTH7824_ADDRESS_MASK) << 8));

    if (!kth7824_transfer_frame(encoder, command, &response))
    {
        return false;
    }

    if (!kth7824_transfer_frame(encoder, KTH7824_SPI_DUMMY_FRAME, &response))
    {
        return false;
    }

    *value = (uint8_t)(response >> KTH7824_RESPONSE_DATA_SHIFT);
    return true;
}

bool kth7824_write_register(kth7824_t *encoder, uint8_t address, uint8_t value)
{
    uint16_t command;
    uint16_t response = 0U;

    command = (uint16_t)(KTH7824_WRITE_REGISTER_CMD |
                         (((uint16_t)address & KTH7824_ADDRESS_MASK) << 8) |
                         (uint16_t)value);

    if (!kth7824_transfer_frame(encoder, command, &response))
    {
        return false;
    }

    if (encoder->config.delay_ms != NULL)
    {
        encoder->config.delay_ms(encoder->config.user_data,
                                 KTH7824_REGISTER_WRITE_DELAY_MS);
    }

    if (!kth7824_transfer_frame(encoder, KTH7824_SPI_DUMMY_FRAME, &response))
    {
        return false;
    }

    return ((uint8_t)(response >> KTH7824_RESPONSE_DATA_SHIFT)) == value;
}

bool kth7824_disable_register_writes(kth7824_t *encoder)
{
    return kth7824_transfer_frame(encoder, KTH7824_DISABLE_WRITE_FRAME, NULL);
}
