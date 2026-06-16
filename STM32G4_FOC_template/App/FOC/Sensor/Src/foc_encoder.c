/**
 * @file    foc_encoder.c
 * @brief   Encoder implementation — ABZ incremental + SPI absolute.
 *
 * 关键函数:
 * - foc_encoder_abz_update(): 从硬件计数计算机械角、电角和 M/T 混合速度。
 * - foc_encoder_spi_update(): 从绝对值编码器帧提取位置并基于上一帧估算速度。
 * - foc_encoder_check_consistency(): 与独立角度参考做 plausibility 检查。
 */
#include "foc_encoder.h"
#include "common_math.h"
#include <math.h>
#include <string.h>

static int32_t wrap_count_to_cpr(int32_t count, uint32_t counts_per_rev)
{
    int32_t cpr = (int32_t)counts_per_rev;
    int32_t wrapped;

    if (cpr <= 0)
        return 0;

    wrapped = count % cpr;
    if (wrapped < 0)
        wrapped += cpr;

    return wrapped;
}

/* ── init / reset ───────────────────────────────────────────────── */

void foc_encoder_init(foc_encoder_t *encoder, const foc_encoder_config_t *config)
{
    if (encoder == NULL)
        return;

    (void)memset(encoder, 0, sizeof(*encoder));
    if (config != NULL)
    {
        encoder->config = *config;
    }
}

void foc_encoder_reset(foc_encoder_t *encoder)
{
    foc_encoder_config_t saved;

    if (encoder == NULL)
        return;

    saved = encoder->config;
    (void)memset(encoder, 0, sizeof(*encoder));
    encoder->config = saved;
}

/* ── ABZ update ─────────────────────────────────────────────────── */

void foc_encoder_abz_update(foc_encoder_t *encoder,
                            int32_t count,
                            uint32_t timestamp_us,
                            uint32_t delta_us,
                            bool z_active)
{
    int32_t delta;
    float speed_m = 0.0f, speed_t = 0.0f;
    uint32_t counts_per_rev;
    int32_t angle_count;
    bool valid = true;

    if (encoder == NULL || encoder->config.type != FOC_ENCODER_TYPE_ABZ)
        return;

    counts_per_rev = encoder->config.abz.counts_per_rev;
    if (counts_per_rev == 0U)
        return;

    /* ── counter delta with overflow handling ── */
    if (!encoder->abz_seeded)
    {
        /* first sample — seed the counter, no delta yet */
        encoder->abz_seeded = true;
        encoder->abz_last_count = count;
        encoder->abz_last_edge_us = timestamp_us;
        encoder->output.raw_counts = count;
        angle_count = wrap_count_to_cpr(count, counts_per_rev);
        encoder->output.mechanical_angle_rad =
            (float)angle_count * COMMON_TWO_PI_F / (float)counts_per_rev;
        encoder->output.electrical_angle_rad = common_math_wrap_0_2pi(
            encoder->output.mechanical_angle_rad * encoder->config.pole_pairs
            + encoder->config.abz.electrical_offset_rad);
        return;
    }

    delta = count - encoder->abz_last_count;

    /* handle 32-bit overflow/underflow for a realistic counter range
     * (TIM counters are typically 16-bit, but treat generically) */
    if (delta > (int32_t)(counts_per_rev / 2U))
        delta -= (int32_t)counts_per_rev;
    else if (delta < -(int32_t)(counts_per_rev / 2U))
        delta += (int32_t)counts_per_rev;

    encoder->abz_count_delta = delta;
    encoder->abz_last_count = count;
    encoder->output.raw_counts = count;

    /* ── Z-pulse calibration ── */
    if (z_active && !encoder->abz_index_calibrated)
    {
        encoder->abz_index_count = count;
        encoder->abz_index_calibrated = true;
        encoder->output.index_detected = true;
    }

    /* ── mechanical angle ── */
    if (encoder->abz_index_calibrated)
        angle_count = wrap_count_to_cpr(count - (int32_t)encoder->abz_index_count, counts_per_rev);
    else
        angle_count = wrap_count_to_cpr(count, counts_per_rev);

    encoder->output.mechanical_angle_rad =
        (float)angle_count * COMMON_TWO_PI_F / (float)counts_per_rev;

    /* ── M-method speed (counts / time) ── */
    if (delta_us > 0U)
    {
        float delta_s = (float)delta_us * 1.0e-6f;
        speed_m = ((float)delta * COMMON_TWO_PI_F / (float)counts_per_rev) / delta_s;
    }

    /* ── T-method speed (time between edges, for low speed) ── */
    if (delta != 0 && encoder->config.abz.T_method_clocks_hz > 0U)
    {
        uint32_t edge_delta_us = timestamp_us - encoder->abz_last_edge_us;
        if (edge_delta_us > 0U)
        {
            speed_t = COMMON_TWO_PI_F / ((float)counts_per_rev)
                      / ((float)edge_delta_us * 1.0e-6f);
            if (delta < 0)
                speed_t = -speed_t;
        }
        encoder->abz_last_edge_us = timestamp_us;
    }

    /* ── M/T blend ── */
    {
        float speed_mech_rpm = fabsf(speed_m) * 9.5493f; /* rad/s → rpm */
        if (speed_mech_rpm > (float)encoder->config.abz.speed_mt_threshold_rpm)
            encoder->output.electrical_speed_rad_s =
                speed_m * encoder->config.pole_pairs;
        else
            encoder->output.electrical_speed_rad_s =
                speed_t * encoder->config.pole_pairs;
    }

    /* ── timeout detection ── */
    if (delta == 0 && encoder->config.abz.edge_timeout_ms > 0U)
    {
        uint32_t quiet_us = timestamp_us - encoder->abz_last_edge_us;
        if (quiet_us > encoder->config.abz.edge_timeout_ms * 1000U)
        {
            encoder->output.electrical_speed_rad_s = 0.0f;
            valid = false;
        }
    }

    /* ── output ── */
    encoder->output.electrical_angle_rad =
        common_math_wrap_0_2pi(encoder->output.mechanical_angle_rad * encoder->config.pole_pairs
                 + encoder->config.abz.electrical_offset_rad);
    encoder->output.valid = valid;

    encoder->stable_counter = valid ? (encoder->stable_counter + 1U) : 0U;
    encoder->abz_m_speed = speed_m;
    encoder->abz_t_speed = speed_t;
}

/* ── SPI update ─────────────────────────────────────────────────── */

void foc_encoder_spi_update(foc_encoder_t *encoder,
                            uint32_t raw_word,
                            uint32_t timestamp_us)
{
    uint32_t position;
    float mechanical_angle;
    float electrical_angle;
    float previous_electrical_angle;
    bool had_previous_angle;

    if (encoder == NULL || encoder->config.type != FOC_ENCODER_TYPE_SPI)
        return;

    encoder->spi_frame_raw = raw_word;

    /* ── CRC check (placeholder — BISS-C/SSI specific in real HW) ── */
    if (encoder->config.spi.use_crc)
    {
        /* TODO: protocol-specific CRC verification */
    }

    /* ── extract position ── */
    position = (raw_word >> (encoder->config.spi.bits_per_frame
                             - encoder->config.spi.position_bits))
               & encoder->config.spi.position_mask;
    encoder->output.raw_counts = (int32_t)position;

    /* ── convert to mechanical angle ── */
    mechanical_angle = (float)position
                       * COMMON_TWO_PI_F
                       / (float)(1UL << encoder->config.spi.position_bits);
    encoder->output.mechanical_angle_rad = mechanical_angle;

    /* ── electrical angle ── */
    electrical_angle = common_math_wrap_0_2pi(
        mechanical_angle * encoder->config.pole_pairs
        + encoder->config.spi.electrical_offset_rad);
    previous_electrical_angle = encoder->spi_last_electrical_angle_rad;
    had_previous_angle = encoder->spi_angle_seeded;
    encoder->output.electrical_angle_rad = electrical_angle;

    /* ── speed estimation & timeout (use PREVIOUS timestamp) ── */
    {
        uint32_t dt_us = 0U;
        if (encoder->spi_last_frame_us > 0U)
        {
            dt_us = timestamp_us - encoder->spi_last_frame_us;
        }

        /* speed from angle difference */
        if (dt_us > 0U && had_previous_angle)
        {
            float delta_angle = electrical_angle - previous_electrical_angle;
            /* wrap to [-π, π] */
            while (delta_angle >  3.14159265f) delta_angle -= 6.283185307f;
            while (delta_angle < -3.14159265f) delta_angle += 6.283185307f;
            encoder->output.electrical_speed_rad_s =
                delta_angle / ((float)dt_us * 1.0e-6f);
        }

        /* timeout: gap since last valid frame */
        if (dt_us > encoder->config.spi.frame_timeout_us && dt_us > 0U)
        {
            encoder->output.valid = false;
            encoder->spi_error_count++;
        }
        else
        {
            encoder->output.valid = true;
            encoder->output.index_detected = true;
            encoder->spi_error_count = 0U;
            encoder->spi_last_electrical_angle_rad = electrical_angle;
            encoder->spi_angle_seeded = true;
            encoder->stable_counter++;
        }
    }
    encoder->spi_last_frame_us = timestamp_us;
}

/* ── calibration ────────────────────────────────────────────────── */

void foc_encoder_calibrate_offset(foc_encoder_t *encoder,
                                  float known_electrical_angle_rad)
{
    float raw_electrical;

    if (encoder == NULL)
        return;

    raw_electrical = encoder->output.mechanical_angle_rad
                     * encoder->config.pole_pairs;
    known_electrical_angle_rad = common_math_wrap_0_2pi(known_electrical_angle_rad);

    /* offset = known_angle - raw_angle */
    float offset = common_math_wrap_0_2pi(known_electrical_angle_rad - raw_electrical);

    if (encoder->config.type == FOC_ENCODER_TYPE_ABZ)
        encoder->config.abz.electrical_offset_rad = offset;
    else if (encoder->config.type == FOC_ENCODER_TYPE_SPI)
        encoder->config.spi.electrical_offset_rad = offset;

    encoder->output.electrical_angle_rad = known_electrical_angle_rad;
}

/* ── consistency check ──────────────────────────────────────────── */

bool foc_encoder_check_consistency(const foc_encoder_t *encoder,
                                   float reference_angle_rad,
                                   float max_error_rad)
{
    float diff;

    if (encoder == NULL || !encoder->output.valid)
        return false;

    diff = fabsf(encoder->output.electrical_angle_rad - reference_angle_rad);
    if (diff > COMMON_TWO_PI_F / 2.0f)
        diff = COMMON_TWO_PI_F - diff; /* angular wrap */

    return diff <= max_error_rad;
}
