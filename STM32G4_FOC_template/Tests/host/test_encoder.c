/* Unit tests: encoder — ABZ counter, angle, speed, M/T blend, calibration */
#include "unity.h"
#include "foc_encoder.h"
#include <math.h>
#include <string.h>

static foc_encoder_t enc;

static foc_encoder_config_t make_abz_config(void)
{
    foc_encoder_config_t cfg;
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.type = FOC_ENCODER_TYPE_ABZ;
    cfg.pole_pairs = 7.0f;
    cfg.abz.counts_per_rev = 4096U;   /* 1024-line × 4 */
    cfg.abz.electrical_offset_rad = 0.0f;
    cfg.abz.speed_mt_threshold_rpm = 100U;
    cfg.abz.edge_timeout_ms = 100U;
    cfg.abz.T_method_clocks_hz = 1000000U;
    return cfg;
}

/* ── ABZ: basic counting ────────────────────────────────────────── */

static void test_abz_init_not_valid(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    TEST_ASSERT_FALSE(enc.output.valid);
    TEST_ASSERT_EQUAL_INT(0, enc.output.raw_counts);
}

static void test_abz_first_update_seeds_counter(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 1000, 1000U, 0U, false);
    TEST_ASSERT_EQUAL_INT(1000, enc.output.raw_counts);
    TEST_ASSERT_FLOAT_WITHIN(0.001f,
                             1000.0f * 6.283185307f / 4096.0f,
                             enc.output.mechanical_angle_rad);
}

static void test_abz_delta_produces_angle(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    /* 1024 counts = 90° mechanical */
    foc_encoder_abz_update(&enc, 1024, 1000U, 1000U, false);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.570796f, enc.output.mechanical_angle_rad);
    TEST_ASSERT_TRUE(enc.output.valid);
}

static void test_abz_overflow_wraps_correctly(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);

    /* seed near max */
    foc_encoder_abz_update(&enc, 4000, 0U, 0U, false);
    /* overflow by 100 counts */
    foc_encoder_abz_update(&enc, 100, 1000U, 1000U, false);

    float expected = 100.0f * 6.283185307f / 4096.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, expected, enc.output.mechanical_angle_rad);
}

static void test_abz_z_pulse_calibration(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);

    /* Z pulse at count 512 */
    foc_encoder_abz_update(&enc, 512, 1000U, 1000U, true);
    TEST_ASSERT_TRUE(enc.abz_index_calibrated);
    TEST_ASSERT_EQUAL_INT(512, enc.abz_index_count);
    TEST_ASSERT_TRUE(enc.output.index_detected);
}

/* ── ABZ: speed estimation ──────────────────────────────────────── */

static void test_abz_m_method_speed(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    /* 1024 counts in 100 ms → 1 rev in 400 ms → 2.5 rev/s → 15.7 rad/s mech */
    foc_encoder_abz_update(&enc, 1024, 100000U, 100000U, false);

    /* M-method: 1024/4096 rev in 0.1s → 2.5 rev/s → 15.708 rad/s mech
     * × 7 pole_pairs = 109.96 rad/s electrical */
    TEST_ASSERT_TRUE(enc.output.electrical_speed_rad_s > 50.0f);
}

static void test_abz_t_method_preserves_reverse_direction(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    cfg.abz.speed_mt_threshold_rpm = 1000U;
    foc_encoder_init(&enc, &cfg);

    foc_encoder_abz_update(&enc, 1000, 0U, 0U, false);
    foc_encoder_abz_update(&enc, 999, 1000000U, 1000000U, false);

    TEST_ASSERT_TRUE(enc.output.electrical_speed_rad_s < 0.0f);
}

/* ── ABZ: timeout ───────────────────────────────────────────────── */

static void test_abz_timeout_zeros_speed(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    cfg.abz.edge_timeout_ms = 10U;
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    foc_encoder_abz_update(&enc, 512, 1000U, 1000U, false);
    TEST_ASSERT_TRUE(enc.output.electrical_speed_rad_s > 0.0f);

    /* 20 ms later, no movement */
    foc_encoder_abz_update(&enc, 512, 21000U, 20000U, false);
    TEST_ASSERT_FLOAT_WITHIN(0.0f, 0.0f, enc.output.electrical_speed_rad_s);
    TEST_ASSERT_FALSE(enc.output.valid);
}

/* ── calibration ────────────────────────────────────────────────── */

static void test_calibrate_offset(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    foc_encoder_abz_update(&enc, 1024, 1000U, 1000U, false);
    /* mechanical = 90°, electrical = 90° × 7 = 630° ≡ 270° (4.71 rad) */

    /* calibrate: tell encoder the rotor is actually at 1.0 rad electrical */
    foc_encoder_calibrate_offset(&enc, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, enc.output.electrical_angle_rad);
}

/* ── consistency ────────────────────────────────────────────────── */

static void test_consistency_within_tolerance(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    foc_encoder_abz_update(&enc, 100, 1000U, 1000U, false);

    /* reference is close */
    bool ok = foc_encoder_check_consistency(&enc, enc.output.electrical_angle_rad + 0.05f, 0.1f);
    TEST_ASSERT_TRUE(ok);
}

static void test_consistency_outside_tolerance(void)
{
    foc_encoder_config_t cfg = make_abz_config();
    foc_encoder_init(&enc, &cfg);
    foc_encoder_abz_update(&enc, 0, 0U, 0U, false);
    foc_encoder_abz_update(&enc, 100, 1000U, 1000U, false);

    /* reference is far away */
    bool ok = foc_encoder_check_consistency(&enc, enc.output.electrical_angle_rad + 1.0f, 0.1f);
    TEST_ASSERT_FALSE(ok);
}

/* ── SPI: basic ─────────────────────────────────────────────────── */

static foc_encoder_config_t make_spi_config(void)
{
    foc_encoder_config_t cfg;
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.type = FOC_ENCODER_TYPE_SPI;
    cfg.pole_pairs = 7.0f;
    cfg.spi.spi_frequency_hz = 4000000U;
    cfg.spi.frame_timeout_us = 500U;
    cfg.spi.bits_per_frame = 32U;
    cfg.spi.position_bits = 17U;
    cfg.spi.position_mask = 0x1FFFFU;
    cfg.spi.use_crc = false;
    cfg.spi.electrical_offset_rad = 0.0f;
    return cfg;
}

static void test_spi_position_extraction(void)
{
    foc_encoder_config_t cfg = make_spi_config();
    foc_encoder_init(&enc, &cfg);

    /* 17-bit position half-scale = 0x10000.
     * Position is at MSB of 32-bit frame: raw = 0x10000 << 15 = 0x80000000 */
    uint32_t raw = 0x10000U << (32U - 17U); /* position in upper bits */
    foc_encoder_spi_update(&enc, raw, 1000U);

    /* half-scale → 180° mechanical = π rad */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.141593f, enc.output.mechanical_angle_rad);
    TEST_ASSERT_TRUE(enc.output.valid);
    TEST_ASSERT_TRUE(enc.output.index_detected);
}

static void test_spi_speed_uses_previous_angle(void)
{
    foc_encoder_config_t cfg = make_spi_config();
    foc_encoder_init(&enc, &cfg);

    foc_encoder_spi_update(&enc, 0U, 1000U);
    foc_encoder_spi_update(&enc, 1024U << (32U - 17U), 1400U);

    TEST_ASSERT_TRUE(enc.output.valid);
    TEST_ASSERT_TRUE(enc.output.electrical_speed_rad_s > 100.0f);
}

static void test_spi_timeout_invalid(void)
{
    foc_encoder_config_t cfg = make_spi_config();
    cfg.spi.frame_timeout_us = 500U; /* short timeout for testing */
    foc_encoder_init(&enc, &cfg);

    /* first frame: no previous timestamp → dt_us=0 → no timeout → valid */
    foc_encoder_spi_update(&enc, 0x10000U, 1000U);
    TEST_ASSERT_TRUE(enc.output.valid);

    /* second frame arrives within timeout window */
    foc_encoder_spi_update(&enc, 0x10000U, 1400U); /* dt = 400 us < 500 us */
    TEST_ASSERT_TRUE(enc.output.valid);

    /* third frame arrives AFTER timeout → should be invalid */
    foc_encoder_spi_update(&enc, 0x10000U, 3000U); /* dt = 1600 us > 500 us */
    TEST_ASSERT_FALSE(enc.output.valid);
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_encoder_run_all(void)
{
    RUN_TEST(test_abz_init_not_valid);
    RUN_TEST(test_abz_first_update_seeds_counter);
    RUN_TEST(test_abz_delta_produces_angle);
    RUN_TEST(test_abz_overflow_wraps_correctly);
    RUN_TEST(test_abz_z_pulse_calibration);
    RUN_TEST(test_abz_m_method_speed);
    RUN_TEST(test_abz_t_method_preserves_reverse_direction);
    RUN_TEST(test_abz_timeout_zeros_speed);
    RUN_TEST(test_calibrate_offset);
    RUN_TEST(test_consistency_within_tolerance);
    RUN_TEST(test_consistency_outside_tolerance);
    RUN_TEST(test_spi_position_extraction);
    RUN_TEST(test_spi_speed_uses_previous_angle);
    RUN_TEST(test_spi_timeout_invalid);
}
