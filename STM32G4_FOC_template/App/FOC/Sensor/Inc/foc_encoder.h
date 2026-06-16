/**
 * @file    foc_encoder.h
 * @brief   Encoder interface — ABZ incremental + SPI absolute.
 *
 * This module provides a unified encoder abstraction above the platform layer.
 * The platform layer is responsible for reading raw hardware registers (TIM
 * counter, SPI RX buffer) and passing them to the encoder module for
 * angle/speed computation, calibration, and fault detection.
 *
 * 关键函数:
 * - foc_encoder_abz_update(): 处理 ABZ 计数、Z 脉冲、M/T 测速和超时。
 * - foc_encoder_spi_update(): 处理 SPI 绝对值位置帧并估算速度。
 * - foc_encoder_calibrate_offset(): 把当前位置锁定为已知电角度。
 */
#ifndef FOC_ENCODER_H
#define FOC_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "foc_types.h"

/* ── encoder output ─────────────────────────────────────────────── */

/**
 * @brief Encoder output — angle, speed, and validity.
 */
typedef struct
{
    float electrical_angle_rad;   /**< Electrical angle [rad] = raw_angle * pole_pairs + offset. */
    float mechanical_angle_rad;   /**< Raw mechanical angle [rad] before offset and pole count. */
    float electrical_speed_rad_s; /**< Electrical angular speed [rad/s]. */
    int32_t raw_counts;           /**< Raw ABZ counter value or SPI position word. */
    bool valid;                   /**< Data valid — cleared on fault / timeout. */
    bool index_detected;          /**< Z-pulse (ABZ) or valid frame (SPI) received. */
} foc_encoder_output_t;

/* ── encoder configuration ──────────────────────────────────────── */

/**
 * @brief ABZ incremental encoder configuration.
 */
typedef struct
{
    uint32_t counts_per_rev;      /**< Encoder lines × 4 (quadrature). */
    float electrical_offset_rad;  /**< Electrical offset between index and rotor d-axis. */
    uint32_t speed_mt_threshold_rpm; /**< Speed above which M-method is used (below: T-method). */
    uint32_t edge_timeout_ms;     /**< No edge within this window → speed = 0. */
    uint32_t T_method_clocks_hz;  /**< High-resolution timer clock for T-method speed. */
} foc_encoder_abz_config_t;

/**
 * @brief SPI absolute encoder configuration.
 */
typedef struct
{
    uint32_t spi_frequency_hz;    /**< SPI clock frequency [Hz]. */
    uint32_t frame_timeout_us;    /**< Max gap between SPI reads before marking invalid. */
    uint32_t bits_per_frame;      /**< Total bits per SPI frame (e.g. BISS-C: data + CRC). */
    uint32_t position_bits;       /**< Position data width (MSB-first). */
    uint32_t position_mask;       /**< Bitmask for extracting position from raw word. */
    bool use_crc;                 /**< Enable CRC verification if protocol supports it. */
    float electrical_offset_rad;  /**< Electrical offset between raw zero and rotor d-axis. */
} foc_encoder_spi_config_t;

/**
 * @brief Top-level encoder configuration.
 */
typedef struct
{
    foc_encoder_type_t type;      /**< NONE / ABZ / SPI. */
    float pole_pairs;             /**< Motor pole pairs for mechanical→electrical conversion. */
    foc_encoder_abz_config_t abz; /**< ABZ config (valid when type == ABZ). */
    foc_encoder_spi_config_t spi; /**< SPI config (valid when type == SPI). */
} foc_encoder_config_t;

/* ── encoder state ──────────────────────────────────────────────── */

/**
 * @brief Runtime encoder state object.
 */
typedef struct
{
    foc_encoder_config_t config;          /**< Static configuration snapshot. */
    foc_encoder_output_t output;          /**< Latest computed output. */

    /* ABZ state */
    bool     abz_seeded;                  /**< First counter value received. */
    int32_t  abz_last_count;              /**< Previous counter snapshot. */
    int32_t  abz_count_delta;             /**< Counter increment since last update. */
    uint32_t abz_last_edge_us;            /**< Timestamp of last valid edge [us]. */
    uint32_t abz_index_count;             /**< Counter value captured at Z pulse. */
    bool     abz_index_calibrated;        /**< Index pulse has been captured. */
    float    abz_m_speed;                 /**< M-method speed estimate [mech rad/s]. */
    float    abz_t_speed;                 /**< T-method speed estimate [mech rad/s]. */

    /* SPI state */
    uint32_t spi_last_frame_us;           /**< Timestamp of last valid SPI frame [us]. */
    uint32_t spi_error_count;             /**< Consecutive CRC / frame errors. */
    uint32_t spi_frame_raw;               /**< Most recent raw SPI data word. */
    float    spi_last_electrical_angle_rad; /**< Previous electrical angle for speed estimation. */
    bool     spi_angle_seeded;            /**< Previous SPI angle is available. */

    /* general */
    uint32_t stable_counter;              /**< Consecutive valid samples. */
} foc_encoder_t;

/* ── public API ─────────────────────────────────────────────────── */

/**
 * @brief Initialise encoder with static configuration.
 */
void foc_encoder_init(foc_encoder_t *encoder, const foc_encoder_config_t *config);

/**
 * @brief Reset dynamic state while keeping configuration.
 */
void foc_encoder_reset(foc_encoder_t *encoder);

/* ── ABZ API ────────────────────────────────────────────────────── */

/**
 * @brief Feed a new ABZ counter value.
 *
 * The platform captures the TIM counter at the control-loop rate and passes
 * it here.  The function handles overflow/underflow, M/T speed estimation,
 * Z-pulse calibration, and timeout detection.
 *
 * @param encoder       Encoder instance.
 * @param count         Raw TIM counter value.
 * @param timestamp_us  Timestamp of this sample [us] for speed estimation.
 * @param delta_us      Time since previous call [us].
 * @param z_active      True if Z (index) pulse is currently active.
 */
void foc_encoder_abz_update(foc_encoder_t *encoder,
                            int32_t count,
                            uint32_t timestamp_us,
                            uint32_t delta_us,
                            bool z_active);

/* ── SPI API ────────────────────────────────────────────────────── */

/**
 * @brief Feed a new SPI frame from the absolute encoder.
 *
 * The platform reads the SPI RX register at or near the control-loop rate
 * and passes the raw word + timestamp here.
 *
 * @param encoder       Encoder instance.
 * @param raw_word      Raw SPI data word (position + optional CRC / status).
 * @param timestamp_us  Timestamp of this frame [us].
 */
void foc_encoder_spi_update(foc_encoder_t *encoder,
                            uint32_t raw_word,
                            uint32_t timestamp_us);

/* ── calibration ────────────────────────────────────────────────── */

/**
 * @brief Lock the current encoder position as the electrical zero-offset.
 *
 * Call this when the rotor is known to be aligned with phase-A (after DC
 * alignment or Hall alignment).  Stores the offset in config.electrical_offset.
 */
void foc_encoder_calibrate_offset(foc_encoder_t *encoder, float known_electrical_angle_rad);

/* ── fault / consistency ────────────────────────────────────────── */

/**
 * @brief Compare encoder angle against an independent reference (e.g. Hall sector).
 *
 * @return true if the difference is within a configured plausibility window.
 */
bool foc_encoder_check_consistency(const foc_encoder_t *encoder,
                                   float reference_angle_rad,
                                   float max_error_rad);

#ifdef __cplusplus
}
#endif

#endif /* FOC_ENCODER_H */
