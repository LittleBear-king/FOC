/**
 * @file    co_core.h
 * @brief   CANopen core — NMT, Object Dictionary, SDO, PDO, EMCY.
 *
 * Minimal CANopen slave implementing CiA 301 + CiA 402 drive profile.
 * Designed for STM32G4 FDCAN, portable to other CAN controllers.
 *
 * 关键函数:
 * - co_process_frame(): 处理 NMT、SDO 和 RPDO 输入帧。
 * - co_background(): 周期性发送 heartbeat。
 * - co_tpdo_send()/co_emcy_send(): 发送过程数据和紧急错误帧。
 */
#ifndef CO_CORE_H
#define CO_CORE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── CAN frame ──────────────────────────────────────────────────── */

typedef struct
{
    uint32_t id;       /**< CAN-ID (11-bit or 29-bit). */
    uint8_t  dlc;      /**< Data length (0-8). */
    uint8_t  data[8];  /**< Payload. */
    bool     ext;      /**< Extended frame (29-bit ID). */
} co_can_frame_t;

/* ── NMT states ─────────────────────────────────────────────────── */

typedef enum {
    CO_NMT_INITIALISING  = 0,
    CO_NMT_PRE_OPERATIONAL = 4,
    CO_NMT_OPERATIONAL   = 5,
    CO_NMT_STOPPED       = 127,
} co_nmt_state_t;

/* ── SDO abort codes ────────────────────────────────────────────── */

#define CO_SDO_ABORT_NONE          0x00000000UL
#define CO_SDO_ABORT_OD_RANGE      0x06020000UL
#define CO_SDO_ABORT_OD_READ_ONLY  0x06010002UL
#define CO_SDO_ABORT_GENERAL       0x08000000UL

/* ── Object Dictionary entry ────────────────────────────────────── */

typedef uint8_t  co_od_type_t;
#define CO_OD_U8     0x05
#define CO_OD_U16    0x06
#define CO_OD_U32    0x07
#define CO_OD_I8     0x02
#define CO_OD_I16    0x03
#define CO_OD_I32    0x04
#define CO_OD_FLOAT  0x08
#define CO_OD_VISIBLE_STRING 0x09

typedef enum {
    CO_ACCESS_RO  = 0,   /* read-only */
    CO_ACCESS_WO  = 1,   /* write-only */
    CO_ACCESS_RW  = 2,   /* read-write */
    CO_ACCESS_CONST = 3, /* constant (read-only, never changes) */
} co_access_t;

typedef struct co_od_entry co_od_entry_t;

/**
 * @brief Validation callback for SDO/PDO writes.
 * @param entry    The OD entry being written to.
 * @param new_data Pointer to the new value (size = entry->size bytes).
 * @return true    Accept the write.
 * @return false   Reject the write (SDO abort will be sent).
 */
typedef bool (*co_od_validate_fn)(const co_od_entry_t *entry, const void *new_data);

struct co_od_entry
{
    uint16_t    index;          /**< OD index (0x1000-0xFFFF). */
    uint8_t     subindex;       /**< Sub-index (0-255). */
    co_od_type_t type;          /**< Data type. */
    co_access_t  access;        /**< Access rights. */
    uint32_t    size;           /**< Data size in bytes. */
    void       *data;           /**< Pointer to runtime variable. */
    const char  *name;          /**< Human-readable name (for EDS generation). */
    co_od_validate_fn validate; /**< Optional write validator (NULL = accept all). */
};

/* ── port interface ─────────────────────────────────────────────── */

typedef struct
{
    void  *user_data;
    bool (*send)(void *user_data, const co_can_frame_t *frame);
    void (*set_timer)(void *user_data, uint32_t ms);
    uint32_t (*get_tick_ms)(void *user_data);
} co_port_t;

/* ── CANopen instance ───────────────────────────────────────────── */

typedef struct
{
    co_port_t     port;
    uint8_t       node_id;
    co_nmt_state_t nmt_state;
    uint16_t      heartbeat_ms;
    uint32_t      last_heartbeat_tick;

    /* object dictionary */
    const co_od_entry_t *od;      /**< OD table (sorted by index+subindex). */
    uint16_t        od_count;     /**< Number of entries. */

    /* PDO mapping */
    uint32_t rpdo1_map[8];        /**< RPDO1 mapping (index:sub:len). */
    uint32_t tpdo1_map[8];        /**< TPDO1 mapping. */
    uint8_t  rpdo1_count;
    uint8_t  tpdo1_count;
} co_t;

/* ── API ────────────────────────────────────────────────────────── */

void co_init(co_t *co, const co_port_t *port, uint8_t node_id,
             const co_od_entry_t *od, uint16_t od_count);

/**
 * @brief Process an incoming CAN frame.
 * @return true if the frame was consumed (reply may have been sent).
 */
bool co_process_frame(co_t *co, const co_can_frame_t *frame);

/**
 * @brief Periodic background task (call every ~1 ms).
 *
 * Handles heartbeat production and NMT state timeouts.
 */
void co_background(co_t *co);

/**
 * @brief Enter a specific NMT state (called by NMT master command or internally).
 */
void co_nmt_set_state(co_t *co, co_nmt_state_t state);

/**
 * @brief Send an EMCY message.
 */
bool co_emcy_send(co_t *co, uint16_t error_code, uint8_t error_reg,
                  const uint8_t *mfg_data, uint8_t mfg_len);

/**
 * @brief Send a TPDO with current mapped data from the OD.
 */
bool co_tpdo_send(co_t *co, uint8_t tpdo_num);

#ifdef __cplusplus
}
#endif

#endif /* CO_CORE_H */
