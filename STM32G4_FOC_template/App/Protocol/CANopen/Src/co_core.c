/**
 * @file    co_core.c
 * @brief   CANopen core implementation — NMT, SDO, PDO, Heartbeat, EMCY.
 *
 * COB-ID allocation (pre-defined connection set):
 *   NMT:   0x000
 *   SYNC:  0x080
 *   EMCY:  0x080 + node_id
 *   TPDO1: 0x180 + node_id
 *   RPDO1: 0x200 + node_id
 *   SDOtx: 0x580 + node_id
 *   SDOrx: 0x600 + node_id
 *   Heartbeat: 0x700 + node_id
 *
 * 关键函数:
 * - co_process_frame(): 分发 NMT、SDO download/upload 和 RPDO。
 * - co_tpdo_send(): 按对象字典映射组装并发送 TPDO。
 * - co_background(): 根据 heartbeat 周期发送节点状态。
 */
#include "co_core.h"
#include <string.h>

/* ── COB-ID helpers ─────────────────────────────────────────────── */

#define COB_NMT        0x000U
#define COB_SYNC       0x080U
#define COB_EMCY(n)    (0x080U + (n))
#define COB_TPDO1(n)   (0x180U + (n))
#define COB_RPDO1(n)   (0x200U + (n))
#define COB_SDO_TX(n)  (0x580U + (n))
#define COB_SDO_RX(n)  (0x600U + (n))
#define COB_HEART(n)   (0x700U + (n))

#define NMT_CMD_START          0x01
#define NMT_CMD_STOP           0x02
#define NMT_CMD_PRE_OP         0x80
#define NMT_CMD_RESET_NODE     0x81
#define NMT_CMD_RESET_COMM     0x82

/* ── SDO command specifiers ─────────────────────────────────────── */

#define SDO_CCS_DOWNLOAD_INIT  0x20  /* client→server: initiate download */
#define SDO_CCS_UPLOAD_INIT    0x40  /* client→server: initiate upload */
#define SDO_SCS_DOWNLOAD_RESP  0x60  /* server→client: download response */
#define SDO_SCS_UPLOAD_RESP    0x43  /* server→client: upload response (expedited, 4 bytes) */
#define SDO_SCS_ABORT          0x80

/* ── NMT ────────────────────────────────────────────────────────── */

void co_nmt_set_state(co_t *co, co_nmt_state_t state)
{
    if (co == NULL)
        return;

    co->nmt_state = state;
}

/* ── OD lookup ──────────────────────────────────────────────────── */

static const co_od_entry_t *od_find(const co_t *co, uint16_t index, uint8_t subindex)
{
    uint16_t i;

    if (co == NULL || co->od == NULL)
        return NULL;

    for (i = 0U; i < co->od_count; ++i)
    {
        if (co->od[i].index == index && co->od[i].subindex == subindex)
            return &co->od[i];
    }
    return NULL;
}

/* ── SDO ────────────────────────────────────────────────────────── */

static bool co_send_frame(co_t *co, const co_can_frame_t *tx)
{
    if (co == NULL || tx == NULL || co->port.send == NULL)
        return false;

    return co->port.send(co->port.user_data, tx);
}

static bool sdo_abort(co_t *co, uint16_t index, uint8_t subindex, uint32_t abort_code)
{
    co_can_frame_t tx;

    if (co == NULL)
        return false;

    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_ABORT;
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    tx.data[4] = (uint8_t)(abort_code & 0xFFU);
    tx.data[5] = (uint8_t)((abort_code >> 8U) & 0xFFU);
    tx.data[6] = (uint8_t)((abort_code >> 16U) & 0xFFU);
    tx.data[7] = (uint8_t)((abort_code >> 24U) & 0xFFU);

    (void)co_send_frame(co, &tx);
    return true;
}

static bool sdo_handle_upload(co_t *co, const co_can_frame_t *rx)
{
    uint16_t index;
    uint8_t  subindex;
    const co_od_entry_t *entry;
    uint32_t value;
    co_can_frame_t tx;

    if (co == NULL || rx == NULL || rx->dlc < 8U) return false;

    /* expedited upload request: CCS=0x40 | index | sub | reserved */
    index    = ((uint16_t)rx->data[1]) | ((uint16_t)rx->data[2] << 8U);
    subindex = rx->data[3];

    entry = od_find(co, index, subindex);
    if (entry == NULL || (entry->access != CO_ACCESS_RO && entry->access != CO_ACCESS_RW
                          && entry->access != CO_ACCESS_CONST))
    {
        return sdo_abort(co, index, subindex, CO_SDO_ABORT_OD_RANGE);
    }

    if (entry->size == 0U || entry->size > 4U || entry->data == NULL)
    {
        return sdo_abort(co, index, subindex, CO_SDO_ABORT_GENERAL);
    }

    /* read value from OD */
    value = 0U;
    (void)memcpy(&value, entry->data, entry->size);

    /* expedited upload response */
    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_UPLOAD_RESP | ((4U - entry->size) << 2U); /* n=0 for 4-byte */
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    tx.data[4] = (uint8_t)(value & 0xFFU);
    tx.data[5] = (uint8_t)((value >> 8U) & 0xFFU);
    tx.data[6] = (uint8_t)((value >> 16U) & 0xFFU);
    tx.data[7] = (uint8_t)((value >> 24U) & 0xFFU);

    return co_send_frame(co, &tx);
}

static bool sdo_handle_download(co_t *co, const co_can_frame_t *rx)
{
    uint16_t index;
    uint8_t  subindex;
    co_od_entry_t *entry;
    uint32_t value;
    co_can_frame_t tx;

    if (co == NULL || rx == NULL || rx->dlc < 8U) return false;

    index    = ((uint16_t)rx->data[1]) | ((uint16_t)rx->data[2] << 8U);
    subindex = rx->data[3];

    entry = (co_od_entry_t *)od_find(co, index, subindex);
    if (entry == NULL || entry->access == CO_ACCESS_RO || entry->access == CO_ACCESS_CONST)
    {
        return sdo_abort(co, index, subindex, CO_SDO_ABORT_OD_READ_ONLY);
    }

    if (entry->size == 0U || entry->size > 4U || entry->data == NULL)
    {
        return sdo_abort(co, index, subindex, CO_SDO_ABORT_GENERAL);
    }

    /* extract 4 bytes of data */
    value = ((uint32_t)rx->data[4])
          | ((uint32_t)rx->data[5] << 8U)
          | ((uint32_t)rx->data[6] << 16U)
          | ((uint32_t)rx->data[7] << 24U);

    /* validate write (safety-critical parameters can reject runtime changes) */
    if (entry->validate != NULL && !entry->validate(entry, &value))
    {
        return sdo_abort(co, index, subindex, CO_SDO_ABORT_GENERAL);
    }

    /* write to OD */
    (void)memcpy(entry->data, &value, entry->size);

    /* download response */
    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_SDO_TX(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = SDO_SCS_DOWNLOAD_RESP;
    tx.data[1] = (uint8_t)(index & 0xFFU);
    tx.data[2] = (uint8_t)((index >> 8U) & 0xFFU);
    tx.data[3] = subindex;
    return co_send_frame(co, &tx);
}

/* ── PDO ────────────────────────────────────────────────────────── */

bool co_tpdo_send(co_t *co, uint8_t tpdo_num)
{
    co_can_frame_t tx;
    uint8_t byte_idx;
    uint8_t i;
    (void)tpdo_num;

    if (co == NULL || co->port.send == NULL) return false;
    if (co->nmt_state != CO_NMT_OPERATIONAL) return false;
    if (co->tpdo1_count == 0U) return false;

    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_TPDO1(co->node_id);
    byte_idx = 0U;

    for (i = 0U; i < co->tpdo1_count && byte_idx < 8U; ++i)
    {
        uint32_t map   = co->tpdo1_map[i];
        uint16_t idx   = (uint16_t)((map >> 16U) & 0xFFFFU);
        uint8_t  sub   = (uint8_t)((map >> 8U) & 0xFFU);
        uint8_t  len   = (uint8_t)(map & 0xFFU);
        const co_od_entry_t *entry = od_find(co, idx, sub);

        if (entry != NULL && entry->data != NULL &&
            len > 0U && len <= 4U && (byte_idx + len) <= 8U)
        {
            (void)memcpy(&tx.data[byte_idx], entry->data, len);
            byte_idx += len;
        }
    }

    tx.dlc = byte_idx;
    return co_send_frame(co, &tx);
}

/* ── EMCY ───────────────────────────────────────────────────────── */

bool co_emcy_send(co_t *co, uint16_t error_code, uint8_t error_reg,
                  const uint8_t *mfg_data, uint8_t mfg_len)
{
    co_can_frame_t tx;
    if (co == NULL || co->port.send == NULL)
        return false;

    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_EMCY(co->node_id);
    tx.dlc = 8U;
    tx.data[0] = (uint8_t)(error_code & 0xFFU);
    tx.data[1] = (uint8_t)((error_code >> 8U) & 0xFFU);
    tx.data[2] = error_reg;

    if (mfg_data != NULL && mfg_len <= 5U)
        (void)memcpy(&tx.data[3], mfg_data, mfg_len);

    return co_send_frame(co, &tx);
}

/* ── NMT processing ─────────────────────────────────────────────── */

static bool handle_nmt(co_t *co, const co_can_frame_t *rx)
{
    uint8_t cmd;
    uint8_t target_node;

    if (co == NULL || rx == NULL || rx->dlc < 2U)
        return false;

    cmd = rx->data[0];
    target_node = rx->data[1];

    if (target_node != 0U && target_node != co->node_id)
        return false; /* not for us */

    switch (cmd)
    {
        case NMT_CMD_START:
            co_nmt_set_state(co, CO_NMT_OPERATIONAL);
            break;
        case NMT_CMD_STOP:
            co_nmt_set_state(co, CO_NMT_STOPPED);
            break;
        case NMT_CMD_PRE_OP:
            co_nmt_set_state(co, CO_NMT_PRE_OPERATIONAL);
            break;
        case NMT_CMD_RESET_NODE:
        case NMT_CMD_RESET_COMM:
            co_nmt_set_state(co, CO_NMT_INITIALISING);
            /* platform should trigger a reset after this */
            break;
        default:
            break;
    }
    return true;
}

/* ── heartbeat ──────────────────────────────────────────────────── */

static void heartbeat_send(co_t *co)
{
    co_can_frame_t tx;
    if (co == NULL || co->heartbeat_ms == 0U) return;

    (void)memset(&tx, 0, sizeof(tx));
    tx.id  = COB_HEART(co->node_id);
    tx.dlc = 1U;
    tx.data[0] = (uint8_t)co->nmt_state;
    (void)co_send_frame(co, &tx);
}

/* ── public ─────────────────────────────────────────────────────── */

void co_init(co_t *co, const co_port_t *port, uint8_t node_id,
             const co_od_entry_t *od, uint16_t od_count)
{
    if (co == NULL)
        return;

    (void)memset(co, 0, sizeof(*co));
    if (port != NULL)
        co->port = *port;
    co->node_id = node_id & 0x7FU;
    co->od      = od;
    co->od_count = od_count;
    co->nmt_state = CO_NMT_INITIALISING;
    co->heartbeat_ms = 1000U; /* default 1 s */
}

bool co_process_frame(co_t *co, const co_can_frame_t *frame)
{
    if (co == NULL || frame == NULL) return false;

    /* NMT (always processed) */
    if (frame->id == COB_NMT && frame->dlc >= 2U)
        return handle_nmt(co, frame);

    /* In STOPPED state, only NMT is processed */
    if (co->nmt_state == CO_NMT_STOPPED)
        return false;

    /* SDO RX */
    if (frame->id == COB_SDO_RX(co->node_id))
    {
        uint8_t ccs = frame->data[0] & 0xE0U;
        if (ccs == SDO_CCS_UPLOAD_INIT)
            return sdo_handle_upload(co, frame);
        if (ccs == SDO_CCS_DOWNLOAD_INIT)
            return sdo_handle_download(co, frame);
    }

    /* RPDO1 */
    if (frame->id == COB_RPDO1(co->node_id) && co->nmt_state == CO_NMT_OPERATIONAL)
    {
        uint8_t byte_idx = 0U;
        uint8_t i;
        for (i = 0U; i < co->rpdo1_count && byte_idx < frame->dlc; ++i)
        {
            uint32_t map   = co->rpdo1_map[i];
            uint16_t idx   = (uint16_t)((map >> 16U) & 0xFFFFU);
            uint8_t  sub   = (uint8_t)((map >> 8U) & 0xFFU);
            uint8_t  len   = (uint8_t)(map & 0xFFU);
            co_od_entry_t *entry = (co_od_entry_t *)od_find(co, idx, sub);

            if (entry != NULL && entry->data != NULL &&
                len > 0U && len <= 4U && (byte_idx + len) <= frame->dlc)
            {
                /* validate write through callback if registered */
                if (entry->validate == NULL ||
                    entry->validate(entry, &frame->data[byte_idx]))
                {
                    (void)memcpy(entry->data, &frame->data[byte_idx], len);
                }
                byte_idx += len;
            }
        }
        return true;
    }

    return false;
}

void co_background(co_t *co)
{
    uint32_t now;

    if (co == NULL || co->heartbeat_ms == 0U || co->port.get_tick_ms == NULL) return;

    now = co->port.get_tick_ms(co->port.user_data);
    if ((now - co->last_heartbeat_tick) >= co->heartbeat_ms)
    {
        heartbeat_send(co);
        co->last_heartbeat_tick = now;
    }
}
