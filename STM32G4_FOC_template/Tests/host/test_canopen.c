/* Unit tests: CANopen core — NMT, SDO, heartbeat */
#include "unity.h"
#include "co_core.h"
#include <string.h>
#include <stdbool.h>

/* ── mock ───────────────────────────────────────────────────────── */

static co_can_frame_t g_last_tx;
static bool           g_tx_sent;
static uint32_t       g_mock_tick;

static bool mock_send(void *user_data, const co_can_frame_t *frame)
{
    (void)user_data;
    g_last_tx = *frame;
    g_tx_sent = true;
    return true;
}

static void mock_set_timer(void *user_data, uint32_t ms) { (void)user_data; (void)ms; }

static uint32_t mock_get_tick(void *user_data) { (void)user_data; return g_mock_tick; }

/* ── test OD ────────────────────────────────────────────────────── */

static uint32_t g_test_device_type = 0x00020192UL; /* CiA402 servo drive */
static uint8_t  g_test_error_reg   = 0x00;
static uint32_t g_test_controlword = 0x0000UL;
static int32_t  g_test_target_vel  = 0;
static uint64_t g_test_large_value  = 0x1122334455667788ULL;

static co_od_entry_t g_test_od[] = {
    { 0x1000, 0x00, CO_OD_U32, CO_ACCESS_CONST, 4, &g_test_device_type, "Device type", NULL },
    { 0x1001, 0x00, CO_OD_U8,  CO_ACCESS_RO,    1, &g_test_error_reg,  "Error register", NULL },
    { 0x6040, 0x00, CO_OD_U16, CO_ACCESS_RW,     2, &g_test_controlword, "Controlword", NULL },
    { 0x60FF, 0x00, CO_OD_I32, CO_ACCESS_RW,     4, &g_test_target_vel, "Target velocity", NULL },
    { 0x3000, 0x00, CO_OD_VISIBLE_STRING, CO_ACCESS_RW, 8, &g_test_large_value, "Large value", NULL },
};

static co_t co;

static void setup_canopen(void)
{
    co_port_t port;
    port.user_data   = NULL;
    port.send        = mock_send;
    port.set_timer   = mock_set_timer;
    port.get_tick_ms = mock_get_tick;
    g_tx_sent = false;
    g_mock_tick = 0U;
    co_init(&co, &port, 1U, g_test_od, 5U);
}

/* ── NMT ────────────────────────────────────────────────────────── */

static void test_nmt_start_enters_operational(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_PRE_OPERATIONAL);
    co_can_frame_t rx;
    rx.id  = 0x000U;
    rx.dlc = 2U;
    rx.data[0] = 0x01; /* start */
    rx.data[1] = 0x01; /* node 1 */
    co_process_frame(&co, &rx);
    TEST_ASSERT_EQUAL_UINT(CO_NMT_OPERATIONAL, co.nmt_state);
}

static void test_nmt_stop_enters_stopped(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_OPERATIONAL);
    co_can_frame_t rx;
    rx.id  = 0x000U;
    rx.dlc = 2U;
    rx.data[0] = 0x02; /* stop */
    rx.data[1] = 0x00; /* all nodes */
    co_process_frame(&co, &rx);
    TEST_ASSERT_EQUAL_UINT(CO_NMT_STOPPED, co.nmt_state);
}

/* ── SDO upload ─────────────────────────────────────────────────── */

static void test_sdo_upload_device_type(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_PRE_OPERATIONAL);
    co_can_frame_t rx;
    rx.id  = 0x600U + 1U; /* SDO RX for node 1 */
    rx.dlc = 8U;
    rx.data[0] = 0x40; /* upload init */
    rx.data[1] = 0x00; /* index LSB */
    rx.data[2] = 0x10; /* index MSB = 0x1000 */
    rx.data[3] = 0x00; /* subindex 0 */
    rx.data[4] = 0x00;
    rx.data[5] = 0x00;
    rx.data[6] = 0x00;
    rx.data[7] = 0x00;

    g_tx_sent = false;
    co_process_frame(&co, &rx);
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x580U + 1U, g_last_tx.id);
    /* response should be expedited upload with device_type = 0x00020192 */
    TEST_ASSERT_EQUAL_UINT(0x92, g_last_tx.data[4]);
    TEST_ASSERT_EQUAL_UINT(0x01, g_last_tx.data[5]);
    TEST_ASSERT_EQUAL_UINT(0x02, g_last_tx.data[6]);
}

static void test_sdo_upload_large_object_aborts(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_PRE_OPERATIONAL);
    co_can_frame_t rx;
    rx.id  = 0x600U + 1U;
    rx.dlc = 8U;
    rx.data[0] = 0x40;
    rx.data[1] = 0x00;
    rx.data[2] = 0x30;
    rx.data[3] = 0x00;
    rx.data[4] = 0x00;
    rx.data[5] = 0x00;
    rx.data[6] = 0x00;
    rx.data[7] = 0x00;

    g_tx_sent = false;
    TEST_ASSERT_TRUE(co_process_frame(&co, &rx));
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x80, g_last_tx.data[0]);
}

/* ── SDO download ───────────────────────────────────────────────── */

static void test_sdo_download_controlword(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_OPERATIONAL);
    co_can_frame_t rx;
    rx.id  = 0x600U + 1U;
    rx.dlc = 8U;
    rx.data[0] = 0x22 | 0x01; /* download init, expedited, 2 bytes */
    rx.data[1] = 0x40; /* index LSB */
    rx.data[2] = 0x60; /* index MSB = 0x6040 */
    rx.data[3] = 0x00; /* subindex 0 */
    rx.data[4] = 0x0F; /* value LSB = 0x000F */
    rx.data[5] = 0x00;

    g_tx_sent = false;
    co_process_frame(&co, &rx);
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x000F, g_test_controlword);
}

static void test_sdo_download_large_object_aborts_without_truncation(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_OPERATIONAL);
    co_can_frame_t rx;
    uint64_t before = g_test_large_value;

    rx.id  = 0x600U + 1U;
    rx.dlc = 8U;
    rx.data[0] = 0x23;
    rx.data[1] = 0x00;
    rx.data[2] = 0x30;
    rx.data[3] = 0x00;
    rx.data[4] = 0xAA;
    rx.data[5] = 0xBB;
    rx.data[6] = 0xCC;
    rx.data[7] = 0xDD;

    g_tx_sent = false;
    TEST_ASSERT_TRUE(co_process_frame(&co, &rx));
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x80, g_last_tx.data[0]);
    TEST_ASSERT_TRUE(before == g_test_large_value);
}

/* ── heartbeat ──────────────────────────────────────────────────── */

static void test_heartbeat_sent_periodically(void)
{
    setup_canopen();
    co_nmt_set_state(&co, CO_NMT_OPERATIONAL);

    /* after 1000 ms */
    g_mock_tick = 1000U;
    g_tx_sent = false;
    co_background(&co);
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x700U + 1U, g_last_tx.id);
    TEST_ASSERT_EQUAL_UINT(CO_NMT_OPERATIONAL, g_last_tx.data[0]);
}

/* ── EMCY ───────────────────────────────────────────────────────── */

static void test_emcy_sends_correct_cob_id(void)
{
    setup_canopen();
    g_tx_sent = false;
    co_emcy_send(&co, 0x3210, 0x81, NULL, 0U);
    TEST_ASSERT_TRUE(g_tx_sent);
    TEST_ASSERT_EQUAL_UINT(0x080U + 1U, g_last_tx.id);
    TEST_ASSERT_EQUAL_UINT(0x10, g_last_tx.data[0]);  /* error code LSB */
    TEST_ASSERT_EQUAL_UINT(0x32, g_last_tx.data[1]);  /* error code MSB */
    TEST_ASSERT_EQUAL_UINT(0x81, g_last_tx.data[2]);  /* error register */
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_canopen_run_all(void)
{
    RUN_TEST(test_nmt_start_enters_operational);
    RUN_TEST(test_nmt_stop_enters_stopped);
    RUN_TEST(test_sdo_upload_device_type);
    RUN_TEST(test_sdo_upload_large_object_aborts);
    RUN_TEST(test_sdo_download_controlword);
    RUN_TEST(test_sdo_download_large_object_aborts_without_truncation);
    RUN_TEST(test_heartbeat_sent_periodically);
    RUN_TEST(test_emcy_sends_correct_cob_id);
}
