/* Unit tests: Flash parameter storage — CRC, dual-page, migration, factory */
#include "unity.h"
#include "foc_nvm.h"
#include "common_crc.h"
#include "foc_parameters.h"
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

/* ── mock Flash memory ──────────────────────────────────────────── */

#define MOCK_PAGE_SIZE  2048U
#define MOCK_TOTAL_SIZE (MOCK_PAGE_SIZE * 3U)
#define MOCK_START      0x08010000U

static uint8_t  mock_flash[MOCK_TOTAL_SIZE];
static bool     mock_locked;

static bool mock_unlock(void *user_data)
{
    (void)user_data;
    mock_locked = false;
    return true;
}

static bool mock_lock(void *user_data)
{
    (void)user_data;
    mock_locked = true;
    return true;
}

static bool mock_erase_page(void *user_data, uint32_t page_addr)
{
    uint32_t offset = page_addr - MOCK_START;
    (void)user_data;
    if (offset >= MOCK_TOTAL_SIZE) return false;
    if (mock_locked) return false;
    memset(&mock_flash[offset], 0xFF, MOCK_PAGE_SIZE);
    return true;
}

static bool mock_write_word(void *user_data, uint32_t addr, uint32_t data)
{
    uint32_t offset = addr - MOCK_START;
    (void)user_data;
    if (offset + 4U > MOCK_TOTAL_SIZE) return false;
    if (mock_locked) return false;
    /* Flash: can only change 1→0.  Erased state is 0xFF. */
    mock_flash[offset + 0U] = (uint8_t)(data & 0xFFU);
    mock_flash[offset + 1U] = (uint8_t)((data >> 8U) & 0xFFU);
    mock_flash[offset + 2U] = (uint8_t)((data >> 16U) & 0xFFU);
    mock_flash[offset + 3U] = (uint8_t)((data >> 24U) & 0xFFU);
    return true;
}

static bool mock_read(void *user_data, uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t offset = addr - MOCK_START;
    (void)user_data;
    if (offset + len > MOCK_TOTAL_SIZE) return false;
    memcpy(buf, &mock_flash[offset], len);
    return true;
}

static foc_nvm_port_t mock_port(void)
{
    foc_nvm_port_t port;
    port.user_data  = NULL;
    port.unlock     = mock_unlock;
    port.lock       = mock_lock;
    port.erase_page = mock_erase_page;
    port.write_word = mock_write_word;
    port.read       = mock_read;
    port.page_size  = MOCK_PAGE_SIZE;
    port.start_addr = MOCK_START;
    port.total_size = MOCK_TOTAL_SIZE;
    return port;
}

static void reset_mock_flash(void)
{
    memset(mock_flash, 0xFF, MOCK_TOTAL_SIZE);
    mock_locked = true;
}

/* ── CRC32 tests ────────────────────────────────────────────────── */

static void test_crc32_known_vector(void)
{
    /* "123456789" → 0xCBF43926 (standard CRC-32 check) */
    const uint8_t data[] = "123456789";
    uint32_t crc = common_crc32(data, 9U);
    TEST_ASSERT_EQUAL_UINT(0xCBF43926UL, crc);
}

static void test_crc32_empty(void)
{
    /* CRC of empty data with standard CRC-32: init ^ final_xor = 0 */
    uint32_t crc = common_crc32(NULL, 0U);
    TEST_ASSERT_EQUAL_UINT(0UL, crc);
}

static void test_crc32_zero_data(void)
{
    uint8_t zeros[16];
    memset(zeros, 0, sizeof(zeros));
    uint32_t crc = common_crc32(zeros, sizeof(zeros));
    /* CRC of zeros is non-zero, non-trivial */
    TEST_ASSERT_TRUE(crc != 0UL);
}

/* ── NVM: init and empty state ──────────────────────────────────── */

static void test_nvm_load_empty_returns_false(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t cfg;
    reset_mock_flash();
    foc_nvm_init(&port);

    bool ok = foc_nvm_load(&cfg);
    TEST_ASSERT_FALSE(ok);
}

/* ── NVM: save and load ─────────────────────────────────────────── */

static foc_motor_config_t make_test_config(void)
{
    foc_motor_config_t cfg;
    foc_parameters_load_defaults(&cfg);
    /* set a distinctive value to verify round-trip */
    cfg.motor.pole_pairs = 14.0f;
    cfg.limits.max_phase_current_a = 12.5f;
    return cfg;
}

static void test_nvm_save_load_roundtrip(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t written, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    written = make_test_config();
    TEST_ASSERT_TRUE(foc_nvm_save(&written));

    memset(&loaded, 0, sizeof(loaded));
    TEST_ASSERT_TRUE(foc_nvm_load(&loaded));

    TEST_ASSERT_EQUAL_FLOAT(14.0f, loaded.motor.pole_pairs);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12.5f, loaded.limits.max_phase_current_a);
    TEST_ASSERT_EQUAL_INT(written.feedback_source, loaded.feedback_source);
}

/* ── NVM: dual-page ─────────────────────────────────────────────── */

static void test_nvm_dual_page_alternates(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t cfg1, cfg2, cfg3, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    /* save config v1 → page 0 */
    cfg1 = make_test_config();
    cfg1.motor.pole_pairs = 4.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&cfg1));

    /* save config v2 → page 1 (page 0 is valid and newer) */
    cfg2 = make_test_config();
    cfg2.motor.pole_pairs = 8.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&cfg2));

    /* load should return v2 (higher version on page 1) */
    foc_nvm_load(&loaded);
    TEST_ASSERT_EQUAL_FLOAT(8.0f, loaded.motor.pole_pairs);

    /* save config v3 -> page 0.  Loading must use sequence, not layout version. */
    cfg3 = make_test_config();
    cfg3.motor.pole_pairs = 12.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&cfg3));

    memset(&loaded, 0, sizeof(loaded));
    TEST_ASSERT_TRUE(foc_nvm_load(&loaded));
    TEST_ASSERT_EQUAL_FLOAT(12.0f, loaded.motor.pole_pairs);
}

/* ── NVM: factory ───────────────────────────────────────────────── */

static void test_nvm_factory_save_and_restore(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t factory_cfg, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    /* write factory */
    factory_cfg = make_test_config();
    factory_cfg.motor.pole_pairs = 21.0f;
    TEST_ASSERT_TRUE(foc_nvm_write_factory(&factory_cfg));

    /* corrupt active area by saving different values */
    foc_motor_config_t temp = make_test_config();
    temp.motor.pole_pairs = 7.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&temp));
    temp.motor.pole_pairs = 8.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&temp));
    temp.motor.pole_pairs = 9.0f;
    TEST_ASSERT_TRUE(foc_nvm_save(&temp));

    /* restore factory */
    TEST_ASSERT_TRUE(foc_nvm_restore_factory(&loaded));
    TEST_ASSERT_EQUAL_FLOAT(21.0f, loaded.motor.pole_pairs);
}

/* ── NVM: erase all ─────────────────────────────────────────────── */

static void test_nvm_erase_all_clears(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t cfg, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    cfg = make_test_config();
    foc_nvm_save(&cfg);
    TEST_ASSERT_TRUE(foc_nvm_load(&loaded));

    foc_nvm_erase_all();
    TEST_ASSERT_FALSE(foc_nvm_load(&loaded));
}

/* ── NVM: version migration ─────────────────────────────────────── */

static void test_nvm_version_migration_stub(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t cfg, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    /* save at V1 */
    cfg = make_test_config();
    TEST_ASSERT_TRUE(foc_nvm_save(&cfg));

    /* load should succeed (V1→V1 identity migration) */
    TEST_ASSERT_TRUE(foc_nvm_load(&loaded));
    TEST_ASSERT_EQUAL_FLOAT(cfg.motor.pole_pairs, loaded.motor.pole_pairs);
}

/* ── NVM: corrupted data rejected ───────────────────────────────── */

static void test_nvm_corrupted_magic_rejected(void)
{
    foc_nvm_port_t port = mock_port();
    foc_motor_config_t cfg, loaded;
    reset_mock_flash();
    foc_nvm_init(&port);

    cfg = make_test_config();
    TEST_ASSERT_TRUE(foc_nvm_save(&cfg));

    /* corrupt the magic byte in mock flash (page 0, byte 0) */
    mock_flash[0] = 0x00;

    TEST_ASSERT_FALSE(foc_nvm_load(&loaded));
}

/* ── runner ─────────────────────────────────────────────────────── */

void test_flash_params_run_all(void)
{
    RUN_TEST(test_crc32_known_vector);
    RUN_TEST(test_crc32_empty);
    RUN_TEST(test_crc32_zero_data);
    RUN_TEST(test_nvm_load_empty_returns_false);
    RUN_TEST(test_nvm_save_load_roundtrip);
    RUN_TEST(test_nvm_dual_page_alternates);
    RUN_TEST(test_nvm_factory_save_and_restore);
    RUN_TEST(test_nvm_erase_all_clears);
    RUN_TEST(test_nvm_version_migration_stub);
    RUN_TEST(test_nvm_corrupted_magic_rejected);
}
