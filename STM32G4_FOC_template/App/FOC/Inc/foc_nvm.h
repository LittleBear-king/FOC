/**
 * @file    foc_nvm.h
 * @brief   Non-volatile parameter storage — dual-page, CRC-protected.
 *
 * Stores foc_motor_config_t in internal Flash with two alternating active
 * pages, CRC32 integrity check, monotonic commit sequence tracking, and a
 * separate factory-default page.
 *
 * The module is platform-independent; the physical Flash operations are
 * injected via foc_nvm_port_t at init time.
 *
 * 关键函数:
 * - foc_nvm_load(): 读取最新有效 active 参数页。
 * - foc_nvm_save(): 写入 inactive 参数页并用 sequence 提交。
 * - foc_nvm_write_factory()/foc_nvm_restore_factory(): 管理独立出厂参数页。
 */
#ifndef FOC_NVM_H
#define FOC_NVM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "foc_parameters.h"

/* ── constants ──────────────────────────────────────────────────── */

#define FOC_NVM_MAGIC          0x464F434BUL  /**< "FOCK" — parameter block magic. */
#define FOC_NVM_HEADER_SIZE    20U           /**< Header size in bytes. */
#define FOC_NVM_VERSION_CURRENT 2U            /**< Current parameter layout version. */

/* ── NVM port (platform-provided) ───────────────────────────────── */

/**
 * @brief Platform-specific Flash operation callbacks.
 *
 * The platform implements these with HAL_FLASH_Program / HAL_FLASHEx_Erase
 * or external EEPROM I2C/SPI.  All addresses are absolute byte addresses.
 */
typedef struct
{
    void *user_data;                                   /**< Platform-private context. */

    bool (*unlock)(void *user_data);                   /**< Unlock Flash for write/erase. */
    bool (*lock)(void *user_data);                     /**< Re-lock Flash after operation. */

    bool (*erase_page)(void *user_data,
                       uint32_t page_addr);            /**< Erase one Flash page. */

    bool (*write_word)(void *user_data,
                       uint32_t addr,
                       uint32_t data);                 /**< Write single 32-bit word. */

    bool (*read)(void *user_data,
                 uint32_t addr,
                 uint8_t *buf,
                 uint32_t len);                        /**< Read len bytes from Flash. */

    uint32_t page_size;                                /**< Erase page size [bytes]. */
    uint32_t start_addr;                               /**< Base address of NVM region. */
    uint32_t total_size;                               /**< Total bytes reserved for NVM (>= 3 pages). */
} foc_nvm_port_t;

/* ── parameter block header (on-flash layout) ───────────────────── */

typedef struct
{
    uint32_t magic;       /**< FOC_NVM_MAGIC. */
    uint32_t version;     /**< Parameter layout version. */
    uint32_t data_size;   /**< sizeof(foc_motor_config_t) when written. */
    uint32_t crc32;       /**< CRC-32 of the config data that follows. */
    uint32_t sequence;    /**< Monotonic commit counter for active-page selection. */
} foc_nvm_header_t;

/* ── public API ─────────────────────────────────────────────────── */

/**
 * @brief Initialise the NVM subsystem with a platform port.
 *
 * @param port  Platform Flash port (copied internally).
 */
void foc_nvm_init(const foc_nvm_port_t *port);

/**
 * @brief Load the latest valid parameter block into config.
 *
 * Scans both active pages, picks the one with valid CRC and higher sequence.
 * If no valid page exists, returns false and leaves config untouched
 * (caller should load factory defaults).
 *
 * @param config  Output — filled with stored parameters on success.
 * @return true   Valid parameters loaded.
 * @return false  No valid page; use defaults.
 */
bool foc_nvm_load(foc_motor_config_t *config);

/**
 * @brief Save parameters to Flash.
 *
 * Writes to the inactive page, verifies CRC, then marks it active.
 * The old page remains valid until the new one is fully committed.
 *
 * @param config  Parameters to store.
 * @return true   Write + verify succeeded.
 */
bool foc_nvm_save(const foc_motor_config_t *config);

/**
 * @brief Store factory-default parameters permanently.
 *
 * Factory data is written once and never overwritten by save().
 * Call this during production programming.
 *
 * @param config  Factory-default parameters.
 * @return true   Factory block written and verified.
 */
bool foc_nvm_write_factory(const foc_motor_config_t *config);

/**
 * @brief Restore parameters from the factory block.
 *
 * Overwrites the current active config with factory defaults.
 *
 * @param config  Output — filled with factory parameters on success.
 * @return true   Factory data exists and was loaded.
 */
bool foc_nvm_restore_factory(foc_motor_config_t *config);

/**
 * @brief Erase all NVM pages (return to blank state).
 *
 * Used for development / recovery.  After this, both pages are blank
 * and the next save() creates a fresh active page.
 */
bool foc_nvm_erase_all(void);

#ifdef __cplusplus
}
#endif

#endif /* FOC_NVM_H */
