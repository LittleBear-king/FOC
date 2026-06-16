/**
 * @file    foc_nvm.c
 * @brief   NVM parameter storage — dual active pages + factory page.
 *
 * 关键函数:
 * - foc_nvm_load(): 扫描双 active 页，按 CRC 和 sequence 选择最新参数。
 * - foc_nvm_save(): 写入 inactive 页并提交新的 sequence。
 * - foc_nvm_restore_factory(): 从独立 factory 页恢复出厂参数。
 */
#include "foc_nvm.h"
#include "common_crc.h"
#include <string.h>

/* ── internal state ─────────────────────────────────────────────── */

static foc_nvm_port_t g_nvm_port;
static bool            g_initialised;

/* ── helpers ────────────────────────────────────────────────────── */

static uint32_t page0_addr(void) { return g_nvm_port.start_addr; }
static uint32_t page1_addr(void)
{
    return g_nvm_port.start_addr + g_nvm_port.page_size;
}

static uint32_t factory_addr(void)
{
    return g_nvm_port.start_addr + (2U * g_nvm_port.page_size);
}

/* ── init ───────────────────────────────────────────────────────── */

void foc_nvm_init(const foc_nvm_port_t *port)
{
    (void)memset(&g_nvm_port, 0, sizeof(g_nvm_port));
    g_initialised = false;

    if (port == NULL ||
        port->unlock == NULL ||
        port->lock == NULL ||
        port->erase_page == NULL ||
        port->write_word == NULL ||
        port->read == NULL ||
        port->page_size < (FOC_NVM_HEADER_SIZE + sizeof(foc_motor_config_t)) ||
        port->total_size < (3U * port->page_size))
    {
        return;
    }

    g_nvm_port = *port;
    g_initialised = true;
}

/* ── low-level helpers ──────────────────────────────────────────── */

static bool nvm_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (!g_initialised || buf == NULL)
        return false;
    return g_nvm_port.read(g_nvm_port.user_data, addr, buf, len);
}

static bool nvm_erase_page(uint32_t addr)
{
    if (!g_nvm_port.unlock(g_nvm_port.user_data)) return false;
    bool ok = g_nvm_port.erase_page(g_nvm_port.user_data, addr);
    g_nvm_port.lock(g_nvm_port.user_data);
    return ok;
}

static bool nvm_write_words(uint32_t addr, const uint32_t *words, uint32_t count)
{
    uint32_t i;
    if (!g_nvm_port.unlock(g_nvm_port.user_data)) return false;

    for (i = 0U; i < count; ++i)
    {
        if (!g_nvm_port.write_word(g_nvm_port.user_data,
                                    addr + i * 4U, words[i]))
        {
            g_nvm_port.lock(g_nvm_port.user_data);
            return false;
        }
    }

    g_nvm_port.lock(g_nvm_port.user_data);
    return true;
}

static bool nvm_write_bytes_padded(uint32_t addr, const uint8_t *bytes, uint32_t len)
{
    uint32_t word;
    uint32_t offset = 0U;

    if (bytes == NULL)
        return false;

    if (!g_nvm_port.unlock(g_nvm_port.user_data)) return false;

    while (offset < len)
    {
        uint32_t remaining = len - offset;
        word = 0xFFFFFFFFUL;

        if (remaining > 0U) word = (word & 0xFFFFFF00UL) | bytes[offset + 0U];
        if (remaining > 1U) word = (word & 0xFFFF00FFUL) | ((uint32_t)bytes[offset + 1U] << 8U);
        if (remaining > 2U) word = (word & 0xFF00FFFFUL) | ((uint32_t)bytes[offset + 2U] << 16U);
        if (remaining > 3U) word = (word & 0x00FFFFFFUL) | ((uint32_t)bytes[offset + 3U] << 24U);

        if (!g_nvm_port.write_word(g_nvm_port.user_data, addr + offset, word))
        {
            g_nvm_port.lock(g_nvm_port.user_data);
            return false;
        }

        offset += 4U;
    }

    g_nvm_port.lock(g_nvm_port.user_data);
    return true;
}

/* ── page scanning ──────────────────────────────────────────────── */

/**
 * @brief Read header from a page, validate magic and CRC.
 *
 * @param page_addr  Start address of the page.
 * @param header_out Filled on success.
 * @param data_out   If non-NULL and header valid, config data is read here.
 * @return true      Header valid and CRC matches.
 */
static bool nvm_read_page(uint32_t page_addr,
                          foc_nvm_header_t *header_out,
                          foc_motor_config_t *data_out)
{
    uint8_t header_buf[FOC_NVM_HEADER_SIZE];
    uint32_t computed_crc;

    if (!nvm_read(page_addr, header_buf, FOC_NVM_HEADER_SIZE))
        return false;

    /* parse header — 5 × uint32_t little-endian */
    #define LE32(b, off) ((uint32_t)(b)[off] | ((uint32_t)(b)[(off)+1] << 8U) \
                        | ((uint32_t)(b)[(off)+2] << 16U) | ((uint32_t)(b)[(off)+3] << 24U))
    header_out->magic     = LE32(header_buf, 0U);
    header_out->version   = LE32(header_buf, 4U);
    header_out->data_size = LE32(header_buf, 8U);
    header_out->crc32     = LE32(header_buf, 12U);
    header_out->sequence  = LE32(header_buf, 16U);
    #undef LE32

    /* validate magic */
    if (header_out->magic != FOC_NVM_MAGIC)
        return false;

    /* validate data size (must fit within our struct and the page) */
    if (header_out->data_size > sizeof(foc_motor_config_t))
        return false;

    if (header_out->data_size == 0U)
        return false;

    {
        foc_motor_config_t scratch;
        uint8_t *raw = (uint8_t *)&scratch;
        uint32_t data_addr = page_addr + FOC_NVM_HEADER_SIZE;

        (void)memset(&scratch, 0, sizeof(scratch));

        if (!nvm_read(data_addr, raw, header_out->data_size))
            return false;

        computed_crc = common_crc32(raw, header_out->data_size);
        if (computed_crc != header_out->crc32)
            return false;

        if (data_out != NULL)
            *data_out = scratch;
    }

    return true;
}

static bool nvm_write_page(uint32_t page_addr,
                           const foc_motor_config_t *config,
                           uint32_t sequence)
{
    uint32_t header_words[5];
    uint32_t config_size = sizeof(foc_motor_config_t);
    uint32_t crc;

    crc = common_crc32((const uint8_t *)config, config_size);

    header_words[0] = FOC_NVM_MAGIC;
    header_words[1] = FOC_NVM_VERSION_CURRENT;
    header_words[2] = config_size;
    header_words[3] = crc;
    header_words[4] = sequence;

    if (!nvm_erase_page(page_addr))
        return false;

    if (!nvm_write_words(page_addr, header_words, 5U))
        return false;

    if (!nvm_write_bytes_padded(page_addr + FOC_NVM_HEADER_SIZE,
                                (const uint8_t *)config,
                                config_size))
        return false;

    {
        foc_nvm_header_t verify_hdr;
        foc_motor_config_t verify_cfg;
        if (!nvm_read_page(page_addr, &verify_hdr, &verify_cfg))
            return false;
        if (verify_hdr.sequence != sequence)
            return false;
        if (memcmp(&verify_cfg, config, config_size) != 0)
            return false;
    }

    return true;
}

/* ── version migration ──────────────────────────────────────────── */

/**
 * @brief Migrate config data from older versions to current.
 *
 * When the config struct changes between firmware versions, this function
 * patches loaded data to the current layout.  Add migration steps for
 * each version increment.
 *
 * @param config  Loaded config (possibly old version).
 * @param version The version it was stored with.
 */
static bool nvm_migrate(foc_motor_config_t *config, uint32_t version)
{
    (void)config;

    /* Forward-version protection: refuse to load data from a newer firmware. */
    if (version > FOC_NVM_VERSION_CURRENT)
        return false;

    /* No migrations needed yet — V1 is the initial layout.
     *
     * When V2 adds a field, add migration here:
     *
     *   if (version < 2U)
     *   {
     *       config->new_field = DEFAULT_VALUE;
     *   }
     */

    return true;
}

/* ── public: load ───────────────────────────────────────────────── */

bool foc_nvm_load(foc_motor_config_t *config)
{
    foc_nvm_header_t hdr0, hdr1;
    bool valid0, valid1;
    uint32_t best_page;

    if (!g_initialised || config == NULL)
        return false;

    valid0 = nvm_read_page(page0_addr(), &hdr0, NULL);
    valid1 = nvm_read_page(page1_addr(), &hdr1, NULL);

    if (!valid0 && !valid1)
        return false;

    /* pick the best page: highest commit sequence among valid active pages */
    if (valid0 && valid1)
        best_page = (hdr1.sequence >= hdr0.sequence) ? page1_addr() : page0_addr();
    else if (valid0)
        best_page = page0_addr();
    else
        best_page = page1_addr();

    /* read the winning page into config */
    foc_nvm_header_t best_hdr;
    if (!nvm_read_page(best_page, &best_hdr, config))
        return false;

    /* migrate if needed */
    if (!nvm_migrate(config, best_hdr.version))
        return false;

    return true;
}

/* ── public: save ───────────────────────────────────────────────── */

bool foc_nvm_save(const foc_motor_config_t *config)
{
    foc_nvm_header_t hdr0, hdr1;
    bool valid0, valid1;
    uint32_t target_page;
    uint32_t next_sequence;

    if (!g_initialised || config == NULL)
        return false;

    /* determine which page to write to (the inactive one) */
    valid0 = nvm_read_page(page0_addr(), &hdr0, NULL);
    valid1 = nvm_read_page(page1_addr(), &hdr1, NULL);

    if (valid0 && valid1)
    {
        target_page = (hdr1.sequence >= hdr0.sequence) ? page0_addr() : page1_addr();
        next_sequence = (hdr1.sequence >= hdr0.sequence ? hdr1.sequence : hdr0.sequence) + 1U;
    }
    else if (valid0)
    {
        target_page = page1_addr();
        next_sequence = hdr0.sequence + 1U;
    }
    else if (valid1)
    {
        target_page = page0_addr();
        next_sequence = hdr1.sequence + 1U;
    }
    else
    {
        target_page = page0_addr(); /* both invalid → start with page 0 */
        next_sequence = 1U;
    }

    return nvm_write_page(target_page, config, next_sequence);
}

/* ── public: factory ────────────────────────────────────────────── */

bool foc_nvm_write_factory(const foc_motor_config_t *config)
{
    if (!g_initialised || config == NULL)
        return false;

    return nvm_write_page(factory_addr(), config, 0U);
}

bool foc_nvm_restore_factory(foc_motor_config_t *config)
{
    uint32_t config_size = sizeof(foc_motor_config_t);
    foc_nvm_header_t factory_hdr;

    if (!g_initialised || config == NULL)
        return false;

    if (!nvm_read_page(factory_addr(), &factory_hdr, config))
        return false;

    if (!nvm_migrate(config, factory_hdr.version))
        return false;

    /* validate: factory data should be non-zero (additional sanity) */
    {
        const uint8_t *bytes = (const uint8_t *)config;
        uint32_t i;
        bool all_zero = true;
        for (i = 0U; i < config_size; ++i)
        {
            if (bytes[i] != 0U) { all_zero = false; break; }
        }
        if (all_zero) return false; /* never programmed */
    }

    /* restore factory as the active configuration */
    return foc_nvm_save(config);
}

bool foc_nvm_erase_all(void)
{
    if (!g_initialised)
        return false;

    if (!nvm_erase_page(page0_addr()))
        return false;

    if (!nvm_erase_page(page1_addr()))
        return false;

    if (!nvm_erase_page(factory_addr()))
        return false;

    return true;
}
