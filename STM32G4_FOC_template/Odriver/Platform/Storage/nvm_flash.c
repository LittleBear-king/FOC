#include <Drivers/STM32/stm32_nvm.h>

#include <Platform/product_config.h>

#include <stm32g4xx_hal.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define NVM_FLASH_TOTAL_SIZE_BYTES ODRIVE_G4_FLASH_TOTAL_SIZE_BYTES
#define NVM_RESERVED_SIZE_BYTES    ODRIVE_G4_NVM_RESERVED_SIZE_BYTES
#define NVM_SLOT_COUNT             ODRIVE_G4_NVM_SLOT_COUNT
#define NVM_SLOT_SIZE_BYTES        (NVM_RESERVED_SIZE_BYTES / NVM_SLOT_COUNT)
#define NVM_HEADER_SIZE_BYTES      32UL
#define NVM_PAYLOAD_SIZE_BYTES     (NVM_SLOT_SIZE_BYTES - NVM_HEADER_SIZE_BYTES)
#define NVM_BASE_ADDR              (FLASH_BASE + NVM_FLASH_TOTAL_SIZE_BYTES - NVM_RESERVED_SIZE_BYTES)
#define NVM_SLOT0_ADDR             (NVM_BASE_ADDR)
#define NVM_SLOT1_ADDR             (NVM_BASE_ADDR + NVM_SLOT_SIZE_BYTES)
#define NVM_MAGIC_ADDR_OFFSET      24UL
#define NVM_MAGIC                  UINT64_C(0x4f4452565f47344e)
#define NVM_FORMAT_VERSION         ODRIVE_G4_NVM_FORMAT_VERSION

_Static_assert(NVM_SLOT_COUNT == 2UL, "G4 NVM currently expects exactly two slots.");
_Static_assert((NVM_RESERVED_SIZE_BYTES % NVM_SLOT_COUNT) == 0UL, "NVM slots must divide reserved Flash evenly.");
_Static_assert((NVM_SLOT_SIZE_BYTES % FLASH_PAGE_SIZE) == 0UL, "Each NVM slot must contain whole Flash pages.");
_Static_assert((NVM_HEADER_SIZE_BYTES % 8UL) == 0UL, "NVM header must be doubleword aligned.");

/*
 * Layout:
 *   0x08000000 .. 0x0801BFFF: firmware image, enforced by linker FLASH=112K
 *   0x0801C000 .. 0x0801DFFF: NVM slot 0
 *   0x0801E000 .. 0x0801FFFF: NVM slot 1
 *
 * A slot only becomes valid after the magic doubleword is programmed. This
 * makes interrupted writes fall back to the previous valid slot.
 */

typedef struct {
    uint32_t version;
    uint32_t sequence;
    uint32_t length;
    uint32_t reserved0;
    uint64_t reserved1;
    uint64_t magic;
} nvm_slot_header_t;

_Static_assert(NVM_HEADER_SIZE_BYTES == sizeof(nvm_slot_header_t), "NVM header size mismatch.");
_Static_assert(NVM_MAGIC_ADDR_OFFSET == offsetof(nvm_slot_header_t, magic), "NVM magic offset must match slot header.");

typedef struct {
    uint32_t base_addr;
    nvm_slot_header_t header;
    bool valid;
} nvm_slot_state_t;

static nvm_slot_state_t active_slot_;
static bool initialized_;

static bool write_open_;
static uint32_t write_base_addr_;
static uint32_t write_sequence_;
static size_t write_length_;
static size_t write_offset_;
static size_t programmed_payload_bytes_;
static uint8_t pending_dw_[8];
static size_t pending_dw_count_;

static bool nvm_layout_is_valid(void)
{
    const uint32_t flash_end_addr = FLASH_BASE + FLASH_SIZE;
    const uint32_t nvm_end_addr = NVM_BASE_ADDR + NVM_RESERVED_SIZE_BYTES;

    return FLASH_SIZE >= NVM_FLASH_TOTAL_SIZE_BYTES &&
           NVM_BASE_ADDR >= FLASH_BASE &&
           nvm_end_addr <= flash_end_addr &&
           NVM_SLOT0_ADDR >= NVM_BASE_ADDR &&
           NVM_SLOT1_ADDR >= NVM_SLOT0_ADDR &&
           (NVM_SLOT1_ADDR + NVM_SLOT_SIZE_BYTES) == nvm_end_addr;
}

static uint64_t load_u64(const void *ptr)
{
    uint64_t value;
    memcpy(&value, ptr, sizeof(value));
    return value;
}

static uint64_t pack_u32_pair(uint32_t low, uint32_t high)
{
    return ((uint64_t)high << 32) | low;
}

static void reset_pending_dw(void)
{
    memset(pending_dw_, 0xff, sizeof(pending_dw_));
    pending_dw_count_ = 0;
}

static uint32_t slot_addr(size_t index)
{
    return (index == 0U) ? NVM_SLOT0_ADDR : NVM_SLOT1_ADDR;
}

static uint32_t flash_page_from_addr(uint32_t addr)
{
    return (addr - FLASH_BASE) / FLASH_PAGE_SIZE;
}

static void flash_clear_errors(void)
{
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS | FLASH_FLAG_EOP);
}

static int flash_program_doubleword(uint32_t addr, uint64_t value)
{
    if ((addr & 7UL) != 0UL) {
        return -1;
    }

    if (value == UINT64_MAX) {
        return 0;
    }

    flash_clear_errors();
    return (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, value) == HAL_OK) ? 0 : -1;
}

static int erase_slot(uint32_t base_addr)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0U;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = flash_page_from_addr(base_addr);
    erase.NbPages = NVM_SLOT_SIZE_BYTES / FLASH_PAGE_SIZE;

    flash_clear_errors();
    return (HAL_FLASHEx_Erase(&erase, &page_error) == HAL_OK) ? 0 : -1;
}

static void read_slot_header(uint32_t base_addr, nvm_slot_header_t *header)
{
    memcpy(header, (const void *)base_addr, sizeof(*header));
}

static nvm_slot_state_t inspect_slot(size_t index)
{
    nvm_slot_state_t state = {0};

    state.base_addr = slot_addr(index);
    read_slot_header(state.base_addr, &state.header);
    state.valid =
        state.header.magic == NVM_MAGIC &&
        state.header.version == NVM_FORMAT_VERSION &&
        state.header.length <= NVM_PAYLOAD_SIZE_BYTES;

    return state;
}

static void select_active_slot(void)
{
    nvm_slot_state_t slot0 = inspect_slot(0U);
    nvm_slot_state_t slot1 = inspect_slot(1U);

    if (slot0.valid && slot1.valid) {
        active_slot_ = (slot1.header.sequence > slot0.header.sequence) ? slot1 : slot0;
    } else if (slot0.valid) {
        active_slot_ = slot0;
    } else if (slot1.valid) {
        active_slot_ = slot1;
    } else {
        memset(&active_slot_, 0, sizeof(active_slot_));
    }
}

static uint32_t next_write_slot_addr(void)
{
    if (active_slot_.valid && active_slot_.base_addr == NVM_SLOT0_ADDR) {
        return NVM_SLOT1_ADDR;
    }

    return NVM_SLOT0_ADDR;
}

static int program_pending_payload(void)
{
    uint32_t addr = write_base_addr_ + NVM_HEADER_SIZE_BYTES + programmed_payload_bytes_;
    uint64_t value = load_u64(pending_dw_);

    if ((programmed_payload_bytes_ + sizeof(pending_dw_)) > NVM_PAYLOAD_SIZE_BYTES) {
        return -1;
    }

    if (flash_program_doubleword(addr, value) != 0) {
        return -1;
    }

    programmed_payload_bytes_ += sizeof(pending_dw_);
    reset_pending_dw();
    return 0;
}

int NVM_init(void)
{
    if (!nvm_layout_is_valid()) {
        memset(&active_slot_, 0, sizeof(active_slot_));
        write_open_ = false;
        initialized_ = false;
        return -1;
    }

    select_active_slot();
    write_open_ = false;
    initialized_ = true;
    return 0;
}

int NVM_erase(void)
{
    int result = 0;

    if (!nvm_layout_is_valid()) {
        return -1;
    }

    HAL_FLASH_Unlock();
    result |= erase_slot(NVM_SLOT0_ADDR);
    result |= erase_slot(NVM_SLOT1_ADDR);
    HAL_FLASH_Lock();

    memset(&active_slot_, 0, sizeof(active_slot_));
    write_open_ = false;
    initialized_ = true;

    return (result == 0) ? 0 : -1;
}

size_t NVM_get_max_read_length(void)
{
    if (!initialized_) {
        (void)NVM_init();
    }

    return active_slot_.valid ? active_slot_.header.length : 0U;
}

size_t NVM_get_max_write_length(void)
{
    if (!nvm_layout_is_valid()) {
        return 0U;
    }

    return NVM_PAYLOAD_SIZE_BYTES;
}

int NVM_read(size_t offset, uint8_t *data, size_t length)
{
    if (!initialized_ && NVM_init() != 0) {
        return -1;
    }

    if (!active_slot_.valid || data == NULL) {
        return -1;
    }

    if (offset > active_slot_.header.length || length > (active_slot_.header.length - offset)) {
        return -1;
    }

    memcpy(data, (const void *)(active_slot_.base_addr + NVM_HEADER_SIZE_BYTES + offset), length);
    return 0;
}

int NVM_start_write(size_t length)
{
    uint32_t sequence = active_slot_.valid ? (active_slot_.header.sequence + 1U) : 1U;
    uint32_t target_addr;

    if (!initialized_ && NVM_init() != 0) {
        return -1;
    }

    if (length > NVM_PAYLOAD_SIZE_BYTES) {
        return -1;
    }

    if (sequence == 0U) {
        sequence = 1U;
    }

    target_addr = next_write_slot_addr();

    HAL_FLASH_Unlock();

    if (erase_slot(target_addr) != 0 ||
        flash_program_doubleword(target_addr + 0U, pack_u32_pair(NVM_FORMAT_VERSION, sequence)) != 0 ||
        flash_program_doubleword(target_addr + 8U, pack_u32_pair((uint32_t)length, UINT32_MAX)) != 0) {
        HAL_FLASH_Lock();
        write_open_ = false;
        return -1;
    }

    write_open_ = true;
    write_base_addr_ = target_addr;
    write_sequence_ = sequence;
    write_length_ = length;
    write_offset_ = 0U;
    programmed_payload_bytes_ = 0U;
    reset_pending_dw();

    return 0;
}

int NVM_write(size_t offset, uint8_t *data, size_t length)
{
    if (!write_open_ || offset != write_offset_) {
        return -1;
    }

    if (length > 0U && data == NULL) {
        return -1;
    }

    if (offset > write_length_ || length > (write_length_ - offset)) {
        return -1;
    }

    for (size_t i = 0U; i < length; ++i) {
        pending_dw_[pending_dw_count_++] = data[i];
        ++write_offset_;

        if (pending_dw_count_ == sizeof(pending_dw_)) {
            if (program_pending_payload() != 0) {
                HAL_FLASH_Lock();
                write_open_ = false;
                return -1;
            }
        }
    }

    return 0;
}

int NVM_commit(void)
{
    nvm_slot_state_t new_slot;

    if (!write_open_ || write_offset_ != write_length_) {
        HAL_FLASH_Lock();
        write_open_ = false;
        return -1;
    }

    if (pending_dw_count_ > 0U && program_pending_payload() != 0) {
        HAL_FLASH_Lock();
        write_open_ = false;
        return -1;
    }

    if (flash_program_doubleword(write_base_addr_ + NVM_MAGIC_ADDR_OFFSET, NVM_MAGIC) != 0) {
        HAL_FLASH_Lock();
        write_open_ = false;
        return -1;
    }

    HAL_FLASH_Lock();
    write_open_ = false;

    new_slot = inspect_slot(write_base_addr_ == NVM_SLOT0_ADDR ? 0U : 1U);
    if (!new_slot.valid || new_slot.header.sequence != write_sequence_) {
        select_active_slot();
        return -1;
    }

    active_slot_ = new_slot;
    return 0;
}

void NVM_demo(void)
{
}


