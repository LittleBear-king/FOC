#include <Drivers/STM32/stm32_nvm.h>

#include <stddef.h>

int NVM_init(void)
{
    return 0;
}

int NVM_erase(void)
{
    return 0;
}

size_t NVM_get_max_read_length(void)
{
    return 0;
}

size_t NVM_get_max_write_length(void)
{
    return 0;
}

int NVM_read(size_t offset, uint8_t *data, size_t length)
{
    (void)offset;
    (void)data;
    (void)length;
    return -1;
}

int NVM_start_write(size_t length)
{
    (void)length;
    return -1;
}

int NVM_write(size_t offset, uint8_t *data, size_t length)
{
    (void)offset;
    (void)data;
    (void)length;
    return -1;
}

int NVM_commit(void)
{
    return -1;
}

void NVM_demo(void)
{
}
