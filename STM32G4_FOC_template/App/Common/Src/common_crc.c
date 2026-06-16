/**
 * @file    common_crc.c
 * @brief   CRC-32 软件实现，用于 NVM 参数块和通信数据完整性校验。
 *
 * 关键函数:
 * - common_crc32(): 按 Ethernet/PKZIP 反射多项式 0xEDB88320 计算 CRC。
 *
 * 校验向量: common_crc32("123456789", 9) == 0xCBF43926。
 */
#include "common_crc.h"

uint32_t common_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;

    for (i = 0U; i < len; ++i)
    {
        int bit;
        crc ^= (uint32_t)data[i];

        for (bit = 0; bit < 8; ++bit)
        {
            if (crc & 1UL)
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            else
                crc = (crc >> 1U);
        }
    }

    return crc ^ 0xFFFFFFFFUL;
}
