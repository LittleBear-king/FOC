/**
 * @file    common_crc.h
 * @brief   CRC-32 (Ethernet / PKZIP polynomial) — software implementation.
 *
 * 关键函数:
 * - common_crc32(): 对任意字节缓冲区计算标准 CRC-32 校验值。
 */
#ifndef COMMON_CRC_H
#define COMMON_CRC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Compute CRC-32 over a byte buffer.
 *
 * Polynomial: 0xEDB88320 (reflected 0x04C11DB7).
 * Initial value: 0xFFFFFFFF.
 *
 * @param data   Input bytes.
 * @param len    Number of bytes.
 * @return       32-bit CRC.
 */
uint32_t common_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* COMMON_CRC_H */
