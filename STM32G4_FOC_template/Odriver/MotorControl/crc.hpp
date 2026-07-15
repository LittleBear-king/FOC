#ifndef ODRIVE_CRC_HPP
#define ODRIVE_CRC_HPP

#include <cstddef>
#include <cstdint>
#include <climits>

template<typename T, unsigned POLYNOMIAL>
static T calc_crc(T remainder, uint8_t value) {
    constexpr T bit_width = CHAR_BIT * sizeof(T);
    constexpr T top_bit = static_cast<T>(1) << (bit_width - 1);

    remainder ^= static_cast<T>(value) << (bit_width - 8);
    for (uint8_t bit = 8; bit; --bit) {
        remainder = (remainder & top_bit)
                ? static_cast<T>((remainder << 1) ^ POLYNOMIAL)
                : static_cast<T>(remainder << 1);
    }
    return remainder;
}

template<typename T, unsigned POLYNOMIAL>
static T calc_crc(T remainder, const uint8_t* buffer, size_t length) {
    while (length--) {
        remainder = calc_crc<T, POLYNOMIAL>(remainder, *buffer++);
    }
    return remainder;
}

template<unsigned POLYNOMIAL>
static uint16_t calc_crc16(uint16_t remainder, const uint8_t* buffer, size_t length) {
    return calc_crc<uint16_t, POLYNOMIAL>(remainder, buffer, length);
}

#endif
