#ifndef FOC_PROTOCOL_H
#define FOC_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define FOC_WIRE_VERSION 1u
#define FOC_PAYLOAD_MAX 240u
#define FOC_RAW_MAX (8u+FOC_PAYLOAD_MAX+2u)
#define FOC_FRAME_MAX (FOC_RAW_MAX+FOC_RAW_MAX/254u+2u)
typedef enum { FOC_RPC=1, FOC_STREAM=2, FOC_REPLY=3, FOC_EVENT=4 } foc_wire_type;
typedef struct {uint8_t type;uint32_t seq;uint16_t size;uint8_t data[FOC_PAYLOAD_MAX];} foc_frame;
typedef struct {
    uint8_t bytes[FOC_FRAME_MAX];size_t used;
    bool discard;uint32_t bad_frames,good_frames;
} foc_parser;
uint16_t foc_crc16(const uint8_t *p,size_t n);
bool foc_cobs_encode(const uint8_t *src,size_t n,uint8_t *dst,size_t cap,size_t *written);
bool foc_cobs_decode(const uint8_t *src,size_t n,uint8_t *dst,size_t cap,size_t *written);
bool foc_frame_encode(const foc_frame *f,uint8_t *out,size_t cap,size_t *written);
bool foc_frame_decode(const uint8_t *encoded,size_t n,foc_frame *out);
/* Feed exactly one byte; true only when a valid, CRC-checked frame is returned. */
bool foc_parser_feed(foc_parser *p,uint8_t byte,foc_frame *out);
#endif
