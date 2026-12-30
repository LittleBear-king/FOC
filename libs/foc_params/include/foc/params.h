#ifndef FOC_PARAMS_H
#define FOC_PARAMS_H
#include "foc/ops.h"
#include <stddef.h>
#include <stdint.h>

#define FOC_PARAM_SCHEMA 1u
#define FOC_PARAM_RECORD_SIZE 48u

typedef struct {uint32_t profile_id,revision;foc_motor motor;} foc_param_record;
typedef struct {foc_param_record active;foc_motor minimum,maximum;} foc_param_bank;
typedef enum {
    FOC_PARAM_OK,FOC_PARAM_INVALID,FOC_PARAM_NOT_DISABLED,FOC_PARAM_STALE,
    FOC_PARAM_PROFILE,FOC_PARAM_RANGE
} foc_param_status;

/* Canonical LE integer/binary32 layout, CRC-32/ISO-HDLC; no struct padding.
 * CRC detects corruption; it is not authentication. No writes on rejection. */
uint32_t foc_param_crc32(const uint8_t *data,size_t n);
bool foc_param_encode(const foc_param_record *record,uint8_t *out,size_t n);
bool foc_param_decode(const uint8_t *bytes,size_t n,foc_param_record *out);

/* Exclusive maintenance owner only, outside control ISR. Each bound must come
 * from a trusted, separately qualified board/motor profile. No live mutation
 * of controller/observer/axis. Re-initialize all consumers after committing;
 * no Flash storage, authorization, or actual power-state proof here. */
bool foc_param_bank_init(foc_param_bank *bank,const foc_param_record *initial,
                         const foc_motor *minimum,const foc_motor *maximum);
foc_param_status foc_param_bank_commit(foc_param_bank *bank,const uint8_t *bytes,
    size_t n,uint32_t expected_revision,bool outputs_disabled);
#endif
