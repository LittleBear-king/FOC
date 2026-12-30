#ifndef FOC_SERVICE_H
#define FOC_SERVICE_H
#include "foc/axis.h"
#include "foc/protocol.h"
#define FOC_SCHEMA_VERSION 1u
#define FOC_STREAM_BATCH_MAX 6u
#define FOC_SCHEMA_V2 2u
#define FOC_STREAM_V2_BATCH_MAX 4u
#define FOC_STREAM_V2_RECORD 52u
#define FOC_STREAM_V2_HEADER 9u
enum {FOC_OP_PING=1,FOC_OP_SCHEMA=2,FOC_OP_DESCRIPTOR=3,FOC_OP_SNAPSHOT=4,FOC_OP_HEALTH=5};
typedef struct {
    foc_spsc *telemetry;foc_telemetry last;bool have_last;
    uint32_t stream_sequence,session_id,decimation;
    uint8_t schema;
} foc_service;
void foc_service_init(foc_service *s,foc_spsc *telemetry);
/* Explicit opt-in: nonzero platform-assigned boot/session identity, never reuse
 * across boots. The caller owns the actual session source. */
bool foc_service_init_v2(foc_service *s,foc_spsc *telemetry,uint32_t session_id,uint32_t decimation);
bool foc_service_request(const foc_service *s,const foc_frame *req,foc_frame *reply);
/* Called only in low-priority transport thread. Consumes at most 6 records. */
bool foc_service_stream(foc_service *s,foc_frame *frame);
#endif
