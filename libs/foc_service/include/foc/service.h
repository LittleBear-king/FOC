#ifndef FOC_SERVICE_H
#define FOC_SERVICE_H
#include "foc/axis.h"
#include "foc/protocol.h"
#define FOC_SCHEMA_VERSION 1u
#define FOC_STREAM_BATCH_MAX 6u
enum {FOC_OP_PING=1,FOC_OP_SCHEMA=2,FOC_OP_DESCRIPTOR=3,FOC_OP_SNAPSHOT=4};
typedef struct {
    foc_spsc *telemetry;foc_telemetry last;bool have_last;
    uint32_t stream_sequence;
} foc_service;
void foc_service_init(foc_service *s,foc_spsc *telemetry);
bool foc_service_request(const foc_service *s,const foc_frame *req,foc_frame *reply);
/* Called only in low-priority transport thread. Consumes at most 6 records. */
bool foc_service_stream(foc_service *s,foc_frame *frame);
#endif
