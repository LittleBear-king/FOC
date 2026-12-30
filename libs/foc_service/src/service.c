#include "foc/service.h"
#include <float.h>
#include <string.h>
_Static_assert(sizeof(float)==4&&FLT_RADIX==2&&FLT_MANT_DIG==24,"IEEE binary32 required");
_Static_assert(FOC_STREAM_V2_HEADER+FOC_STREAM_V2_BATCH_MAX*FOC_STREAM_V2_RECORD<=FOC_PAYLOAD_MAX,"bounded v2 payload");
typedef struct{uint8_t id;const char *name,*unit;} descriptor;
static const descriptor fields[]={{1,"id","A"},{2,"iq","A"},{3,"id_ref","A"},{4,"iq_ref","A"},{5,"theta_primary","rad"},{6,"theta_shadow","rad"}};
static void u32(uint8_t *p,uint32_t n){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(n>>(i*8u));}
static void fp32(uint8_t *p,float f){uint32_t x;memcpy(&x,&f,4);u32(p,x);}
static size_t record(uint8_t *p,const foc_telemetry *t){
    u32(p,t->tick);u32(p+4,t->faults);
    p[8]=(uint8_t)t->state;
    p[9]=(uint8_t)((t->primary.valid?1u:0u)|(t->shadow.valid?2u:0u)|(t->output.enable?4u:0u));
    fp32(p+10,t->measured.d);fp32(p+14,t->measured.q);fp32(p+18,t->reference.d);fp32(p+22,t->reference.q);
    fp32(p+26,t->primary.theta);fp32(p+30,t->shadow.theta);return 34;
}
static void header_v2(uint8_t *p,const foc_service *s,uint8_t count){
    p[0]=(uint8_t)(0x80u|count);u32(p+1,s->session_id);u32(p+5,s->decimation);
}
static size_t record_v2(uint8_t *p,const foc_telemetry *t){
    (void)record(p,t);u32(p+34,t->sample_seq);u32(p+38,t->telemetry_rejected);
    u32(p+42,t->command_epoch);u32(p+46,t->command_seq);
    p[50]=(uint8_t)t->execution;
    p[51]=(uint8_t)((t->sample_valid?1u:0u)|(t->command_seq_valid?2u:0u));return FOC_STREAM_V2_RECORD;
}
void foc_service_init(foc_service *s,foc_spsc *telemetry){*s=(foc_service){.telemetry=telemetry,.schema=FOC_SCHEMA_VERSION};}
bool foc_service_init_v2(foc_service *s,foc_spsc *q,uint32_t session_id,uint32_t decimation){
    if(!s||!q||q->item_size!=sizeof(foc_telemetry)||!session_id||!decimation)return false;
    *s=(foc_service){.telemetry=q,.session_id=session_id,.decimation=decimation,.schema=FOC_SCHEMA_V2};return true;
}
bool foc_service_request(const foc_service *s,const foc_frame *req,foc_frame *out){
    if(!s||!req||!out||req->type!=FOC_RPC||req->size<1)return false;
    uint8_t op=req->data[0];*out=(foc_frame){.type=FOC_REPLY,.seq=req->seq,.size=2,.data={op,0}};
    uint8_t *p=out->data;
    switch(op){
    case FOC_OP_PING:
        if(req->size!=1)break;
        p[2]=FOC_WIRE_VERSION;p[3]=s->schema;out->size=4;return true;
    case FOC_OP_SCHEMA:
        if(req->size!=1)break;
        p[2]=s->schema;p[3]=(uint8_t)(sizeof fields/sizeof fields[0]);p[4]=s->schema==FOC_SCHEMA_V2?FOC_STREAM_V2_RECORD:34;out->size=5;return true;
    case FOC_OP_DESCRIPTOR:
        if(req->size!=2||req->data[1]>=sizeof fields/sizeof fields[0])break;
        {
            descriptor d=fields[req->data[1]];size_t n=strlen(d.name),m=strlen(d.unit);p[2]=d.id;p[3]=1; /* float32 */ p[4]=0; /* read-only */
            p[5]=(uint8_t)n;p[6]=(uint8_t)m;memcpy(p+7,d.name,n);memcpy(p+7+n,d.unit,m);out->size=(uint16_t)(7+n+m);return true;
        }
    case FOC_OP_SNAPSHOT:
        if(req->size!=1)break;
        if(!s->have_last){p[1]=2;return true;}
        if(s->schema==FOC_SCHEMA_V2){
            header_v2(p+2,s,1);out->size=(uint16_t)(2+FOC_STREAM_V2_HEADER+record_v2(p+2+FOC_STREAM_V2_HEADER,&s->last));
        }else out->size=(uint16_t)(2+record(p+2,&s->last));
        return true;
    case FOC_OP_HEALTH:
        if(req->size!=1||s->schema!=FOC_SCHEMA_V2||!s->telemetry)break;
        u32(p+2,s->session_id);u32(p+6,s->decimation);
        u32(p+10,foc_spsc_rejected(s->telemetry));p[14]=s->have_last?1u:0u;
        u32(p+15,s->last.sample_seq);u32(p+19,s->last.tick);out->size=23;return true;
    default:break;
    }
    p[1]=1;return true;
}
bool foc_service_stream(foc_service *s,foc_frame *out){
    /* 1 + 6*34 = 205 bytes, bounded by payload cap. */
    if(!s||!out||!s->telemetry||s->telemetry->item_size!=sizeof(foc_telemetry))return false;
    bool v2=s->schema==FOC_SCHEMA_V2;
    *out=(foc_frame){.type=FOC_STREAM,.seq=s->stream_sequence,.size=v2?FOC_STREAM_V2_HEADER:1};
    foc_telemetry t;uint8_t count=0,limit=v2?FOC_STREAM_V2_BATCH_MAX:FOC_STREAM_BATCH_MAX;
    while(count<limit&&foc_spsc_pop(s->telemetry,&t)){
        s->have_last=true;s->last=t;
        size_t n=v2?record_v2(out->data+out->size,&t):record(out->data+out->size,&t);
        out->size=(uint16_t)(out->size+n);count++;
    }
    if(!count)return false;
    if(v2)header_v2(out->data,s,count);else out->data[0]=count;
    s->stream_sequence++;return true;
}
