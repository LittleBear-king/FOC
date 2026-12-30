#include "foc/service.h"
#include <float.h>
#include <string.h>
_Static_assert(sizeof(float)==4&&FLT_RADIX==2&&FLT_MANT_DIG==24,"IEEE binary32 required");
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
void foc_service_init(foc_service *s,foc_spsc *telemetry){*s=(foc_service){.telemetry=telemetry};}
bool foc_service_request(const foc_service *s,const foc_frame *req,foc_frame *out){
    if(!s||!req||!out||req->type!=FOC_RPC||req->size<1)return false;
    uint8_t op=req->data[0];*out=(foc_frame){.type=FOC_REPLY,.seq=req->seq,.size=2,.data={op,0}};
    uint8_t *p=out->data;
    switch(op){
    case FOC_OP_PING:
        if(req->size!=1)break;
        p[2]=FOC_WIRE_VERSION;p[3]=FOC_SCHEMA_VERSION;out->size=4;return true;
    case FOC_OP_SCHEMA:
        if(req->size!=1)break;
        p[2]=FOC_SCHEMA_VERSION;p[3]=(uint8_t)(sizeof fields/sizeof fields[0]);p[4]=34;out->size=5;return true;
    case FOC_OP_DESCRIPTOR:
        if(req->size!=2||req->data[1]>=sizeof fields/sizeof fields[0])break;
        {
            descriptor d=fields[req->data[1]];size_t n=strlen(d.name),m=strlen(d.unit);p[2]=d.id;p[3]=1; /* float32 */ p[4]=0; /* read-only */
            p[5]=(uint8_t)n;p[6]=(uint8_t)m;memcpy(p+7,d.name,n);memcpy(p+7+n,d.unit,m);out->size=(uint16_t)(7+n+m);return true;
        }
    case FOC_OP_SNAPSHOT:
        if(req->size!=1)break;
        if(!s->have_last){p[1]=2;return true;}
        out->size=(uint16_t)(2+record(p+2,&s->last));return true;
    default:break;
    }
    p[1]=1;return true;
}
bool foc_service_stream(foc_service *s,foc_frame *out){
    /* 1 + 6*34 = 205 bytes, bounded by payload cap. */
    if(!s||!out||!s->telemetry||s->telemetry->item_size!=sizeof(foc_telemetry))return false;
    *out=(foc_frame){.type=FOC_STREAM,.seq=s->stream_sequence,.size=1};
    foc_telemetry t;
    /* Use six records: 1+6*34=205; leave schema upgrade headroom. */
    while(out->data[0]<FOC_STREAM_BATCH_MAX&&foc_spsc_pop(s->telemetry,&t)){
        s->have_last=true;s->last=t;
        out->size=(uint16_t)(out->size+record(out->data+out->size,&t));out->data[0]++;
    }
    if(!out->data[0])return false;
    s->stream_sequence++;return true;
}
