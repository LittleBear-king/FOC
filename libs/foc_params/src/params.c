#include "foc/params.h"
#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float)==4&&FLT_RADIX==2&&FLT_MANT_DIG==24&&FLT_MAX_EXP==128,
    "wire profile requires IEEE-754 binary32");
enum {PAYLOAD_SIZE=36, CRC_OFFSET=44};
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static uint16_t get16(const uint8_t *p){return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));}
static void put32(uint8_t *p,uint32_t v){
    for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(v>>(8u*i));
}
static uint32_t get32(const uint8_t *p){
    uint32_t v=0;for(unsigned i=0;i<4;i++)v|=(uint32_t)p[i]<<(8u*i);return v;
}
static void putf(uint8_t *p,float f){uint32_t bits;memcpy(&bits,&f,4);put32(p,bits);}
static float getf(const uint8_t *p){uint32_t bits=get32(p);float f;memcpy(&f,&bits,4);return f;}
uint32_t foc_param_crc32(const uint8_t *p,size_t n){
    uint32_t crc=UINT32_MAX;
    for(size_t i=0;i<n;i++){
        crc^=p[i];for(unsigned j=0;j<8;j++)
            crc=(crc>>1)^(0xedb88320u&(0u-(crc&1u)));
    }
    return ~crc;
}
static bool pos(float f){return isfinite(f)&&f>0;}
static bool motor_ok(foc_motor m){
    return pos(m.rs)&&pos(m.ld)&&pos(m.lq)&&pos(m.flux)&&pos(m.inertia)&&
        isfinite(m.friction)&&m.friction>=0&&m.pole_pairs>0;
}
static bool record_ok(const foc_param_record *r){
    return r&&r->profile_id&&r->revision&&motor_ok(r->motor);
}
static bool le(foc_motor a,foc_motor b){
    return a.rs<=b.rs&&a.ld<=b.ld&&a.lq<=b.lq&&a.flux<=b.flux&&
        a.inertia<=b.inertia&&a.friction<=b.friction&&a.pole_pairs<=b.pole_pairs;
}
bool foc_param_encode(const foc_param_record *r,uint8_t *out,size_t n){
    if(!record_ok(r)||!out||n!=FOC_PARAM_RECORD_SIZE)return false;
    uint8_t b[FOC_PARAM_RECORD_SIZE]={0};
    b[0]='F';b[1]='P';b[2]='C';b[3]='1';
    put16(b+4,FOC_PARAM_SCHEMA);put16(b+6,PAYLOAD_SIZE);
    put32(b+8,r->profile_id);put32(b+12,r->revision);
    put16(b+16,r->motor.pole_pairs);
    putf(b+20,r->motor.rs);putf(b+24,r->motor.ld);putf(b+28,r->motor.lq);
    putf(b+32,r->motor.flux);putf(b+36,r->motor.inertia);putf(b+40,r->motor.friction);
    put32(b+CRC_OFFSET,foc_param_crc32(b,CRC_OFFSET));memcpy(out,b,sizeof b);
    return true;
}
bool foc_param_decode(const uint8_t *b,size_t n,foc_param_record *out){
    if(!b||!out||n!=FOC_PARAM_RECORD_SIZE||memcmp(b,"FPC1",4)!=0||
       get16(b+4)!=FOC_PARAM_SCHEMA||get16(b+6)!=PAYLOAD_SIZE||get16(b+18)!=0||
       get32(b+CRC_OFFSET)!=foc_param_crc32(b,CRC_OFFSET))return false;
    foc_param_record r={.profile_id=get32(b+8),.revision=get32(b+12),
        .motor={.rs=getf(b+20),.ld=getf(b+24),.lq=getf(b+28),.flux=getf(b+32),
            .inertia=getf(b+36),.friction=getf(b+40),.pole_pairs=get16(b+16)}};
    if(!record_ok(&r))return false;
    *out=r;return true;
}
bool foc_param_bank_init(foc_param_bank *bank,const foc_param_record *r,
                        const foc_motor *minimum,const foc_motor *maximum){
    if(!bank||!record_ok(r)||!minimum||!maximum||!motor_ok(*minimum)||!motor_ok(*maximum)||
        !le(*minimum,r->motor)||!le(r->motor,*maximum))return false;
    *bank=(foc_param_bank){.active=*r,.minimum=*minimum,.maximum=*maximum};return true;
}
foc_param_status foc_param_bank_commit(foc_param_bank *bank,const uint8_t *b,size_t n,
    uint32_t expected_revision,bool outputs_disabled){
    if(!bank||!record_ok(&bank->active))return FOC_PARAM_INVALID;
    if(!outputs_disabled)return FOC_PARAM_NOT_DISABLED;
    foc_param_record candidate;
    if(!foc_param_decode(b,n,&candidate))return FOC_PARAM_INVALID;
    if(candidate.profile_id!=bank->active.profile_id)return FOC_PARAM_PROFILE;
    if(expected_revision!=bank->active.revision||expected_revision==UINT32_MAX||
        candidate.revision!=expected_revision+1u)return FOC_PARAM_STALE;
    if(!le(bank->minimum,candidate.motor)||!le(candidate.motor,bank->maximum))return FOC_PARAM_RANGE;
    bank->active=candidate;return FOC_PARAM_OK;
}
