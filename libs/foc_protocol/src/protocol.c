#include "foc/protocol.h"
#include <string.h>
uint16_t foc_crc16(const uint8_t *p,size_t n){
    uint16_t crc=0xffffu;
    for(size_t i=0;i<n;i++){
        crc=(uint16_t)(crc^((uint16_t)p[i]<<8));
        for(unsigned j=0;j<8;j++)
            crc=(uint16_t)((uint32_t)crc<<1 ^ ((crc&0x8000u)?0x1021u:0u));
    }
    return crc;
}
bool foc_cobs_encode(const uint8_t *src,size_t n,uint8_t *dst,size_t cap,size_t *written){
    if(!dst||!written||(n&&!src)||!cap)return false;
    size_t wi=1,ci=0;uint8_t code=1;
    for(size_t i=0;i<n;i++){
        if(!src[i]){
            dst[ci]=code;if(wi>=cap)return false;ci=wi++;code=1;
        }else{
            if(wi>=cap)return false;
            dst[wi++]=src[i];code++;
            if(code==255u){dst[ci]=code;if(wi>=cap)return false;ci=wi++;code=1;}
        }
    }
    dst[ci]=code;*written=wi;return true;
}
bool foc_cobs_decode(const uint8_t *src,size_t n,uint8_t *dst,size_t cap,size_t *written){
    if(!src||!dst||!written||!n)return false;
    size_t ri=0,wi=0;
    while(ri<n){
        unsigned code=src[ri++];size_t count=code?code-1u:0u;
        if(!code||count>n-ri||count>cap-wi)return false;
        for(size_t j=0;j<count;j++){if(!src[ri])return false;dst[wi++]=src[ri++];}
        if(code<255u&&ri<n){if(wi>=cap)return false;dst[wi++]=0;}
    }
    *written=wi;return true;
}
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static uint16_t get16(const uint8_t *p){return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));}
static bool type_ok(uint8_t t){return t>=FOC_RPC&&t<=FOC_EVENT;}
bool foc_frame_encode(const foc_frame *f,uint8_t *out,size_t cap,size_t *written){
    if(!f||!out||!written||cap<2u||f->size>FOC_PAYLOAD_MAX||!type_ok(f->type))return false;
    uint8_t raw[FOC_RAW_MAX];raw[0]=FOC_WIRE_VERSION;raw[1]=f->type;
    for(unsigned i=0;i<4;i++)raw[2+i]=(uint8_t)(f->seq>>(8u*i));
    put16(raw+6,f->size);memcpy(raw+8,f->data,f->size);
    size_t n=8u+f->size;put16(raw+n,foc_crc16(raw,n));size_t z;
    if(!foc_cobs_encode(raw,n+2u,out,cap-1u,&z))return false;
    out[z]=0;*written=z+1u;return true;
}
bool foc_frame_decode(const uint8_t *encoded,size_t n,foc_frame *out){
    uint8_t raw[FOC_RAW_MAX];size_t z;
    if(!out||!foc_cobs_decode(encoded,n,raw,sizeof raw,&z)||z<10u||raw[0]!=FOC_WIRE_VERSION||!type_ok(raw[1]))return false;
    uint16_t size=get16(raw+6);
    if(size>FOC_PAYLOAD_MAX||z!=10u+size||get16(raw+z-2u)!=foc_crc16(raw,z-2u))return false;
    out->type=raw[1];out->seq=0;for(unsigned i=0;i<4;i++)out->seq|=(uint32_t)raw[2+i]<<(8u*i);
    out->size=size;memcpy(out->data,raw+8,size);return true;
}
bool foc_parser_feed(foc_parser *p,uint8_t b,foc_frame *out){
    if(b==0){
        bool ok=!p->discard&&p->used&&foc_frame_decode(p->bytes,p->used,out);
        if(ok)p->good_frames++;else if(p->used||p->discard)p->bad_frames++;
        p->used=0;p->discard=false;return ok;
    }
    if(!p->discard){
        if(p->used>=sizeof p->bytes-1u)p->discard=true;
        else p->bytes[p->used++]=b;
    }
    return false;
}
