#include "foc/math.h"
#include "foc/protocol.h"
#include "foc/spsc.h"
#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
static void near(float a,float b){assert(fabsf(a-b)<2e-5f);}
static void math_test(void){
    for(int i=0;i<1000;i++){
        float a=(float)i*.05f;
        foc_ab x={cosf(a)*2,sinf(a)*3};foc_abc y=foc_inverse_clarke(x);foc_ab z=foc_clarke(y);
        near(x.alpha,z.alpha);near(x.beta,z.beta);
        foc_dq d=foc_park(x,sinf(a),cosf(a));z=foc_inverse_park(d,sinf(a),cosf(a));
        near(x.alpha,z.alpha);near(x.beta,z.beta);
    }
    near(foc_wrap_pi(FOC_PI),-FOC_PI);
    near(foc_wrap_pi(-FOC_PI),-FOC_PI);
}
static void protocol_test(void){
    assert(foc_crc16((const uint8_t*)"123456789",9)==0x29b1);
    uint8_t raw[512],en[520],de[512];size_t n,m;
    for(size_t len=0;len<=512;len++){
        for(size_t i=0;i<len;i++)raw[i]=(uint8_t)(i*29u+len);
        assert(foc_cobs_encode(raw,len,en,sizeof en,&n));
        assert(foc_cobs_decode(en,n,de,sizeof de,&m));
        assert(m==len&&!memcmp(raw,de,len));
        assert(!foc_cobs_encode(raw,len,en,0,&n));
    }
    memset(raw,0x55,sizeof raw);assert(foc_cobs_encode(raw,254,en,sizeof en,&n));
    assert(foc_cobs_decode(en,n,de,sizeof de,&m)&&m==254);
    const uint8_t bad[]={3,9};assert(!foc_cobs_decode(bad,2,de,sizeof de,&m));
    foc_frame f={.type=FOC_STREAM,.seq=0xabcdef01,.size=FOC_PAYLOAD_MAX},out;
    for(size_t i=0;i<f.size;i++)f.data[i]=(uint8_t)i;
    assert(foc_frame_encode(&f,en,sizeof en,&n));foc_parser p={0};
    for(size_t i=0;i<n;i++)assert(foc_parser_feed(&p,en[i],&out)==(i==n-1));
    assert(out.seq==f.seq&&out.size==f.size&&!memcmp(out.data,f.data,f.size));
    en[5]^=1;for(size_t i=0;i<n;i++)assert(!foc_parser_feed(&p,en[i],&out));
    for(size_t i=0;i<1000;i++)assert(!foc_parser_feed(&p,0x99,&out));
    assert(!foc_parser_feed(&p,0,&out));assert(p.bad_frames==2);
    assert(foc_frame_encode(&f,en,sizeof en,&n));
    for(size_t i=0;i<n;i++)assert(foc_parser_feed(&p,en[i],&out)==(i==n-1));
}
static foc_spsc queue;static uint32_t pool[1024];enum{TOTAL=200000};
static void *consumer(void *arg){
    (void)arg;uint32_t v;
    for(uint32_t i=0;i<TOTAL;i++){while(!foc_spsc_pop(&queue,&v)){}assert(v==i);}
    return NULL;
}
static void ring_test(void){
    assert(foc_spsc_init(&queue,pool,sizeof pool[0],1024));
    atomic_store(&queue.read_index,UINT32_MAX-1u);atomic_store(&queue.write_index,UINT32_MAX-1u);
    for(uint32_t i=0;i<1024;i++)assert(foc_spsc_push(&queue,&i));
    uint32_t v=19;assert(!foc_spsc_push(&queue,&v));assert(foc_spsc_rejected(&queue)==1);
    for(uint32_t i=0;i<1024;i++){assert(foc_spsc_pop(&queue,&v));assert(v==i);}assert(!foc_spsc_pop(&queue,&v));
    assert(foc_spsc_init(&queue,pool,sizeof pool[0],1024));pthread_t t;
    assert(!pthread_create(&t,NULL,consumer,NULL));
    for(uint32_t i=0;i<TOTAL;i++)while(!foc_spsc_push(&queue,&i)){}
    assert(!pthread_join(t,NULL));assert(!foc_spsc_pop(&queue,&v));
    printf("200000 ordered SPSC samples; backpressure retries=%u\n",foc_spsc_rejected(&queue));
}
int main(void){math_test();protocol_test();ring_test();puts("foundation PASS");return 0;}
