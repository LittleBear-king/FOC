#include "foc/service.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
static void v2(bool emit){
    foc_spsc q;foc_telemetry pool[2];assert(foc_spsc_init(&q,pool,sizeof pool[0],2));
    foc_service s;assert(!foc_service_init_v2(NULL,&q,123,4));assert(!foc_service_init_v2(&s,NULL,123,4));assert(!foc_service_init_v2(&s,&q,123,0));assert(!foc_service_init_v2(&s,&q,0,4));assert(foc_service_init_v2(&s,&q,123,4));
    foc_frame req={.type=FOC_RPC,.size=1,.data={FOC_OP_HEALTH}},out;
    assert(foc_service_request(&s,&req,&out)&&out.size==23&&out.data[2]==123&&!out.data[14]);
    foc_telemetry t={.tick=10,.sample_seq=0,.execution=FOC_EXEC_STAGED,.sample_valid=true,.command_seq_valid=true,.command_epoch=4,.command_seq=7};
    assert(foc_spsc_push(&q,&t));t.tick=14;t.sample_seq=1;assert(foc_spsc_push(&q,&t));
    t.tick=18;t.sample_seq=2;assert(!foc_spsc_push(&q,&t));
    assert(foc_service_request(&s,&req,&out)&&out.data[10]==1&&!out.data[14]);
    assert(foc_service_stream(&s,&out)&&out.seq==0&&out.data[0]==0x82&&out.size==113);
    if(emit){uint8_t w[FOC_FRAME_MAX];size_t n;assert(foc_frame_encode(&out,w,sizeof w,&n)&&fwrite(w,1,n,stdout)==n);}
    t.tick=22;t.sample_seq=3;t.telemetry_rejected=1;t.execution=FOC_EXEC_STAGE_FAILED;t.faults=FOC_FAULT_PORT;
    assert(foc_spsc_push(&q,&t));assert(foc_service_stream(&s,&out)&&out.seq==1&&out.data[0]==0x81&&out.size==61);
    if(emit){uint8_t w[FOC_FRAME_MAX];size_t n;assert(foc_frame_encode(&out,w,sizeof w,&n)&&fwrite(w,1,n,stdout)==n);}
    assert(foc_service_request(&s,&req,&out)&&out.data[10]==1&&out.data[14]==1&&out.data[15]==3&&out.data[19]==22);
    req.data[0]=FOC_OP_SNAPSHOT;assert(foc_service_request(&s,&req,&out)&&out.size==63&&out.data[2]==0x81);
}
int main(int argc,char **argv){
    if(argc==2&&!strcmp(argv[1],"--wire-v2")){v2(true);return 0;}
    v2(false);
    foc_spsc q;foc_telemetry pool[16];assert(foc_spsc_init(&q,pool,sizeof pool[0],16));
    foc_service s;foc_service_init(&s,&q);
    foc_frame f={.type=FOC_RPC,.seq=1,.size=1,.data={FOC_OP_SCHEMA}},out;
    assert(foc_service_request(&s,&f,&out)&&out.size==5&&out.data[3]==6&&out.data[4]==34);
    f.data[0]=FOC_OP_PING;assert(foc_service_request(&s,&f,&out)&&out.size==4&&out.data[2]==1&&out.data[3]==1);
    f.size=2;f.data[0]=FOC_OP_DESCRIPTOR;f.data[1]=0;assert(foc_service_request(&s,&f,&out)&&out.size==10&&!out.data[1]&&out.data[2]==1);
    f.data[1]=6;assert(foc_service_request(&s,&f,&out)&&out.data[1]==1);
    f.size=1;assert(foc_service_request(&s,&f,&out)&&out.data[1]==1);
    f.data[0]=FOC_OP_HEALTH;assert(foc_service_request(&s,&f,&out)&&out.data[1]==1);
    assert(!foc_service_request(NULL,&f,&out));assert(!foc_service_request(&s,NULL,&out));assert(!foc_service_request(&s,&f,NULL));
    f.data[0]=FOC_OP_SNAPSHOT;assert(foc_service_request(&s,&f,&out)&&out.data[1]==2);
    for(uint32_t k=0;k<10;k++){foc_telemetry t={.tick=4*k,.measured={1.25f,-2.5f},.reference={0,1},.state=FOC_AXIS_RUN};assert(foc_spsc_push(&q,&t));}
    assert(foc_service_stream(&s,&out)&&out.data[0]==6&&out.size==205&&out.seq==0);
    if(argc==2&&!strcmp(argv[1],"--wire")){
        uint8_t wire[FOC_FRAME_MAX];size_t n;assert(foc_frame_encode(&out,wire,sizeof wire,&n));assert(fwrite(wire,1,n,stdout)==n);
    }
    assert(foc_service_stream(&s,&out)&&out.data[0]==4&&out.seq==1);assert(!foc_service_stream(&s,&out));
    assert(foc_service_request(&s,&f,&out)&&out.size==36&&out.data[1]==0);
    f.data[0]=99;assert(foc_service_request(&s,&f,&out)&&out.data[1]==1);
    return 0;
}
