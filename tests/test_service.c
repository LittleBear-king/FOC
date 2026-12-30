#include "foc/service.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
int main(int argc,char **argv){
    foc_spsc q;foc_telemetry pool[16];assert(foc_spsc_init(&q,pool,sizeof pool[0],16));
    foc_service s;foc_service_init(&s,&q);
    foc_frame f={.type=FOC_RPC,.seq=1,.size=1,.data={FOC_OP_SCHEMA}},out;
    assert(foc_service_request(&s,&f,&out)&&out.size==5&&out.data[3]==6&&out.data[4]==34);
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
