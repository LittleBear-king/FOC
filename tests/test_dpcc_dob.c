#include "foc/control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const foc_motor NOM={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};
/* Exact discrete stationary-axis synthetic plant: R mismatch, measured applied voltage. */
static float stationary(bool corrected){
    foc_dpcc baseline;foc_dpcc_dob dob;
    assert(foc_dpcc_configure(&baseline,NOM,.18f));
    assert(foc_dpcc_dob_configure(&dob,NOM,.18f,800,2));
    const foc_control_ops *ops=corrected?&FOC_DPCC_DOB_CONTROL:&FOC_DPCC_CONTROL;
    void *ctx=corrected?(void*)&dob:(void*)&baseline;
    foc_control_input in={.reference={0,1},.dt=.00005f,.voltage_limit=10,.cosine=1};
    foc_dq v={0};
    for(unsigned k=0;k<2000;k++){
        assert(ops->step(ctx,&in,&v));
        in.applied_previous=(foc_ab){v.d,v.q};
        in.measured.q+=in.dt*(v.q-.30f*in.measured.q)/NOM.lq;
    }
    return fabsf(in.measured.q-1);
}
int main(void){
    float old=stationary(false),new=stationary(true);
    printf("stationary mismatch error baseline %.6f A, compensated %.6f A\n",old,new);
    assert(old>.1f&&new<.002f);
    foc_dpcc_dob dob;
    assert(!foc_dpcc_dob_configure(&dob,NOM,.18f,0,2));
    assert(!foc_dpcc_dob_configure(&dob,NOM,.18f,800,NAN));
    assert(foc_dpcc_dob_configure(&dob,NOM,.18f,800,.1f));
    foc_control_input in={.reference={0,1},.dt=.00005f,.voltage_limit=.8f,.cosine=1};
    foc_dq v;
    assert(FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v));
    assert(hypotf(v.d,v.q)<=.800001f);
    in.applied_previous=(foc_ab){10,10};assert(FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v));
    assert(hypotf(dob.bias.d,dob.bias.q)<=.100001f);
    FOC_DPCC_DOB_CONTROL.reset(&dob);assert(!dob.have_previous&&dob.bias.d==0&&dob.bias.q==0);
    in.applied_previous.alpha=NAN;assert(!FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v)&&!dob.have_previous);
    in.applied_previous=(foc_ab){0,0};
    in.cosine=0;assert(!FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v)&&!dob.have_previous);
    in.cosine=1;in.omega=6000;assert(!FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v)&&!dob.have_previous);
    in.omega=0;assert(FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v));
    in.cosine=-1;assert(!FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v)&&dob.previous_cosine==1);
    FOC_DPCC_DOB_CONTROL.reset(&dob);in.cosine=1;in.dt=.002f;
    assert(!FOC_DPCC_DOB_CONTROL.step(&dob,&in,&v)&&!dob.have_previous);
    return 0;
}
