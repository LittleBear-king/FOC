#include "foc/math.h"
#include <math.h>
float foc_wrap_pi(float x){
    if(x>=-FOC_PI && x<FOC_PI) return x;
    float y=fmodf(x+FOC_PI,FOC_TAU);
    return (y<0.0f?y+FOC_TAU:y)-FOC_PI;
}
float foc_clip(float x,float lo,float hi){return fminf(fmaxf(x,lo),hi);}
foc_ab foc_clarke(foc_abc x){
    return (foc_ab){(2.0f*x.u-x.v-x.w)/3.0f,(x.v-x.w)*FOC_INV_SQRT3};
}
foc_abc foc_inverse_clarke(foc_ab x){
    const float k=0.86602540378443864676f;
    return (foc_abc){x.alpha,-0.5f*x.alpha+k*x.beta,-0.5f*x.alpha-k*x.beta};
}
foc_dq foc_park(foc_ab x,float s,float c){return (foc_dq){c*x.alpha+s*x.beta,-s*x.alpha+c*x.beta};}
foc_ab foc_inverse_park(foc_dq x,float s,float c){return (foc_ab){c*x.d-s*x.q,s*x.d+c*x.q};}
bool foc_finite_ab(foc_ab x){return isfinite(x.alpha)&&isfinite(x.beta);}
bool foc_finite_dq(foc_dq x){return isfinite(x.d)&&isfinite(x.q);}
