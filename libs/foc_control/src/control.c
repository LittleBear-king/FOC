#include "foc/control.h"
#include <math.h>
void foc_libm_sincos(float theta,float *s,float *c){*s=sinf(theta);*c=cosf(theta);}
static void pi_reset(void *ctx){foc_pi *p=ctx;p->integrator=(foc_dq){0,0};}
bool foc_pi_configure(foc_pi *p,foc_motor m,float bw,float kaw){
    if(!p||!isfinite(bw)||!isfinite(kaw)||bw<=0||kaw<=0||!isfinite(m.rs)||!isfinite(m.ld)||!isfinite(m.lq)||!isfinite(m.flux)||m.rs<=0||m.ld<=0||m.lq<=0||m.flux<=0)return false;
    *p=(foc_pi){.motor=m,.kp_d=m.ld*bw,.ki_d=m.rs*bw,.kp_q=m.lq*bw,.ki_q=m.rs*bw,.kaw=kaw};
    return isfinite(p->kp_d)&&isfinite(p->ki_d)&&isfinite(p->kp_q)&&isfinite(p->ki_q);
}
static bool pi_step(void *ctx,const foc_control_input *in,foc_dq *out){
    foc_pi *p=ctx;if(!p||!in||!out||!foc_finite_dq(in->reference)||!foc_finite_dq(in->measured)||
        !isfinite(in->omega)||!isfinite(in->dt)||in->dt<=0||!isfinite(in->voltage_limit)||in->voltage_limit<=0||p->kaw*in->dt>1.0f)return false;
    foc_dq err={in->reference.d-in->measured.d,in->reference.q-in->measured.q};
    foc_dq raw={p->kp_d*err.d+p->integrator.d-in->omega*p->motor.lq*in->measured.q,
        p->kp_q*err.q+p->integrator.q+in->omega*(p->motor.ld*in->measured.d+p->motor.flux)};
    if(!foc_finite_dq(raw))return false;
    float mag=hypotf(raw.d,raw.q),scale=mag>in->voltage_limit?in->voltage_limit/mag:1.0f;
    *out=(foc_dq){raw.d*scale,raw.q*scale};
    float d=p->integrator.d+in->dt*(p->ki_d*err.d+p->kaw*(out->d-raw.d));
    float q=p->integrator.q+in->dt*(p->ki_q*err.q+p->kaw*(out->q-raw.q));
    if(!isfinite(d)||!isfinite(q))return false;
    p->integrator=(foc_dq){foc_clip(d,-in->voltage_limit,in->voltage_limit),foc_clip(q,-in->voltage_limit,in->voltage_limit)};
    return true;
}
const foc_control_ops FOC_PI_CONTROL={"decoupled_pi_backcalc",pi_reset,pi_step};
bool foc_modulate(foc_ab v,float bus,float margin,foc_modulation method,foc_modulation_result *out){
    if(!out||!foc_finite_ab(v)||!isfinite(bus)||bus<=0||!isfinite(margin)||margin<0||margin>=.5f||
       (method!=FOC_SVPWM&&method!=FOC_DPWM_MIN&&method!=FOC_DPWM_MAX))return false;
    foc_abc phase=foc_inverse_clarke(v);
    if(!isfinite(phase.u)||!isfinite(phase.v)||!isfinite(phase.w))return false;
    float lo=fminf(phase.u,fminf(phase.v,phase.w)),hi=fmaxf(phase.u,fmaxf(phase.v,phase.w));
    float range=hi-lo,maxrange=bus*(1-2*margin);
    if(!isfinite(range))return false;
    bool sat=range>maxrange;float scale=sat?maxrange/range:1;
    phase.u*=scale;phase.v*=scale;phase.w*=scale;lo*=scale;hi*=scale;
    float cm=method==FOC_DPWM_MIN?margin*bus-lo:method==FOC_DPWM_MAX?(1-margin)*bus-hi:0.5f*(bus-hi-lo);
    foc_abc d={foc_clip((phase.u+cm)/bus,margin,1-margin),foc_clip((phase.v+cm)/bus,margin,1-margin),foc_clip((phase.w+cm)/bus,margin,1-margin)};
    /* Clarke removes common mode. Never approximate applied alpha/beta by raw duty U/V. */
    foc_ab applied=foc_clarke((foc_abc){bus*d.u,bus*d.v,bus*d.w});
    *out=(foc_modulation_result){d,applied,sat};return foc_finite_ab(applied);
}
bool foc_dpcc_configure(foc_dpcc *p,foc_motor m,float fraction){
    if(!p||!isfinite(fraction)||fraction<=0||fraction>1||!isfinite(m.rs)||!isfinite(m.ld)||!isfinite(m.lq)||!isfinite(m.flux)||m.rs<=0||m.ld<=0||m.lq<=0||m.flux<=0)return false;
    *p=(foc_dpcc){m,fraction};return true;
}
static bool dpcc_raw(const foc_dpcc *p,const foc_control_input *i,foc_dq *v){
    if(!p||!i||!v||!isfinite(i->dt)||i->dt<=0||!isfinite(i->omega)||!isfinite(i->voltage_limit)||i->voltage_limit<=0||
       !foc_finite_dq(i->measured)||!foc_finite_dq(i->reference))return false;
    foc_motor m=p->motor;float gain=p->target_fraction/i->dt;
    foc_dq raw={m.rs*i->measured.d+m.ld*gain*(i->reference.d-i->measured.d)-i->omega*m.lq*i->measured.q,
      m.rs*i->measured.q+m.lq*gain*(i->reference.q-i->measured.q)+i->omega*(m.ld*i->measured.d+m.flux)};
    if(!foc_finite_dq(raw))return false;
    *v=raw;return true;
}
static bool limit_dq(foc_dq raw,float limit,foc_dq *v){
    if(!foc_finite_dq(raw))return false;
    float mag=hypotf(raw.d,raw.q);
    if(!isfinite(mag))return false;
    float scale=mag>limit?limit/mag:1.0f;
    *v=(foc_dq){raw.d*scale,raw.q*scale};return true;
}
static bool dpcc_step(void *ctx,const foc_control_input *i,foc_dq *v){
    foc_dq raw;return v&&dpcc_raw(ctx,i,&raw)&&limit_dq(raw,i->voltage_limit,v);
}
const foc_control_ops FOC_DPCC_CONTROL={"fractional_deadbeat_current_predictor",0,dpcc_step};

bool foc_dpcc_dob_configure(foc_dpcc_dob *p,foc_motor m,float fraction,float bw,float cap){
    foc_dpcc predictor;
    if(!p||!foc_dpcc_configure(&predictor,m,fraction)||!isfinite(bw)||bw<=0||!isfinite(cap)||cap<=0)return false;
    *p=(foc_dpcc_dob){.predictor=predictor,.observer_bw=bw,.bias_limit=cap};return true;
}
static void dob_reset(void *ctx){
    foc_dpcc_dob *p=ctx;p->have_previous=false;p->bias=(foc_dq){0,0};
}
static bool dob_step(void *ctx,const foc_control_input *i,foc_dq *v){
    foc_dpcc_dob *p=ctx;foc_dq raw;
    if(!p||!v||!dpcc_raw(&p->predictor,i,&raw)||!foc_finite_ab(i->applied_previous)||
       !isfinite(i->sine)||!isfinite(i->cosine)||fabsf(i->sine*i->sine+i->cosine*i->cosine-1)>.01f||
       fabsf(i->omega*i->dt)>.25f)return false;
    float w=p->observer_bw*i->dt;
    if(!isfinite(w)||w>1.0f)return false;
    foc_dq bias=p->bias;
    if(p->have_previous){
        /* Trapezoidal model terms and endpoint-average Park projection.
         * Correct only from the interval ACTUALLY applied, not staged output. */
        float sn=.5f*(p->previous_sine+i->sine),cs=.5f*(p->previous_cosine+i->cosine);
        if(sn*sn+cs*cs<.98f)return false;
        foc_dq applied=foc_park(i->applied_previous,sn,cs);
        foc_dq avg={.5f*(p->previous_current.d+i->measured.d),.5f*(p->previous_current.q+i->measured.q)};
        float omega=.5f*(p->previous_omega+i->omega);
        foc_motor m=p->predictor.motor;
        foc_dq residual={applied.d-m.rs*avg.d+omega*m.lq*avg.q-m.ld*(i->measured.d-p->previous_current.d)/i->dt,
            applied.q-m.rs*avg.q-omega*(m.ld*avg.d+m.flux)-m.lq*(i->measured.q-p->previous_current.q)/i->dt};
        if(!foc_finite_dq(residual))return false;
        float alpha=w/(1+w);
        foc_dq next={bias.d+alpha*(residual.d-bias.d),bias.q+alpha*(residual.q-bias.q)};
        if(!limit_dq(next,p->bias_limit,&bias))return false;
    }
    if(!limit_dq((foc_dq){raw.d+bias.d,raw.q+bias.q},i->voltage_limit,v))return false;
    p->bias=bias;p->have_previous=true;p->previous_current=i->measured;p->previous_omega=i->omega;
    p->previous_sine=i->sine;p->previous_cosine=i->cosine;return true;
}
const foc_control_ops FOC_DPCC_DOB_CONTROL={"fractional_dpcc_voltage_residual_observer",dob_reset,dob_step};
