#include "foc/observer.h"
#include <math.h>
#include <stddef.h>
static bool sensor(void *ctx,const foc_observation *in,foc_estimate *o){
    (void)ctx;if(!in||!o||!in->sensor_valid||!isfinite(in->sensor_theta)||!isfinite(in->sensor_omega))return false;
    *o=(foc_estimate){foc_wrap_pi(in->sensor_theta),in->sensor_omega,1,true};return true;
}
const foc_observer_ops FOC_SENSOR_OBSERVER={"external_angle",NULL,sensor};
static void flux_reset(void *ctx){
    foc_flux_observer *s=ctx;s->psi=(foc_ab){0,0};s->previous_i=(foc_ab){0,0};s->previous_theta=0;s->omega=0;s->samples=0;
}
bool foc_flux_configure(foc_flux_observer *s,foc_motor m,float gamma,float hz,float min_emf,float max_omega){
    if(!s||!isfinite(m.rs)||!isfinite(m.ld)||!isfinite(m.lq)||!isfinite(m.flux)||m.rs<=0||m.ld<=0||m.flux<=0||
       fabsf(m.ld-m.lq)>.05f*m.ld||!isfinite(gamma)||gamma<=0||!isfinite(hz)||hz<=0||!isfinite(min_emf)||min_emf<=0||!isfinite(max_omega)||max_omega<=0)return false;
    *s=(foc_flux_observer){.rs=m.rs,.l=m.ld,.flux=m.flux,.gamma=gamma,.omega_filter_hz=hz,.min_emf=min_emf,.max_omega=max_omega};
    return true;
}
static bool flux_step(void *ctx,const foc_observation *in,foc_estimate *o){
    foc_flux_observer *s=ctx;if(!s||!in||!o||!foc_finite_ab(in->applied_voltage)||!foc_finite_ab(in->current)||!isfinite(in->dt)||in->dt<=0||s->gamma*s->flux*s->flux*in->dt>.3f)return false;
    foc_ab r={s->psi.alpha-s->l*in->current.alpha,s->psi.beta-s->l*in->current.beta};
    float target=s->flux*s->flux,err=target-r.alpha*r.alpha-r.beta*r.beta;
    float gain=s->gamma*err;
    foc_ab v={in->applied_voltage.alpha-s->rs*in->current.alpha,in->applied_voltage.beta-s->rs*in->current.beta};
    s->psi.alpha+=in->dt*(v.alpha+gain*r.alpha);
    s->psi.beta+=in->dt*(v.beta+gain*r.beta);
    r=(foc_ab){s->psi.alpha-s->l*in->current.alpha,s->psi.beta-s->l*in->current.beta};
    if(!foc_finite_ab(r)||hypotf(r.alpha,r.beta)>4*s->flux){flux_reset(s);return false;}
    float theta=atan2f(r.beta,r.alpha),mag=hypotf(r.alpha,r.beta);
    float omega=s->samples?foc_wrap_pi(theta-s->previous_theta)/in->dt:0;
    float a=foc_clip(FOC_TAU*s->omega_filter_hz*in->dt,0,1);
    if(!isfinite(omega)){flux_reset(s);return false;}
    s->omega+=a*(omega-s->omega);
    if(!isfinite(s->omega)){flux_reset(s);return false;}
    bool speed_ok=fabsf(omega)<=s->max_omega&&fabsf(s->omega)<=s->max_omega;
    /* Electrical observability proxy, not calibrated probability. */
    float emf=s->samples?hypotf(v.alpha-s->l*(in->current.alpha-s->previous_i.alpha)/in->dt,
                                  v.beta-s->l*(in->current.beta-s->previous_i.beta)/in->dt):0;
    float conf=foc_clip((emf-s->min_emf)/s->min_emf,0,1)*foc_clip(1-fabsf(mag-s->flux)/(.5f*s->flux),0,1);
    if(s->samples<1000)s->samples++;
    s->previous_i=in->current;s->previous_theta=theta;
    *o=(foc_estimate){theta,s->omega,conf,s->samples>=32&&conf>.6f&&speed_ok};return true;
}
const foc_observer_ops FOC_FLUX_OBSERVER={"spmsm_nonlinear_flux_experimental",flux_reset,flux_step};
float foc_angle_blend(float a,float b,float w,bool *valid){
    if(!valid)return 0;
    *valid=false;if(!isfinite(a)||!isfinite(b)||!isfinite(w)||w<0||w>1)return 0;
    float x=(1-w)*cosf(a)+w*cosf(b),y=(1-w)*sinf(a)+w*sinf(b);
    if(hypotf(x,y)<.1f)return 0;
    *valid=true;return atan2f(y,x);
}

static void smo_reset(void *ctx){
    foc_smo *s=ctx;s->estimated_i=(foc_ab){0,0};s->filtered_emf=(foc_ab){0,0};s->last_emf_angle=0;s->omega=0;s->samples=0;
}
bool foc_smo_configure(foc_smo *s,foc_motor m,float k,float phi,float hz,float emf,float omega){
    if(!s||!isfinite(m.rs)||!isfinite(m.ld)||!isfinite(m.lq)||m.rs<=0||m.ld<=0||fabsf(m.ld-m.lq)>.05f*m.ld||
       !isfinite(k)||k<=0||!isfinite(phi)||phi<=0||!isfinite(hz)||hz<=0||!isfinite(emf)||emf<=0||!isfinite(omega)||omega<=0)return false;
    *s=(foc_smo){.rs=m.rs,.l=m.ld,.k=k,.phi=phi,.cutoff_hz=hz,.min_emf=emf,.max_omega=omega};return true;
}
static bool smo_step(void *ctx,const foc_observation *i,foc_estimate *o){
    foc_smo *s=ctx;
    if(!s||!i||!o||!foc_finite_ab(i->current)||!foc_finite_ab(i->applied_voltage)||!isfinite(i->dt)||i->dt<=0||
        i->dt*(s->rs+s->k/s->phi)/s->l>=1.95f)return false;
    foc_ab error={s->estimated_i.alpha-i->current.alpha,s->estimated_i.beta-i->current.beta};
    foc_ab z={s->k*foc_clip(error.alpha/s->phi,-1,1),s->k*foc_clip(error.beta/s->phi,-1,1)};
    s->estimated_i.alpha+=i->dt/s->l*(i->applied_voltage.alpha-s->rs*s->estimated_i.alpha-z.alpha);
    s->estimated_i.beta+=i->dt/s->l*(i->applied_voltage.beta-s->rs*s->estimated_i.beta-z.beta);
    float gain=1-expf(-FOC_TAU*s->cutoff_hz*i->dt);
    s->filtered_emf.alpha+=gain*(z.alpha-s->filtered_emf.alpha);
    s->filtered_emf.beta+=gain*(z.beta-s->filtered_emf.beta);
    if(!foc_finite_ab(s->estimated_i)||!foc_finite_ab(s->filtered_emf)){smo_reset(s);return false;}
    float angle=atan2f(s->filtered_emf.beta,s->filtered_emf.alpha);
    float instantaneous=s->samples?foc_wrap_pi(angle-s->last_emf_angle)/i->dt:0;
    if(!isfinite(instantaneous)){smo_reset(s);return false;}
    s->omega+=foc_clip(FOC_TAU*80*i->dt,0,1)*(instantaneous-s->omega);
    if(!isfinite(s->omega)){smo_reset(s);return false;}
    bool speed_ok=fabsf(instantaneous)<=s->max_omega&&fabsf(s->omega)<=s->max_omega;
    s->last_emf_angle=angle;if(s->samples<1000)s->samples++;
    float mag=hypotf(s->filtered_emf.alpha,s->filtered_emf.beta);
    float conf=foc_clip((mag-s->min_emf)/s->min_emf,0,1);
    /* atan phase lead is an approximation; discrete-time delay remains. */
    float theta=foc_wrap_pi(angle-copysignf(.5f*FOC_PI,s->omega)+atanf(s->omega/(FOC_TAU*s->cutoff_hz)));
    *o=(foc_estimate){theta,s->omega,conf,s->samples>=64&&fabsf(s->omega)>5&&conf>.6f&&speed_ok};
    return true;
}
const foc_observer_ops FOC_SMO_OBSERVER={"boundary_layer_smo_experimental",smo_reset,smo_step};
