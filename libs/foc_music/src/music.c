#include "foc/music.h"
#include <math.h>
static bool positive(float x){return isfinite(x)&&x>0;}
bool foc_music_init(foc_music *m,const foc_music_config *c){
    if(!m||!c||!c->notes||!c->count||c->count>FOC_MUSIC_MAX_NOTES||!c->attack_ticks||c->attack_ticks>UINT32_MAX/2u||
       c->rate_hz<1000u||c->rate_hz>100000u||!c->max_total_ticks||!positive(c->current_cap)||!positive(c->measured_current_cap)||c->measured_current_cap<c->current_cap||!positive(c->max_frequency_hz)||
       c->max_frequency_hz>(float)c->rate_hz*.1f||!positive(c->max_elec_speed)||!positive(c->max_angle_drift)||
       c->max_angle_drift>=FOC_PI||!positive(c->max_q_current)||c->max_q_current>c->current_cap)return false;
    uint32_t total=0;
    for(uint32_t i=0;i<c->count;i++){
        foc_note n=c->notes[i];
        if(!isfinite(n.frequency_hz)||n.frequency_hz<0||n.frequency_hz>c->max_frequency_hz||
           !isfinite(n.peak_current_a)||n.peak_current_a<0||n.peak_current_a>c->current_cap||
           (!n.frequency_hz&&n.peak_current_a!=0)||n.ticks<2u*c->attack_ticks+1u||n.ticks>c->max_total_ticks-total)return false;
        total+=n.ticks;
    }
    *m=(foc_music){.cfg=*c};return true;
}
bool foc_music_start(foc_music *m,float theta){
    if(!m||!m->cfg.notes||!m->cfg.count||!isfinite(theta))return false;
    m->index=0;m->tick=0;m->phase=0;m->anchor_theta=foc_wrap_pi(theta);m->playing=true;return true;
}
void foc_music_stop(foc_music *m){if(m)m->playing=false;}
bool foc_music_guard(const foc_music *m,float theta,float omega,foc_dq measured,bool permit){
    return m&&m->playing&&permit&&isfinite(theta)&&isfinite(omega)&&foc_finite_dq(measured)&&
      fabsf(omega)<=m->cfg.max_elec_speed&&fabsf(foc_wrap_pi(theta-m->anchor_theta))<=m->cfg.max_angle_drift&&fabsf(measured.q)<=m->cfg.max_q_current&&hypotf(measured.d,measured.q)<=m->cfg.measured_current_cap;
}
foc_music_status foc_music_next(foc_music *m,float dt,foc_dq *ref){
    if(!m||!ref)return FOC_MUSIC_INVALID;
    *ref=(foc_dq){0,0};
    if(!m->playing)return FOC_MUSIC_DONE;
    float nominal=1.0f/(float)m->cfg.rate_hz;
    if(!isfinite(dt)||fabsf(dt-nominal)>nominal*.05f){foc_music_stop(m);return FOC_MUSIC_INVALID;}
    if(m->index>=m->cfg.count){foc_music_stop(m);return FOC_MUSIC_DONE;}
    foc_note n=m->cfg.notes[m->index];uint32_t tick=m->tick;
    float envelope=fminf(1,fminf((float)tick/(float)m->cfg.attack_ticks,(float)(n.ticks-1u-tick)/(float)m->cfg.attack_ticks));
    /* d-axis oscillation at externally observed angle, iq reference stays zero.
     * Zero average torque is NOT guaranteed; guards still required. */
    ref->d=n.peak_current_a*envelope*sinf(m->phase);
    m->phase+=FOC_TAU*n.frequency_hz*dt;if(m->phase>=FOC_TAU)m->phase-=FOC_TAU;
    if(++m->tick==n.ticks){m->tick=0;m->phase=0;m->index++;}
    return FOC_MUSIC_ACTIVE;
}
