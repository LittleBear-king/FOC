#include "pmsm.h"
#include <math.h>
typedef struct{float d,q,w,t;} state;
static state dynamics(const pmsm *p,state x,foc_ab voltage){
    foc_dq v=foc_park(voltage,sinf(x.t),cosf(x.t));
    float we=x.w*p->motor.pole_pairs;
    float torque=1.5f*p->motor.pole_pairs*(p->motor.flux*x.q+(p->motor.ld-p->motor.lq)*x.d*x.q);
    return (state){(v.d-p->motor.rs*x.d+we*p->motor.lq*x.q)/p->motor.ld,
        (v.q-p->motor.rs*x.q-we*(p->motor.ld*x.d+p->motor.flux))/p->motor.lq,
        (torque-p->load_torque-p->motor.friction*x.w)/p->motor.inertia,we};
}
static state add(state a,state b,float s){return (state){a.d+b.d*s,a.q+b.q*s,a.w+b.w*s,a.t+b.t*s};}
void pmsm_step(pmsm *p,foc_ab v,float dt){
    state x={p->id,p->iq,p->omega_mech,p->theta_elec};
    state k1=dynamics(p,x,v),k2=dynamics(p,add(x,k1,dt*.5f),v),k3=dynamics(p,add(x,k2,dt*.5f),v),k4=dynamics(p,add(x,k3,dt),v);
    state sum={k1.d+2*k2.d+2*k3.d+k4.d,k1.q+2*k2.q+2*k3.q+k4.q,k1.w+2*k2.w+2*k3.w+k4.w,k1.t+2*k2.t+2*k3.t+k4.t};
    x=add(x,sum,dt/6);p->id=x.d;p->iq=x.q;p->omega_mech=x.w;p->theta_elec=foc_wrap_pi(x.t);
}
foc_abc pmsm_current(const pmsm *p){return foc_inverse_clarke(foc_inverse_park((foc_dq){p->id,p->iq},sinf(p->theta_elec),cosf(p->theta_elec)));}
