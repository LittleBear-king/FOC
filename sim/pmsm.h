#ifndef FOC_SIM_PMSM_H
#define FOC_SIM_PMSM_H
#include "foc/ops.h"
typedef struct {foc_motor motor;float id,iq,omega_mech,theta_elec,load_torque;} pmsm;
void pmsm_step(pmsm *p,foc_ab applied,float dt);
foc_abc pmsm_current(const pmsm *p);
#endif
