#ifndef FOC_OBSERVER_H
#define FOC_OBSERVER_H
#include "foc/ops.h"
extern const foc_observer_ops FOC_SENSOR_OBSERVER;
/* Voltage-model nonlinear flux observer, SPMSM only. No zero-speed claim. */
typedef struct {
    float rs,l,flux,gamma,omega_filter_hz,min_emf,max_omega;
    foc_ab psi,previous_i;
    float previous_theta,omega;
    unsigned samples;
} foc_flux_observer;
bool foc_flux_configure(foc_flux_observer *s,foc_motor m,float gamma,float filter_hz,float min_emf,float max_omega);
extern const foc_observer_ops FOC_FLUX_OBSERVER;
float foc_angle_blend(float a,float b,float weight,bool *valid);
/* Boundary-layer sliding-mode current observer; experimental benchmark. */
typedef struct{
    float rs,l,k,phi,cutoff_hz,min_emf,max_omega;
    foc_ab estimated_i,filtered_emf;
    float last_emf_angle,omega;unsigned samples;
} foc_smo;
bool foc_smo_configure(foc_smo *s,foc_motor m,float k,float phi,float cutoff_hz,float min_emf,float max_omega);
extern const foc_observer_ops FOC_SMO_OBSERVER;
#endif
