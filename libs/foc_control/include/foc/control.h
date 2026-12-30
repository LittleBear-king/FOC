#ifndef FOC_CONTROL_H
#define FOC_CONTROL_H
#include "foc/ops.h"
typedef struct {
    foc_motor motor;
    float kp_d,ki_d,kp_q,ki_q,kaw;
    foc_dq integrator;
} foc_pi;
bool foc_pi_configure(foc_pi *p,foc_motor motor,float bandwidth_rad_s,float kaw);
extern const foc_control_ops FOC_PI_CONTROL;
bool foc_modulate(foc_ab v,float bus,float margin,foc_modulation method,foc_modulation_result *out);
void foc_libm_sincos(float theta,float *sine,float *cosine);
/* Discrete current prediction, tunable target fraction per sample.
 * No claim of robustness against unmodeled compute/PWM delay. */
typedef struct {foc_motor motor;float target_fraction;} foc_dpcc;
bool foc_dpcc_configure(foc_dpcc *p,foc_motor motor,float target_fraction);
extern const foc_control_ops FOC_DPCC_CONTROL;
/* Independent residual-voltage observer variant, qualified interval voltage
 * and angle endpoints required. No model of future PWM staging delay. */
typedef struct {
    foc_dpcc predictor;
    float observer_bw,bias_limit,previous_omega,previous_sine,previous_cosine;
    foc_dq previous_current,bias;
    bool have_previous;
} foc_dpcc_dob;
bool foc_dpcc_dob_configure(foc_dpcc_dob *p,foc_motor motor,float fraction,float observer_bw,float bias_limit);
extern const foc_control_ops FOC_DPCC_DOB_CONTROL;
#endif
