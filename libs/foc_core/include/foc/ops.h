#ifndef FOC_OPS_H
#define FOC_OPS_H
#include "foc/math.h"
#include <stdint.h>
typedef struct {float rs,ld,lq,flux,inertia,friction;uint16_t pole_pairs;} foc_motor;
typedef struct {
    foc_ab applied_voltage,current;
    float dt,bus,sensor_theta,sensor_omega;
    bool sensor_valid;
} foc_observation;
typedef struct {float theta,omega,confidence;bool valid;} foc_estimate;
typedef struct {
    const char *name;
    void (*reset)(void *ctx);
    bool (*step)(void *ctx,const foc_observation *in,foc_estimate *out);
} foc_observer_ops;
typedef struct {const foc_observer_ops *ops;void *ctx;} foc_observer_slot;
typedef struct {
    foc_dq reference,measured;float dt,omega,voltage_limit;
    /* Stationary-frame average applied voltage over the preceding interval.
     * Sine/cosine correspond to the current measurement. */
    foc_ab applied_previous;
    float sine,cosine;
} foc_control_input;
typedef struct {
    const char *name;
    void (*reset)(void *ctx);
    bool (*step)(void *ctx,const foc_control_input *in,foc_dq *voltage);
} foc_control_ops;
typedef struct {const foc_control_ops *ops;void *ctx;} foc_control_slot;
typedef enum {FOC_SVPWM,FOC_DPWM_MIN,FOC_DPWM_MAX} foc_modulation;
typedef struct {foc_abc duty;foc_ab applied;bool saturated;} foc_modulation_result;
typedef bool (*foc_modulate_fn)(foc_ab v,float bus,float margin,foc_modulation method,foc_modulation_result *out);
/* Backend pointer is immutable while the axis runs. Default uses libm. */
typedef void (*foc_sincos_fn)(float theta,float *sine,float *cosine);
#endif
