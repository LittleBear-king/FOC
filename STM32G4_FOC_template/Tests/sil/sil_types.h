/* SIL simulation common types
 *
 * These types mirror the MCU equivalents but are designed for
 * double-precision host-side simulation and comparison with MATLAB.
 */
#ifndef SIL_TYPES_H
#define SIL_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── vector types ───────────────────────────────────────────────── */

typedef struct {
    float a, b, c;
} sil_abc_t;

typedef struct {
    float alpha, beta;
} sil_alpha_beta_t;

typedef struct {
    float d, q;
} sil_dq_t;

typedef struct {
    float duty_a, duty_b, duty_c;
} sil_phase_duty_t;

/* ── motor parameters ───────────────────────────────────────────── */

typedef struct {
    float Rs;            /* phase resistance [ohm] */
    float Ld;            /* d-axis inductance [H] */
    float Lq;            /* q-axis inductance [H] */
    float flux_linkage;  /* PM flux linkage [Wb] */
    float pole_pairs;    /* number of pole pairs */
    float J;             /* rotor inertia [kg*m^2] */
    float B;             /* viscous damping [N*m*s/rad] */
} sil_motor_params_t;

/* ── motor state ────────────────────────────────────────────────── */

typedef struct {
    float id;            /* d-axis current [A] */
    float iq;            /* q-axis current [A] */
    float omega_mech;    /* mechanical speed [rad/s] */
    float theta_elec;    /* electrical angle [rad] */
    float torque;        /* electromagnetic torque [N*m] */
} sil_motor_state_t;

/* ── inverter config ────────────────────────────────────────────── */

typedef struct {
    float v_bus;         /* DC bus voltage [V] */
    float deadtime_s;    /* dead time [s] */
    float v_drop;        /* IGBT/diode voltage drop [V] */
} sil_inverter_config_t;

/* ── simulation result ──────────────────────────────────────────── */

typedef struct {
    const char *name;
    float expected;
    float actual;
    float tolerance;
    bool passed;
} sil_check_t;

#ifdef __cplusplus
}
#endif

#endif /* SIL_TYPES_H */
