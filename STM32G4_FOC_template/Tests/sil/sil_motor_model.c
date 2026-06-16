/* PMSM motor model implementation
 *
 * Equations (dq synchronous frame):
 *   d(id)/dt = (vd - Rs*id + ωe*Lq*iq) / Ld
 *   d(iq)/dt = (vq - Rs*iq - ωe*Ld*id - ωe*ψf) / Lq
 *   d(ωm)/dt = (Te - Tl - B*ωm) / J
 *   d(θe)/dt = pp * ωm
 *   Te = 1.5 * pp * (ψf*iq + (Ld-Lq)*id*iq)
 */
#include "sil_motor_model.h"
#include <math.h>

void sil_motor_init(sil_motor_state_t *state)
{
    state->id = 0.0f;
    state->iq = 0.0f;
    state->omega_mech = 0.0f;
    state->theta_elec = 0.0f;
    state->torque = 0.0f;
}

float sil_motor_torque(const sil_motor_params_t *params,
                       const sil_motor_state_t *state)
{
    float reluctance = (params->Ld - params->Lq) * state->id * state->iq;
    return 1.5f * params->pole_pairs
           * (params->flux_linkage * state->iq + reluctance);
}

void sil_motor_step(const sil_motor_params_t *params,
                    sil_motor_state_t *state,
                    float vd, float vq,
                    float load_torque,
                    float dt)
{
    float omega_e;
    float did_dt, diq_dt;
    float domega_dt;
    float Ld = params->Ld;
    float Lq = params->Lq;

    /* prevent division by zero */
    if (Ld <= 0.0f) Ld = 1.0e-6f;
    if (Lq <= 0.0f) Lq = 1.0e-6f;
    if (params->J <= 0.0f) return;

    omega_e = params->pole_pairs * state->omega_mech;

    /* dq current derivatives */
    did_dt = (vd - params->Rs * state->id
              + omega_e * Lq * state->iq) / Ld;
    diq_dt = (vq - params->Rs * state->iq
              - omega_e * Ld * state->id
              - omega_e * params->flux_linkage) / Lq;

    /* mechanical derivative */
    state->torque = sil_motor_torque(params, state);
    domega_dt = (state->torque - load_torque
                 - params->B * state->omega_mech) / params->J;

    /* forward Euler integration */
    state->id += did_dt * dt;
    state->iq += diq_dt * dt;
    state->omega_mech += domega_dt * dt;
    state->theta_elec += omega_e * dt;

    /* wrap electrical angle to [0, 2π) — single fmodf-based wrap */
    state->theta_elec = fmodf(state->theta_elec, 6.283185307f);
    if (state->theta_elec < 0.0f)
        state->theta_elec += 6.283185307f;
}
