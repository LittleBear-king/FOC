/* PMSM motor model — dq voltage equations + mechanical dynamics */
#ifndef SIL_MOTOR_MODEL_H
#define SIL_MOTOR_MODEL_H

#include "sil_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize motor state to zero.
 */
void sil_motor_init(sil_motor_state_t *state);

/**
 * @brief Advance the motor model by one time step (forward Euler).
 *
 * @param params  Motor parameters.
 * @param state   Current state, updated in-place.
 * @param vd      Applied d-axis voltage [V].
 * @param vq      Applied q-axis voltage [V].
 * @param load_torque  Load torque [N*m].
 * @param dt      Time step [s].
 */
void sil_motor_step(const sil_motor_params_t *params,
                    sil_motor_state_t *state,
                    float vd, float vq,
                    float load_torque,
                    float dt);

/**
 * @brief Calculate electromagnetic torque from dq currents.
 */
float sil_motor_torque(const sil_motor_params_t *params,
                       const sil_motor_state_t *state);

#ifdef __cplusplus
}
#endif

#endif /* SIL_MOTOR_MODEL_H */
