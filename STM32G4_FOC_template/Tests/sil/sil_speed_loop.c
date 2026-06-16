/* SIL: speed-loop closed-loop simulation (cascaded PI)
 *
 * Verifies that the speed PI → current PI → inverter → motor
 * cascaded loop is stable and meets rise-time targets.
 */
#include "sil_motor_model.h"
#include "sil_inverter_model.h"
#include "sil_types.h"
#include "common_pi.h"
#include <math.h>
#include <stdio.h>

static const float DT = 0.0001f;
static const float SIM_TIME = 0.2f;
static const int   STEPS = 2000;

static const sil_motor_params_t MOTOR = {
    .Rs = 0.5f, .Ld = 0.001f, .Lq = 0.0012f,
    .flux_linkage = 0.01f, .pole_pairs = 7.0f,
    .J = 0.0001f, .B = 0.00001f,
};

static int g_checks;
static int g_failures;

#define SIL_CHECK(name, cond) do {                       \
    ++g_checks;                                          \
    if (!(cond)) {                                       \
        ++g_failures;                                    \
        printf("  FAIL: %s\n", name);                    \
    } else {                                             \
        printf("  OK:   %s\n", name);                    \
    }                                                    \
} while (0)

int main(void)
{
    sil_motor_state_t motor;
    common_pi_t pi_d, pi_q, pi_speed;
    float speed_ref = 100.0f;  /* rad/s mechanical */
    float iq_ref, id_ref = 0.0f;
    float vd, vq;
    sil_alpha_beta_t v_ab;
    sil_dq_t v_dq_applied;
    float id_meas, iq_meas;
    int i;
    float speed_rise_time = -1.0f;
    float speed_overshoot = 0.0f;

    printf("SIL speed-loop simulation\n");
    printf("  target speed = %.1f rad/s mech\n", (double)speed_ref);
    printf("  sim time = %.0f ms, dt = %.0f us\n\n",
           SIM_TIME * 1000.0f, DT * 1.0e6f);

    sil_motor_init(&motor);
    common_pi_init(&pi_d,     2.0f, 200.0f, 24.0f, -24.0f);
    common_pi_init(&pi_q,     2.0f, 200.0f, 24.0f, -24.0f);
    common_pi_init(&pi_speed, 0.1f, 10.0f,  5.0f,  -5.0f); /* Iq limit [A] */

    for (i = 0; i < STEPS; ++i)
    {
        float cos_th, sin_th, i_alpha, i_beta;
        cos_th = cosf(motor.theta_elec);
        sin_th = sinf(motor.theta_elec);

        /* ── measurement ── */
        i_alpha = motor.id * cos_th - motor.iq * sin_th;
        i_beta  = motor.id * sin_th + motor.iq * cos_th;
        id_meas =  i_alpha * cos_th + i_beta * sin_th;
        iq_meas = -i_alpha * sin_th + i_beta * cos_th;

        /* ── speed PI (outer loop) ── */
        iq_ref = common_pi_run(&pi_speed, speed_ref - motor.omega_mech, DT);

        /* ── current PI (inner loop) ── */
        vd = common_pi_run(&pi_d, id_ref - id_meas, DT);
        vq = common_pi_run(&pi_q, iq_ref - iq_meas, DT);

        /* ── inverse Park ── */
        v_ab.alpha = vd * cos_th - vq * sin_th;
        v_ab.beta  = vd * sin_th + vq * cos_th;
        sil_voltage_ab_to_dq(&v_ab, motor.theta_elec, &v_dq_applied);

        /* ── motor ── */
        sil_motor_step(&MOTOR, &motor, v_dq_applied.d, v_dq_applied.q, 0.0f, DT);

        /* ── metrics ── */
        if (speed_rise_time < 0.0f && motor.omega_mech >= 0.9f * speed_ref)
            speed_rise_time = (float)i * DT;
        if (motor.omega_mech > speed_ref)
        {
            float overshoot = (motor.omega_mech - speed_ref) / speed_ref;
            if (overshoot > speed_overshoot) speed_overshoot = overshoot;
        }
    }

    printf("\n  final speed = %.2f rad/s\n", (double)motor.omega_mech);
    printf("  speed rise time = %.1f ms\n", (double)(speed_rise_time * 1000.0f));
    printf("  speed overshoot = %.1f %%\n", (double)(speed_overshoot * 100.0f));

    SIL_CHECK("speed steady-state within 5%",
        fabsf(motor.omega_mech - speed_ref) / speed_ref < 0.05f);
    SIL_CHECK("speed rise time < 50 ms",
        speed_rise_time > 0.0f && speed_rise_time < 0.05f);
    SIL_CHECK("speed overshoot < 20%",
        speed_overshoot < 0.20f);

    printf("\n  %d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
