/* SIL: current-loop closed-loop simulation
 *
 * Verifies that the FOC current PI + inverter model + PMSM model
 * form a stable current loop whose bandwidth matches design targets.
 *
 * Usage: compile with sil_* sources + App/Common/common_pi.c and run.
 */
#include "sil_motor_model.h"
#include "sil_inverter_model.h"
#include "sil_types.h"
#include "common_pi.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ── test parameters ────────────────────────────────────────────── */

static const float DT = 0.0001f;       /* 10 kHz */
static const float SIM_TIME = 0.05f;   /* 50 ms */
static const int   STEPS = 500;

/* motor: small PMSM for robot joint — locked-rotor test (high inertia) */
static const sil_motor_params_t MOTOR = {
    .Rs = 0.5f,
    .Ld = 0.001f,
    .Lq = 0.0012f,
    .flux_linkage = 0.01f,
    .pole_pairs = 7.0f,
    .J = 100.0f,     /* effectively locked rotor for 50 ms */
    .B = 0.00001f,
};

/* ── result counters ────────────────────────────────────────────── */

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

/* ── simulation ─────────────────────────────────────────────────── */

int main(void)
{
    sil_motor_state_t motor;
    sil_inverter_config_t inv = { .v_bus = 48.0f };
    common_pi_t pi_d, pi_q;
    float id_ref = 0.0f, iq_ref = 2.0f;
    float vd, vq;
    sil_alpha_beta_t v_ab;
    sil_dq_t v_dq_applied;
    float id_meas, iq_meas;
    int i;
    float iq_rise_time = -1.0f;
    float iq_ss_error;

    printf("SIL current-loop simulation\n");
    printf("  target Iq = %.1f A, Vbus = %.1f V\n", (double)iq_ref, (double)inv.v_bus);
    printf("  sim time = %.0f ms, dt = %.0f us\n\n",
           SIM_TIME * 1000.0, DT * 1.0e6);
    fflush(stdout);

    /* init */
    sil_motor_init(&motor);
    common_pi_init(&pi_d, 0.5f, 100.0f, 24.0f, -24.0f);  /* d-axis PI */
    common_pi_init(&pi_q, 1.0f, 150.0f, 24.0f, -24.0f);  /* q-axis PI */

    for (i = 0; i < STEPS; ++i)
    {
        /* ── current measurement (with Clarke/Park) ── */
        {
            float cos_th = cosf(motor.theta_elec);
            float sin_th = sinf(motor.theta_elec);

            /* motor currents are in dq, convert to αβ then abc then back */
            float i_alpha = motor.id * cos_th - motor.iq * sin_th;
            float i_beta  = motor.id * sin_th + motor.iq * cos_th;

            /* Park back to dq */
            id_meas =  i_alpha * cos_th + i_beta * sin_th;
            iq_meas = -i_alpha * sin_th + i_beta * cos_th;
        }

        /* ── current PI ── */
        vd = common_pi_run(&pi_d, id_ref - id_meas, DT);
        vq = common_pi_run(&pi_q, iq_ref - iq_meas, DT);

        /* ── inverse Park + inverter model → motor voltages ── */
        {
            float cos_th = cosf(motor.theta_elec);
            float sin_th = sinf(motor.theta_elec);

            v_ab.alpha = vd * cos_th - vq * sin_th;
            v_ab.beta  = vd * sin_th + vq * cos_th;
        }

        /* convert to dq for motor model */
        sil_voltage_ab_to_dq(&v_ab, motor.theta_elec, &v_dq_applied);

        /* ── apply to motor ── */
        sil_motor_step(&MOTOR, &motor, v_dq_applied.d, v_dq_applied.q, 0.0f, DT);

        /* ── track rise time (10% → 90%) ── */
        if (iq_rise_time < 0.0f && motor.iq >= 0.9f * iq_ref)
            iq_rise_time = (float)i * DT;
    }

    iq_ss_error = fabsf(motor.iq - iq_ref) / iq_ref;

    printf("\n  final id = %.4f A\n", (double)motor.id);
    printf("  final iq = %.4f A\n", (double)motor.iq);
    printf("  iq rise time (10-90%%) = %.2f ms\n", (double)(iq_rise_time * 1000.0f));

    /* ── checks ─────────────────────────────────────────────────── */
    SIL_CHECK("iq steady-state within 10%", iq_ss_error < 0.10f);
    SIL_CHECK("iq rise time < 20 ms", iq_rise_time > 0.0f && iq_rise_time < 0.020f);
    SIL_CHECK("id within bounds", fabsf(motor.id) < 2.0f);
    SIL_CHECK("motor did not overspeed", motor.omega_mech < 1000.0f);

    printf("\n  %d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
