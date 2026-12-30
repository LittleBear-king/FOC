#ifndef FOC_AXIS_H
#define FOC_AXIS_H
#include "foc/ops.h"
#include "foc/spsc.h"
#include "foc/music.h"
typedef enum {FOC_AXIS_IDLE,FOC_AXIS_ARMED,FOC_AXIS_RUN,FOC_AXIS_FAULT,FOC_AXIS_MUSIC} foc_axis_state;
typedef enum {FOC_CMD_STOP,FOC_CMD_ARM,FOC_CMD_RUN,FOC_CMD_CLEAR,FOC_CMD_MUSIC} foc_command_kind;
enum {FOC_FAULT_SAMPLE=1u,FOC_FAULT_BUS=2u,FOC_FAULT_CURRENT=4u,FOC_FAULT_BREAK=8u,
      FOC_FAULT_TIMEOUT=16u,FOC_FAULT_ANGLE=32u,FOC_FAULT_CONTROL=64u,FOC_FAULT_SEQUENCE=128u,FOC_FAULT_PORT=256u,FOC_FAULT_MUSIC=512u,FOC_FAULT_TIME=1024u,FOC_FAULT_EPOCH=2048u,FOC_FAULT_PHASE_SUM=4096u};
typedef struct {
    uint32_t seq,issue_tick,ttl_ticks;foc_command_kind kind;foc_dq reference;
    uint32_t epoch; /* From owner telemetry; never predict the next epoch. */
} foc_command;
typedef struct {
    /* tick: control event; capture_tick: actual ADC/bus sample event;
     * angle_tick: independently qualified angle estimate event, if sensor_valid.
     * Must share the event counter epoch; do not relabel stale values. */
    uint32_t tick,capture_tick,angle_tick;float dt,bus;foc_abc current;foc_ab applied_voltage;
    float theta,omega;bool sensor_valid,sample_valid,hardware_break,music_permit;
} foc_sample;
typedef struct {bool enable;foc_abc duty;foc_ab voltage_model;} foc_output;
typedef enum {FOC_EXEC_UNOBSERVED,FOC_EXEC_DISABLED,FOC_EXEC_STAGED,FOC_EXEC_READ_FAILED,FOC_EXEC_STAGE_FAILED} foc_execution;
typedef struct {
    uint32_t tick,faults,command_seq,telemetry_rejected,command_epoch,sample_seq;
    bool command_seq_valid,sample_valid;
    foc_execution execution;
    foc_axis_state state;foc_dq measured,reference;foc_estimate primary,shadow;foc_output output;
} foc_telemetry;
typedef struct {
    float min_bus,max_bus,current_limit,phase_sum_limit,dt_min,dt_max,margin,min_confidence,max_elec_speed;
    uint32_t max_ttl_ticks,telemetry_decimation;
    foc_modulation modulation;foc_modulate_fn modulate;foc_sincos_fn sincos;
    foc_observer_slot primary,shadow;foc_control_slot controller;
    foc_music *music; /* Optional, prevalidated while disabled; owner-only. */
} foc_axis_config;
typedef struct {
    foc_axis_config cfg;foc_axis_state state;uint32_t faults,last_seq,last_tick,deadline,decim,command_epoch,telemetry_seq,last_reported_faults;
    bool have_seq,have_tick;
    foc_dq reference;
    foc_spsc *commands,*telemetry;
} foc_axis;
/* Initialize exclusively while disabled. Queue buffers are caller-owned and must be freshly initialized;
 * producer/consumer quiescent across boot/reinit. Epoch is local to this boot.
 * The ISR owns axis and plugin state forever after initialization.
 * No direct writes to axis from tasks; post command to its SPSC instead. */
bool foc_axis_init(foc_axis *a,const foc_axis_config *cfg,foc_spsc *cmd,foc_spsc *telemetry);
/* Owner-only, from the same ISR context as step. */
void foc_axis_trip(foc_axis *a,uint32_t faults);
/* Direct step reports software intent only. Platform owner instead plans,
 * completes staging/disable, then publishes exactly once. Neither implies
 * measured gate state or actual PWM application. */
foc_output foc_axis_step(foc_axis *a,const foc_sample *s);
foc_output foc_axis_plan(foc_axis *a,const foc_sample *s,foc_telemetry *snapshot);
void foc_axis_report(foc_axis *a,foc_telemetry *snapshot,foc_execution execution,bool urgent);
#endif
