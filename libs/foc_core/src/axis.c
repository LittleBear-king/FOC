#include "foc/axis.h"
#include <math.h>
static const foc_output OFF={false,{.5f,.5f,.5f},{0,0}};
static bool finite_positive(float x){return isfinite(x)&&x>0;}
static bool forward(uint32_t a,uint32_t b){uint32_t d=a-b;return d&&d<0x80000000u;}
/* Only used with both ends quiescent, before publishing the owner. */
static bool empty(const foc_spsc *q){
    return atomic_load_explicit(&q->read_index,memory_order_relaxed)==
           atomic_load_explicit(&q->write_index,memory_order_relaxed);
}
static void reset(foc_axis *a){
    if(a->cfg.primary.ops->reset)a->cfg.primary.ops->reset(a->cfg.primary.ctx);
    if(a->cfg.shadow.ops&&a->cfg.shadow.ops->reset)a->cfg.shadow.ops->reset(a->cfg.shadow.ctx);
    if(a->cfg.controller.ops->reset)a->cfg.controller.ops->reset(a->cfg.controller.ctx);
    a->reference=(foc_dq){0,0};
    if(a->cfg.music)foc_music_stop(a->cfg.music);
}
bool foc_axis_init(foc_axis *a,const foc_axis_config *c,foc_spsc *cmd,foc_spsc *telemetry){
    if(!a||!c||!cmd||cmd->item_size!=sizeof(foc_command)||!empty(cmd)||
       (telemetry&&(telemetry->item_size!=sizeof(foc_telemetry)||!empty(telemetry)))||
       !c->primary.ops||!c->primary.ops->step||!c->controller.ops||!c->controller.ops->step||!c->sincos||!c->modulate||
       (c->shadow.ops&&(!c->shadow.ops->step||(c->shadow.ctx&&c->shadow.ctx==c->primary.ctx)))||
       !finite_positive(c->min_bus)||!finite_positive(c->max_bus)||c->max_bus<=c->min_bus||
       !finite_positive(c->current_limit)||!finite_positive(c->phase_sum_limit)||!finite_positive(c->dt_min)||!finite_positive(c->dt_max)||c->dt_max<c->dt_min||
       !isfinite(c->margin)||c->margin<0||c->margin>=.5f||!finite_positive(c->max_elec_speed)||
       !isfinite(c->min_confidence)||c->min_confidence<0||c->min_confidence>1||
       (c->music&&(!c->music->cfg.notes||!c->music->cfg.rate_hz||c->music->cfg.current_cap>c->current_limit||!finite_positive(c->music->cfg.measured_current_cap)||c->music->cfg.measured_current_cap>c->current_limit||1.0f/(float)c->music->cfg.rate_hz<c->dt_min||1.0f/(float)c->music->cfg.rate_hz>c->dt_max))||
       !c->max_ttl_ticks||c->max_ttl_ticks>=0x80000000u||!c->telemetry_decimation)return false;
    *a=(foc_axis){.cfg=*c,.commands=cmd,.telemetry=telemetry};reset(a);return true;
}
static uint32_t sample_fault(const foc_axis *a,const foc_sample *s){
    uint32_t f=0;const foc_axis_config *c=&a->cfg;
    if(s->capture_tick!=s->tick||(s->sensor_valid&&s->angle_tick!=s->capture_tick))f|=FOC_FAULT_TIME;
    if(!s->sample_valid||!isfinite(s->dt)||s->dt<c->dt_min||s->dt>c->dt_max||!foc_finite_ab(s->applied_voltage))f|=FOC_FAULT_SAMPLE;
    if(!isfinite(s->bus)||s->bus<c->min_bus||s->bus>c->max_bus)f|=FOC_FAULT_BUS;
    if(!isfinite(s->current.u)||!isfinite(s->current.v)||!isfinite(s->current.w)||
       fabsf(s->current.u)>c->current_limit||fabsf(s->current.v)>c->current_limit||fabsf(s->current.w)>c->current_limit)f|=FOC_FAULT_CURRENT;
    float phase_sum=s->current.u+s->current.v+s->current.w;
    if(!isfinite(phase_sum)||fabsf(phase_sum)>c->phase_sum_limit)f|=FOC_FAULT_PHASE_SUM;
    if(s->hardware_break)f|=FOC_FAULT_BREAK;
    if(a->have_tick&&s->tick!=a->last_tick+1u)f|=FOC_FAULT_SEQUENCE;
    return f;
}
/* Owner-only command fence. The reserved maximum epoch permanently disables
 * this instance rather than making an old generation valid after wrap. */
static void fence(foc_axis *a){
    reset(a);a->have_seq=false;a->last_seq=0;
    if(a->command_epoch<UINT32_MAX)++a->command_epoch;
    if(a->command_epoch==UINT32_MAX){a->faults|=FOC_FAULT_EPOCH;a->state=FOC_AXIS_FAULT;}
}
static void latch(foc_axis *a,uint32_t fault){
    if(a->state!=FOC_AXIS_FAULT)fence(a);
    a->faults|=fault;a->state=FOC_AXIS_FAULT;
}
void foc_axis_trip(foc_axis *a,uint32_t faults){if(a&&faults)latch(a,faults);}
static void apply_command(foc_axis *a,const foc_sample *s,uint32_t fault){
    foc_command c;if(!foc_spsc_pop(a->commands,&c))return; /* bounded one command per control tick */
    if(c.kind==FOC_CMD_STOP){
        /* STOP is intentionally independent of epoch, sequence and lease. */
        if(a->state!=FOC_AXIS_FAULT)a->state=FOC_AXIS_IDLE;
        fence(a);return;
    }
    if(c.epoch!=a->command_epoch||a->command_epoch==UINT32_MAX||
       (a->have_seq&&!forward(c.seq,a->last_seq))||!c.ttl_ticks||c.ttl_ticks>a->cfg.max_ttl_ticks||
       s->tick-c.issue_tick>=c.ttl_ticks)return;
    a->last_seq=c.seq;a->have_seq=true;
    if(fault)return;
    if(c.kind==FOC_CMD_CLEAR&&a->state==FOC_AXIS_FAULT){a->faults=0;a->state=FOC_AXIS_IDLE;fence(a);return;}
    if(c.kind==FOC_CMD_ARM&&a->state==FOC_AXIS_IDLE){a->state=FOC_AXIS_ARMED;a->deadline=c.issue_tick+c.ttl_ticks;reset(a);return;}
    if(c.kind==FOC_CMD_MUSIC&&a->cfg.music){
        if(a->state==FOC_AXIS_ARMED){
            /* Only an externally observed rotor and explicit platform permit. */
            if(!s->sensor_valid||!s->music_permit||!isfinite(s->omega)||fabsf(s->omega)>a->cfg.music->cfg.max_elec_speed||
               !foc_music_start(a->cfg.music,s->theta)){latch(a,FOC_FAULT_MUSIC);return;}
            a->state=FOC_AXIS_MUSIC;
        }
        if(a->state==FOC_AXIS_MUSIC)a->deadline=c.issue_tick+c.ttl_ticks;
        return;
    }
    if(c.kind==FOC_CMD_RUN&&(a->state==FOC_AXIS_ARMED||a->state==FOC_AXIS_RUN)&&
       foc_finite_dq(c.reference)&&hypotf(c.reference.d,c.reference.q)<=a->cfg.current_limit){
        a->reference=c.reference;a->deadline=c.issue_tick+c.ttl_ticks;a->state=FOC_AXIS_RUN;
    }
}
static bool estimate_ok(foc_estimate e,const foc_axis_config *c){
    return e.valid&&isfinite(e.theta)&&isfinite(e.omega)&&isfinite(e.confidence)&&e.confidence>=c->min_confidence&&e.confidence<=1&&fabsf(e.omega)<=c->max_elec_speed;
}
foc_output foc_axis_plan(foc_axis *a,const foc_sample *s,foc_telemetry *snapshot){
    if(!a||!s||!snapshot)return OFF;
    uint32_t f=sample_fault(a,s);bool sample_valid=f==0;a->last_tick=s->tick;a->have_tick=true;
    /* Deadline is exclusive: invalidate the old authorization BEFORE consuming
     * any queued command, including a RUN or MUSIC renewal at equality. */
    if((a->state==FOC_AXIS_RUN||a->state==FOC_AXIS_ARMED||a->state==FOC_AXIS_MUSIC)&&!forward(a->deadline,s->tick))f|=FOC_FAULT_TIMEOUT;
    if(f)latch(a,f);
    apply_command(a,s,f);
    foc_telemetry t={.tick=s->tick,.sample_valid=sample_valid,.output=OFF};
    if(!f&&a->state!=FOC_AXIS_FAULT){
        foc_observation in={.applied_voltage=s->applied_voltage,.current=foc_clarke(s->current),.dt=s->dt,.bus=s->bus,.sensor_theta=s->theta,.sensor_omega=s->omega,.sensor_valid=s->sensor_valid};
        if(a->cfg.shadow.ops&&!a->cfg.shadow.ops->step(a->cfg.shadow.ctx,&in,&t.shadow))t.shadow.valid=false;
        bool obs=a->cfg.primary.ops->step(a->cfg.primary.ctx,&in,&t.primary)&&estimate_ok(t.primary,&a->cfg);
        if(obs){
            float sn,cs;a->cfg.sincos(t.primary.theta,&sn,&cs);
            t.measured=foc_park(in.current,sn,cs);
            if(a->state==FOC_AXIS_MUSIC){
                /* Require actual sensor angle. A high-confidence sensorless result
                 * is not sufficient to hold a stationary rotor. */
                if(!s->sensor_valid||!isfinite(s->theta)||fabsf(foc_wrap_pi(t.primary.theta-s->theta))>.02f||
                   !foc_music_guard(a->cfg.music,s->theta,s->omega,t.measured,s->music_permit))latch(a,FOC_FAULT_MUSIC);
                else{
                    foc_music_status st=foc_music_next(a->cfg.music,s->dt,&a->reference);
                    if(st==FOC_MUSIC_DONE){a->state=FOC_AXIS_IDLE;fence(a);}
                    else if(st==FOC_MUSIC_INVALID)latch(a,FOC_FAULT_MUSIC);
                }
            }
            if(a->state==FOC_AXIS_RUN||a->state==FOC_AXIS_MUSIC){
                foc_control_input ci={a->reference,t.measured,s->dt,t.primary.omega,s->bus*FOC_INV_SQRT3*(1-2*a->cfg.margin),s->applied_voltage,sn,cs};
                foc_dq v;foc_modulation_result mod;
                if(!isfinite(sn)||!isfinite(cs)||fabsf(sn*sn+cs*cs-1)>.01f||!foc_finite_dq(t.measured)||!a->cfg.controller.ops->step(a->cfg.controller.ctx,&ci,&v)||
                   !foc_finite_dq(v)||!a->cfg.modulate(foc_inverse_park(v,sn,cs),s->bus,a->cfg.margin,a->cfg.modulation,&mod)||
                   !foc_finite_ab(mod.applied)||!isfinite(mod.duty.u)||!isfinite(mod.duty.v)||!isfinite(mod.duty.w)||
                   mod.duty.u<a->cfg.margin||mod.duty.v<a->cfg.margin||mod.duty.w<a->cfg.margin||
                   mod.duty.u>1-a->cfg.margin||mod.duty.v>1-a->cfg.margin||mod.duty.w>1-a->cfg.margin)latch(a,FOC_FAULT_CONTROL);
                else t.output=(foc_output){true,mod.duty,mod.applied};
            }
        }else if(a->state==FOC_AXIS_RUN||a->state==FOC_AXIS_MUSIC)latch(a,FOC_FAULT_ANGLE);
    }
    *snapshot=t;return t.output;
}
void foc_axis_report(foc_axis *a,foc_telemetry *t,foc_execution execution,bool urgent){
    if(!a||!t)return;
    t->state=a->state;t->faults=a->faults;t->reference=a->reference;
    t->command_epoch=a->command_epoch;t->command_seq=a->last_seq;t->command_seq_valid=a->have_seq;
    t->execution=execution;
    if(a->state==FOC_AXIS_FAULT||(execution!=FOC_EXEC_STAGED&&execution!=FOC_EXEC_UNOBSERVED))t->output=OFF;
    if(a->telemetry&&(++a->decim>=a->cfg.telemetry_decimation||urgent||a->faults!=a->last_reported_faults)){
        a->decim=0;t->sample_seq=a->telemetry_seq++;t->telemetry_rejected=foc_spsc_rejected(a->telemetry);
        a->last_reported_faults=a->faults;(void)foc_spsc_push(a->telemetry,t);
    }
}
foc_output foc_axis_step(foc_axis *a,const foc_sample *s){
    if(!a||!s)return OFF;
    foc_telemetry t;foc_output out=foc_axis_plan(a,s,&t);
    foc_axis_report(a,&t,FOC_EXEC_UNOBSERVED,false);return out;
}
