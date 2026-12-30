#include "foc/port.h"
#include "foc/control.h"
#include "foc/observer.h"
#include <assert.h>
typedef struct{foc_sample s;unsigned stages,disables;bool read_fail,write_fail;} mock;
static bool read_sample(void *p,foc_sample *s){mock *m=p;*s=m->s;return !m->read_fail;}
static bool stage(void *p,foc_abc d){mock *m=p;assert(d.u>=0&&d.u<=1);m->stages++;return !m->write_fail;}
static void disable(void *p){((mock*)p)->disables++;}
int main(void){
    foc_motor motor={.rs=.2f,.ld=.00015f,.lq=.00015f,.flux=.012f};foc_pi pi;assert(foc_pi_configure(&pi,motor,2000,2000));
    foc_spsc cmd;foc_command buffer[8];assert(foc_spsc_init(&cmd,buffer,sizeof buffer[0],8));
    foc_axis_config c={.min_bus=8,.max_bus=32,.current_limit=12,.phase_sum_limit=.03f,.dt_min=.000045f,.dt_max=.000055f,.margin=.02f,.min_confidence=.7f,.max_elec_speed=4000,.max_ttl_ticks=300,.telemetry_decimation=4,.modulation=FOC_SVPWM,.modulate=foc_modulate,.sincos=foc_libm_sincos,.primary={&FOC_SENSOR_OBSERVER,0},.controller={&FOC_PI_CONTROL,&pi}};
    foc_spsc tele;foc_telemetry ts[16],t;assert(foc_spsc_init(&tele,ts,sizeof ts[0],16));
    c.telemetry_decimation=1;foc_axis a;assert(foc_axis_init(&a,&c,&cmd,&tele));
    mock m={.s={.dt=.00005f,.bus=24,.sample_valid=true,.sensor_valid=true}};foc_port p;foc_port_ops io={&m,read_sample,stage,disable};assert(foc_port_init(&p,&a,&io,0));
    foc_command co={1,0,100,FOC_CMD_ARM,{0,0},0};assert(foc_spsc_push(&cmd,&co));foc_port_adc_irq(&p);assert(m.disables==2&&m.stages==0);
    co=(foc_command){2,1,100,FOC_CMD_RUN,{0,1},0};assert(foc_spsc_push(&cmd,&co));m.s.tick++;m.s.capture_tick=m.s.angle_tick=m.s.tick;foc_port_adc_irq(&p);assert(m.stages==1);assert(foc_spsc_pop(&tele,&t));while(foc_spsc_pop(&tele,&t)){}
    assert(t.execution==FOC_EXEC_STAGED&&t.output.enable&&t.sample_valid);
    m.s.tick++;m.s.capture_tick=m.s.angle_tick=m.s.tick;m.write_fail=true;foc_port_adc_irq(&p);assert(m.stages==2&&a.state==FOC_AXIS_FAULT&&a.faults&FOC_FAULT_PORT);
    assert(foc_spsc_pop(&tele,&t));while(foc_spsc_pop(&tele,&t)){}
    assert(t.tick==m.s.tick&&!t.output.enable&&t.execution==FOC_EXEC_STAGE_FAILED&&(t.faults&FOC_FAULT_PORT));
    m.s.tick++;m.s.capture_tick=m.s.angle_tick=m.s.tick;m.write_fail=false;foc_port_adc_irq(&p);assert(m.stages==2);
    m.s.tick++;m.s.capture_tick=m.s.angle_tick=m.s.tick;m.read_fail=true;foc_port_adc_irq(&p);assert(a.faults&FOC_FAULT_SAMPLE);
    assert(foc_spsc_pop(&tele,&t));while(foc_spsc_pop(&tele,&t)){}
    assert(t.tick==m.s.tick&&!t.output.enable&&t.execution==FOC_EXEC_READ_FAILED&&!t.sample_valid&&(t.faults&FOC_FAULT_SAMPLE));
    /* Independent port epoch: arrival is correct while ADC origin is stale. */
    assert(foc_spsc_init(&cmd,buffer,sizeof buffer[0],8));
    assert(foc_axis_init(&a,&c,&cmd,0));
    m=(mock){.s={.tick=500,.capture_tick=500,.angle_tick=500,.dt=.00005f,.bus=24,.sample_valid=true,.sensor_valid=true}};
    assert(foc_port_init(&p,&a,&io,500));
    co=(foc_command){1,500,100,FOC_CMD_ARM,{0,0},0};assert(foc_spsc_push(&cmd,&co));foc_port_adc_irq(&p);
    m.s.tick=501;m.s.capture_tick=m.s.angle_tick=501;
    co=(foc_command){2,501,100,FOC_CMD_RUN,{0,1},0};assert(foc_spsc_push(&cmd,&co));foc_port_adc_irq(&p);
    assert(m.stages==1);
    m.s.tick=502; /* real capture still 501 */
    foc_port_adc_irq(&p);assert(m.stages==1&&m.disables>=3&&a.state==FOC_AXIS_FAULT&&a.faults&FOC_FAULT_TIME);
}
