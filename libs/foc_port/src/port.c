#include "foc/port.h"
bool foc_port_init(foc_port *p,foc_axis *a,const foc_port_ops *io,uint32_t initial){
    if(!p||!a||!io||!io->read_synchronous_sample||!io->stage_pwm||!io->disable)return false;
    *p=(foc_port){.axis=a,.io=*io,.next_tick=initial};p->io.disable(p->io.ctx);return true;
}
void foc_port_adc_irq(foc_port *p){
    foc_sample s={0};uint32_t expected=p->next_tick++;
    if(!p->io.read_synchronous_sample(p->io.ctx,&s)||s.tick!=expected){
        p->io.disable(p->io.ctx);foc_axis_trip(p->axis,FOC_FAULT_PORT|FOC_FAULT_SAMPLE);
        foc_telemetry t={.tick=expected};
        foc_axis_report(p->axis,&t,FOC_EXEC_READ_FAILED,true);return;
    }
    if(s.hardware_break)p->io.disable(p->io.ctx);
    foc_telemetry t;foc_output o=foc_axis_plan(p->axis,&s,&t);
    if(!o.enable){p->io.disable(p->io.ctx);foc_axis_report(p->axis,&t,FOC_EXEC_DISABLED,false);return;}
    if(!p->io.stage_pwm(p->io.ctx,o.duty)){
        p->io.disable(p->io.ctx);foc_axis_trip(p->axis,FOC_FAULT_PORT);
        foc_axis_report(p->axis,&t,FOC_EXEC_STAGE_FAILED,true);return;
    }
    foc_axis_report(p->axis,&t,FOC_EXEC_STAGED,false);
}
