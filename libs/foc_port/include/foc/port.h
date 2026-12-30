#ifndef FOC_PORT_H
#define FOC_PORT_H
#include "foc/axis.h"
/* board driver contract; all callbacks bounded, IRQ-safe, no lock/RTOS call.
 * disable invokes the real timer/gate-disable route, not 50% duty.
 * On failure, caller must not re-enable in any other path. */
typedef struct {
    void *ctx;
    bool (*read_synchronous_sample)(void *ctx,foc_sample *sample);
    bool (*stage_pwm)(void *ctx,foc_abc duty);
    void (*disable)(void *ctx);
} foc_port_ops;
typedef struct {foc_axis *axis;foc_port_ops io;uint32_t next_tick;} foc_port;
bool foc_port_init(foc_port *p,foc_axis *axis,const foc_port_ops *io,uint32_t initial_tick);
void foc_port_adc_irq(foc_port *p);
#endif
