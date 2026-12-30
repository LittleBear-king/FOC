#ifndef FOC_MUSIC_H
#define FOC_MUSIC_H
#include "foc/math.h"
#include <stdint.h>
#define FOC_MUSIC_MAX_NOTES 256u
/* Frequency 0 denotes rest; duration is in nominal current-loop ticks.
 * Notes are caller-owned immutable validated data, never parsed in ISR. */
typedef struct {float frequency_hz,peak_current_a;uint32_t ticks;} foc_note;
typedef struct {
    const foc_note *notes;uint32_t count,attack_ticks,rate_hz,max_total_ticks;
    float current_cap,measured_current_cap,max_frequency_hz,max_elec_speed,max_angle_drift,max_q_current;
} foc_music_config;
typedef struct {
    foc_music_config cfg;uint32_t index,tick;float phase,anchor_theta;bool playing;
} foc_music;
typedef enum {FOC_MUSIC_INVALID,FOC_MUSIC_ACTIVE,FOC_MUSIC_DONE} foc_music_status;
bool foc_music_init(foc_music *m,const foc_music_config *c);
bool foc_music_start(foc_music *m,float theta);
void foc_music_stop(foc_music *m);
bool foc_music_guard(const foc_music *m,float theta,float omega,foc_dq measured,bool external_permit);
foc_music_status foc_music_next(foc_music *m,float dt,foc_dq *reference);
#endif
