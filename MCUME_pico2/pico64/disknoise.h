#ifndef DISKNOISE_H
#define DISKNOISE_H
#include <stdint.h>
// PicoC64: 1541 noises (motor, head steps, the knock against the track 1 stop), for the true drive.
// drive1541.cpp reports what the mechanism does on core 0; core 1 makes the sound and mixes it
// in after the SID, so nothing the C64 can see is affected.
enum { DN_STEP = 1, DN_KNOCK, DN_MOTOR_ON, DN_MOTOR_OFF };
extern volatile uint8_t disknoise_level;                 // 0 off, 1 quiet, 2 loud
void disknoise_event(uint8_t what);                      // core 0
void disknoise_mix(int16_t *buf, int n);                 // core 1, after playSID.update
#endif
