#ifndef RADIO_H
#define RADIO_H
#include <stdbool.h>
#include "picoc64_features.h"
#if PICOC64_RADIO
bool radio_init(void);
bool radio_up(void);
void radio_poll(void);
void radio_retime(void);
void radio_off(void);      // chip off (Wi-Fi only use)   // after a CPU clock change
#else   // built without Wi-Fi and Bluetooth: the CYW43 is never started
static inline bool radio_init(void) { return false; }
static inline bool radio_up(void) { return false; }
static inline void radio_poll(void) {}
static inline void radio_retime(void) {}
static inline void radio_off(void) {}
#endif
#endif
