#ifndef BTPAD_H
#define BTPAD_H
#include <stdbool.h>
#include "picoc64_features.h"
enum { BTP_OFF, BTP_STARTING, BTP_IDLE, BTP_SCANNING, BTP_CONNECTING, BTP_CONNECTED };
#define BTP_UP      0x01
#define BTP_DOWN    0x02
#define BTP_LEFT    0x04
#define BTP_RIGHT   0x08
#define BTP_FIRE    0x10
#define BTP_SPACE   0x20
#define BTP_F1      0x40
#define BTP_RUNSTOP 0x80
#define BTP_FIRE2   0x100   // second fire button (B): fire, unless a .cjm maps it
#if PICOC64_BLUETOOTH
bool btpad_start(void);
void btpad_stop(void);
void btpad_pair(void);
void btpad_forget(void);
int btpad_state(void);
bool btpad_started(void);
int btpad_bits(void);
const char *btpad_status(void);
const char *btpad_last_buttons(void);
const char *btpad_axes(void);
const char *btpad_raw(void);      // last raw report bytes     // raw stick/hat values, for the Bluetooth screen
void btpad_service(void);   // from radio_poll
void btpad_flush(void);     // write pending pairing data to SD
#else   // built without Bluetooth: nothing to do
static inline bool btpad_start(void) { return false; }
static inline void btpad_stop(void) {}
static inline void btpad_pair(void) {}
static inline void btpad_forget(void) {}
static inline int btpad_state(void) { return BTP_OFF; }
static inline bool btpad_started(void) { return false; }
static inline int btpad_bits(void) { return 0; }
static inline const char *btpad_status(void) { return "not built in"; }
static inline const char *btpad_last_buttons(void) { return ""; }
static inline const char *btpad_axes(void) { return ""; }
static inline const char *btpad_raw(void) { return ""; }
static inline void btpad_service(void) {}
static inline void btpad_flush(void) {}
#endif
#endif
