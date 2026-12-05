#ifndef BTPAD_H
#define BTPAD_H
enum { BTP_OFF, BTP_STARTING, BTP_IDLE, BTP_SCANNING, BTP_CONNECTING, BTP_CONNECTED };
#define BTP_UP      0x01
#define BTP_DOWN    0x02
#define BTP_LEFT    0x04
#define BTP_RIGHT   0x08
#define BTP_FIRE    0x10
#define BTP_SPACE   0x20
#define BTP_F1      0x40
#define BTP_RUNSTOP 0x80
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
#endif
