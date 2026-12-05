#ifndef RADIO_H
#define RADIO_H
bool radio_init(void);
bool radio_up(void);
void radio_poll(void);
void radio_retime(void);
void radio_off(void);      // chip off (Wi-Fi only use)   // after a CPU clock change
#endif
