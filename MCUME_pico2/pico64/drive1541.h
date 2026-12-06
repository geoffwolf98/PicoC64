#ifndef DRIVE1541_H
#define DRIVE1541_H
#include <stdint.h>
// Processor-level 1541 emulation for drive 8 (adapted from Frodo 4)
void drive1541_enable(bool on);
bool drive1541_enabled(void);
void drive1541_rom_reloaded(void);
void drive1541_reset(void);
void drive1541_disk_changed(void);      // drive 8 image mounted/ejected
void drive1541_run(int cycles);         // advance drive by C64 cycles (only call when drive1541_on)
extern bool drive1541_on;
void drive1541_c64_out(uint8_t pra, uint8_t ddra);  // CIA2 port A/DDR A written
uint8_t drive1541_c64_in(void);         // CLK/DATA input bits 6/7 for $DD00
bool drive1541_led(void);
void drive1541_status(int *track, bool *motor, uint32_t *writes);
bool drive1541_busy(void);
#endif
