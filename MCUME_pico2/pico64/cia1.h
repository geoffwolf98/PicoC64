#ifndef Teensy64_cia1_h_
#define Teensy64_cia1_h_
// PicoC64: MOS 6526 CIA emulation. The timer, interrupt, serial and TOD logic is a port of
// the single-cycle CIA of Frodo 4 (CIA_SC.cpp / CIA.h, Copyright (C) Christian Bauer, GPL v2
// or later), with a bulk fast path for steadily counting timers. It replaces Teensy64's
// approximate CIA. See cia1.cpp.
#include <stdint.h>

struct tciatimer {
	uint16_t counter, latch;
	uint8_t pb_toggle, idle, output;
	uint8_t count_delay, load_delay, oneshot_delay;	// delay lines (bit n = n cycles ago)
};

struct tcia {
	uint8_t R[4];				// PRA, PRB, DDRA, DDRB (R[] kept: the keyboard code reads it)
	uint8_t tod_10ths, tod_sec, tod_min, tod_hr;	// BCD, bit 7 of hours = PM
	uint8_t ltc_10ths, ltc_sec, ltc_min, ltc_hr;
	uint8_t alm_10ths, alm_sec, alm_min, alm_hr;
	uint8_t sdr, icr, cra, crb, int_mask;
	tciatimer ta, tb;
	uint8_t tod_counter, tod_halted, tod_latched, tod_alarm;
	uint8_t sdr_shift_counter, set_ir_delay, clear_ir_delay, irq_delay, trigger_tb_bug;
	uint8_t irq_line;			// CIA1: IRQ, CIA2: NMI output
	uint8_t irq_edge;			// line went active and the CPU has not taken it yet (NMI is edge triggered)
	uint8_t which;				// 1 or 2
	int32_t fast;				// cycles that may still be run in bulk (0: re-evaluate)
	uint32_t irq_time;			// cycle (cia_abs numbering) the line last went active
	uint32_t irq_clear_time;	// cycle an ICR read last deasserted an active line
};

extern uint32_t cia_abs;		// cycles processed so far (cpu.cpp)
extern uint32_t cia_win;		// cia_abs at the start of the current cia_run window

// shared core (cia1.cpp)
void cia_reset(tcia &c, int which);
uint8_t cia_read_reg(tcia &c, uint8_t reg);
void cia_write_reg(tcia &c, uint8_t reg, uint8_t byte);
void cia_run(tcia &c, int cycles);
void cia_count_tod(tcia &c);
uint8_t cia_timer_on_pb(const tcia &c, uint8_t byte);
void cia_access_sync(void);		// cpu.cpp: bring both CIAs up to the current bus cycle

void cia1_clock(int clk) __attribute__ ((hot));
void cia1_write(uint32_t address, uint8_t value) __attribute__ ((hot));
uint8_t cia1_read(uint32_t address) __attribute__ ((hot));
void resetCia1(void);
void cia_tod_tick(void);		// 50 Hz (once per frame)

#endif
