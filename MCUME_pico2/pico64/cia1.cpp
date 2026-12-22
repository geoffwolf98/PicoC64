/*
	cia1.cpp - MOS 6526 CIA emulation core and CIA 1 ($DC00)

	Part of PicoC64. The timer, interrupt, serial port and TOD logic is ported from the
	single-cycle 6526 emulation of Frodo 4 (src/CIA_SC.cpp and src/CIA.h),
	Copyright (C) Christian Bauer, licensed under the GNU GPL version 2 or later.
	The keyboard/joystick port glue comes from Teensy64 (Copyright Frank Bösing, 2017, GPL v3).
	PicoC64 changes: plain C structs instead of classes, the CPU's IRQ/NMI lines as flags,
	a bulk fast path for steadily counting timers (so the CIAs need not be stepped every
	cycle), and TOD counted once per video frame (50 Hz).

	This program is free software: you can redistribute it and/or modify it under the terms
	of the GNU General Public License as published by the Free Software Foundation, either
	version 3 of the License, or (at your option) any later version. It is distributed
	WITHOUT ANY WARRANTY; see the file COPYING. Credits: PICOC64.md in the repository root.
*/

#include "cpu.h"
#include "cia1.h"
#include <string.h>

/*
 *  Core (both CIAs)
 */

void cia_reset(tcia &c, int which)
{
	memset(&c, 0, sizeof(c));
	c.which = which;
	c.tod_hr = 1; c.ltc_hr = 1;
	c.ta.latch = c.tb.latch = 0xffff;
	c.tod_halted = 1;
}

uint8_t cia_timer_on_pb(const tcia &c, uint8_t byte)
{
	if (c.cra & 0x02) {		// TA output to PB6
		if ((c.cra & 0x04) ? c.ta.pb_toggle : c.ta.output) byte |= 0x40; else byte &= 0xbf;
	}
	if (c.crb & 0x02) {		// TB output to PB7
		if ((c.crb & 0x04) ? c.tb.pb_toggle : c.tb.output) byte |= 0x80; else byte &= 0x7f;
	}
	return byte;
}

static inline void set_int_flag(tcia &c, uint8_t flag) { c.icr |= flag; }

static inline void check_tod_alarm(tcia &c)
{
	bool match = c.tod_10ths == c.alm_10ths && c.tod_sec == c.alm_sec &&
	             c.tod_min == c.alm_min && c.tod_hr == c.alm_hr;
	if (match && !c.tod_alarm) set_int_flag(c, 4);	// positive edge of the alarm match
	c.tod_alarm = match;
}

// registers 2..15 (the ports are handled by the CIA specific code)
uint8_t cia_read_reg(tcia &c, uint8_t reg)
{
	if (reg == 13) c.fast = 0;
	switch (reg) {
		case 2: return c.R[2];
		case 3: return c.R[3];
		case 4: return c.ta.counter & 0xff;
		case 5: return c.ta.counter >> 8;
		case 6: return c.tb.counter & 0xff;
		case 7: return c.tb.counter >> 8;
		case 8: {
			uint8_t ret = c.tod_latched ? c.ltc_10ths : c.tod_10ths;
			c.tod_latched = 0;
			return ret;
		}
		case 9: return c.tod_latched ? c.ltc_sec : c.tod_sec;
		case 10: return c.tod_latched ? c.ltc_min : c.tod_min;
		case 11:
			if (!c.tod_latched) {
				c.ltc_10ths = c.tod_10ths; c.ltc_sec = c.tod_sec;
				c.ltc_min = c.tod_min; c.ltc_hr = c.tod_hr;
				c.tod_latched = 1;
			}
			return c.ltc_hr;
		case 12: return c.sdr;
		case 13: {
			uint8_t ret = c.icr;
			c.icr &= 0x80;
			c.clear_ir_delay |= 1;	// one cycle delay clearing IR
			c.irq_delay &= ~2;		// but deassert the IRQ/NMI line immediately
			if (c.irq_line) c.irq_clear_time = cia_abs;
			c.irq_line = 0;
			return ret;
		}
		case 14: return c.cra;
		case 15: return c.crb;
	}
	return 0;
}

void cia_write_reg(tcia &c, uint8_t reg, uint8_t byte)
{
	c.fast = 0;
	switch (reg) {
		case 0: case 1: case 2: case 3: c.R[reg] = byte; break;
		case 4:
			c.ta.latch = (c.ta.latch & 0xff00) | byte;
			if (c.ta.load_delay & 4) c.ta.counter = c.ta.latch;	// cut-through while loading
			break;
		case 5:
			c.ta.latch = (c.ta.latch & 0xff) | (byte << 8);
			if (!(c.cra & 1)) { c.ta.load_delay |= 1; c.ta.idle = 0; }	// stopped: load in 2 cycles
			if (c.ta.load_delay & 4) c.ta.counter = c.ta.latch;
			break;
		case 6:
			c.tb.latch = (c.tb.latch & 0xff00) | byte;
			if (c.tb.load_delay & 4) c.tb.counter = c.tb.latch;
			break;
		case 7:
			c.tb.latch = (c.tb.latch & 0xff) | (byte << 8);
			if (!(c.crb & 1)) { c.tb.load_delay |= 1; c.tb.idle = 0; }
			if (c.tb.load_delay & 4) c.tb.counter = c.tb.latch;
			break;
		case 8:
			byte &= 0x0f;
			if (c.crb & 0x80) {
				if (c.alm_10ths != byte) check_tod_alarm(c);
				c.alm_10ths = byte;
			} else {
				if (c.tod_10ths != byte) check_tod_alarm(c);
				c.tod_10ths = byte;
				c.tod_halted = 0;
			}
			check_tod_alarm(c);
			break;
		case 9:
			byte &= 0x7f;
			if (c.crb & 0x80) c.alm_sec = byte; else c.tod_sec = byte;
			check_tod_alarm(c);
			break;
		case 10:
			byte &= 0x7f;
			if (c.crb & 0x80) c.alm_min = byte; else c.tod_min = byte;
			check_tod_alarm(c);
			break;
		case 11:
			byte &= 0x9f;
			if ((byte & 0x1f) == 0x12) byte ^= 0x80;	// writing 12 inverts AM/PM
			if (c.crb & 0x80) c.alm_hr = byte;
			else { c.tod_hr = byte; c.tod_halted = 1; c.tod_counter = 0; }
			check_tod_alarm(c);
			break;
		case 12:
			c.sdr = byte;
			if ((c.cra & 0x40) && c.sdr_shift_counter == 0) c.sdr_shift_counter = 15;
			break;
		case 13:
			if (byte & 0x80) c.int_mask |= byte & 0x1f;
			else c.int_mask &= ~byte;
			if ((c.icr & c.int_mask) == 0 && (c.clear_ir_delay & 4)) {	// ICR read in previous cycle
				c.set_ir_delay &= ~2;	// cancel pending interrupt
				c.irq_delay &= ~2;
			}
			break;
		case 14:
			if ((c.cra & 1) == 0 && (byte & 1) != 0) c.ta.pb_toggle = 1;	// start resets PB toggle
			c.cra = byte;
			if (c.cra & 0x10) { c.cra &= ~0x10; c.ta.load_delay |= 1; }		// force load
			if ((c.cra & 0x40) == 0) c.sdr_shift_counter = 0;
			c.ta.idle = 0;
			break;
		case 15:
			if ((c.crb & 1) == 0 && (byte & 1) != 0) c.tb.pb_toggle = 1;
			c.crb = byte;
			if (c.crb & 0x10) { c.crb &= ~0x10; c.tb.load_delay |= 1; }
			c.tb.idle = 0;
			break;
	}
}

static inline void emulate_timer(tciatimer &t, uint8_t &cr, bool input)
{
	if (input && (cr & 1)) t.count_delay |= 1;	// started and input active
	if (cr & 8) t.oneshot_delay |= 1;			// one-shot
	if (t.count_delay & 4) --t.counter;			// two cycles delay
	t.output = 0;
	if (t.counter == 0 && (t.count_delay & 2)) {
		t.output = 1;
		t.pb_toggle = !t.pb_toggle;
		if (t.oneshot_delay & 3) {				// stop in one-shot mode
			cr &= ~1;
			t.count_delay &= ~1;
		}
		t.load_delay |= 4;						// reload immediately
	}
	if (t.load_delay & 4) {						// two cycles delay
		t.counter = t.latch;
		t.count_delay &= ~2;					// skip counting in the next cycle
	}
}

static void cia_cycle(tcia &c, uint32_t now)
{
	if (!c.ta.idle) {
		c.ta.count_delay <<= 1; c.ta.load_delay <<= 1; c.ta.oneshot_delay <<= 1;
		emulate_timer(c.ta, c.cra, (c.cra & 0x20) == 0);	// count Phi2
		if (c.ta.output) {
			set_int_flag(c, 1);
			if ((c.cra & 0x40) && c.sdr_shift_counter > 0) {	// serial port output
				if (--c.sdr_shift_counter == 0) set_int_flag(c, 8);
			}
			if (c.crb & 0x40) c.tb.idle = 0;	// wake timer B when it counts timer A
		}
		if ((c.ta.count_delay | c.ta.load_delay) == 0) c.ta.idle = 1;
	}

	bool tb_bug = c.trigger_tb_bug;
	c.trigger_tb_bug = 0;

	if (!c.tb.idle) {
		c.tb.count_delay <<= 1; c.tb.load_delay <<= 1; c.tb.oneshot_delay <<= 1;
		bool in;
		switch (c.crb & 0x60) {
			case 0x00: in = true; break;			// Phi2
			case 0x20: in = false; break;			// CNT (nothing connected)
			default: in = c.ta.output; break;		// timer A underflows
		}
		emulate_timer(c.tb, c.crb, in);
		if (c.tb.output) {
			set_int_flag(c, 2);
			if (c.clear_ir_delay & 1) c.trigger_tb_bug = 1;	// ICR read in previous cycle (HW bug)
		}
		if ((c.tb.count_delay | c.tb.load_delay) == 0) c.tb.idle = 1;
	}

	if (c.icr & c.int_mask) { c.set_ir_delay |= 1; c.irq_delay |= 1; }
	if (c.clear_ir_delay & 2) {			// one cycle delay clearing IR
		if (tb_bug) c.icr &= ~2;
		c.icr &= 0x7f;
	}
	if (c.set_ir_delay & 2) c.icr |= 0x80;	// one cycle delay setting IR
	if ((c.irq_delay & 2) && !c.irq_line) { c.irq_line = c.irq_edge = 1; c.irq_time = now; }	// one cycle delay
	c.set_ir_delay <<= 1; c.clear_ir_delay <<= 1; c.irq_delay <<= 1;
}

// Cycles that can be skipped in one go: both timers idle or counting Phi2 in a steady
// state, no interrupt delay in flight. Returns 0 if the next cycle must be stepped.
static inline int steady_cycles(const tcia &c, int n)
{
	// only the low bits of the delay lines are ever looked at: older history is ignored, so a
	// program that keeps polling $DC0D/$DD0D or a fast timer gets back here in 3 cycles, not 8
	if ((c.clear_ir_delay & 7) | c.trigger_tb_bug) return 0;
	if (c.icr & c.int_mask) {
		// an interrupt left pending: every cycle sets bit 0 of the delay lines and shifts it on,
		// so between cycles bit 1 is set, and nothing changes but the timers
		if (!(c.set_ir_delay & 2) || !(c.irq_delay & 2) || !(c.icr & 0x80) || !c.irq_line) return 0;
	} else if ((c.set_ir_delay | c.irq_delay) & 3) return 0;

	int k = n;
	if (!c.ta.idle) {
		if ((c.cra & 0x21) != 0x01 || (c.ta.count_delay & 3) != 3 || (c.ta.load_delay & 7) ||
		    (c.ta.oneshot_delay & 1) != ((c.cra >> 3) & 1)) return 0;
		if (c.ta.counter <= 1) return 0;
		if (k > c.ta.counter - 1) k = c.ta.counter - 1;
	}
	if (!c.tb.idle) {
		if ((c.crb & 0x61) != 0x01 || (c.tb.count_delay & 3) != 3 || (c.tb.load_delay & 7) ||
		    (c.tb.oneshot_delay & 1) != ((c.crb >> 3) & 1)) return 0;
		if (c.tb.counter <= 1) return 0;
		if (k > c.tb.counter - 1) k = c.tb.counter - 1;
	}
	return k;
}

void cia_run(tcia &c, int n)
{
	uint32_t now = cia_win;
	while (n > 0) {
		if (c.fast > 0) {				// steady: count down in bulk
			int k = n < c.fast ? n : c.fast;
			if (!c.ta.idle) c.ta.counter -= k;
			if (!c.tb.idle) c.tb.counter -= k;
			c.ta.output = c.tb.output = 0;
			c.fast -= k; n -= k; now += k;
			continue;
		}
		int k = steady_cycles(c, 0x40000000);
		if (k > 0) { c.fast = k; continue; }
		cia_cycle(c, ++now);
		n--;
	}
}

void cia_count_tod(tcia &c)
{
	if (c.tod_halted) return;
	unsigned cmp = (c.cra & 0x80) ? 4 : 5;		// 50 Hz input: 50 or 60 Hz TOD setting
	if (c.tod_counter != cmp) {
		if (++c.tod_counter > 5) c.tod_counter = 0;
		return;
	}
	c.tod_counter = 0;
	uint8_t lo, hi;
	c.tod_10ths = (c.tod_10ths + 1) & 0x0f;
	if (c.tod_10ths == 10) {
		c.tod_10ths = 0;
		lo = (c.tod_sec + 1) & 0x0f; hi = c.tod_sec >> 4;
		if (lo == 10) { lo = 0; hi = (hi + 1) & 0x07; }
		if (hi == 6) {
			c.tod_sec = 0;
			lo = (c.tod_min + 1) & 0x0f; hi = c.tod_min >> 4;
			if (lo == 10) { lo = 0; hi = (hi + 1) & 0x07; }
			if (hi == 6) {
				c.tod_min = 0;
				lo = (c.tod_hr + 1) & 0x0f; hi = (c.tod_hr >> 4) & 1;
				if (((hi << 4) | lo) == 10) { lo = 0; hi = (hi + 1) & 1; }
				c.tod_hr = (c.tod_hr & 0x80) | (hi << 4) | lo;
				if ((c.tod_hr & 0x1f) == 0x13) c.tod_hr = (c.tod_hr & 0x80) | 1;	// 12 -> 1
				else if ((c.tod_hr & 0x1f) == 0x12) c.tod_hr ^= 0x80;			// 11 -> 12 flips AM/PM
			} else c.tod_min = (hi << 4) | lo;
		} else c.tod_sec = (hi << 4) | lo;
	}
	check_tod_alarm(c);
}

/*
 *  CIA 1: keyboard and joysticks, IRQ
 */

uint8_t cia1PORTA(void);	// c64.cpp: keyboard matrix and joysticks
uint8_t cia1PORTB(void);

void cia1_clock(int clk) { cia_run(cpu.cia1, clk); }

void cia1_write(uint32_t address, uint8_t value)
{
	cia_access_sync();
	cia_write_reg(cpu.cia1, address & 0x0f, value);
}

uint8_t cia1_read(uint32_t address)
{
	cia_access_sync();
	address &= 0x0f;
	switch (address) {
		case 0: return cia1PORTA();
		case 1: {
			uint8_t v = cia1PORTB();
			if ((cpu.cia1.cra | cpu.cia1.crb) & 0x02) v = cia_timer_on_pb(cpu.cia1, v);
			return v;
		}
		default: return cia_read_reg(cpu.cia1, address);
	}
}

void resetCia1(void) { cia_reset(cpu.cia1, 1); }

void cia_tod_tick(void)
{
	cia_count_tod(cpu.cia1);
	cia_count_tod(cpu.cia2);
}
