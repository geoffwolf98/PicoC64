/*
	cia2.cpp - CIA 2 ($DD00): VIC bank, IEC bus, NMI

	Part of PicoC64. Uses the 6526 core in cia1.cpp (ported from Frodo 4's single-cycle CIA,
	Copyright (C) Christian Bauer, GPL v2 or later). Port glue after Teensy64 (Copyright
	Frank Bösing, 2017, GPL v3) and Frodo's MOS6526_2.

	This program is free software: you can redistribute it and/or modify it under the terms
	of the GNU General Public License as published by the Free Software Foundation, either
	version 3 of the License, or (at your option) any later version. It is distributed
	WITHOUT ANY WARRANTY; see the file COPYING. Credits: PICOC64.md in the repository root.
*/

#include "Teensy64.h"
#include "drive1541.h"
#include "cpu.h"
#include "cia2.h"
#include <string.h>

void vic_adrchange(void);

// Port A pins changed: VIC bank (PA0/1, inverted) and the IEC lines
static void cia2_port_a(void)
{
	uint8_t pra = cpu.cia2.R[0], ddra = cpu.cia2.R[2];
	uint8_t out = pra | ~ddra;					// inputs are pulled high
	WRITE_ATN_CLK_DATA(out);
	cpu.vic.bank = ((~out) & 0x03) * 16384;
	vic_adrchange();
	drive1541_c64_out(pra, ddra);
}

void cia2_clock(int clk) { cia_run(cpu.cia2, clk); }

void cia2_write(uint32_t address, uint8_t value)
{
	cia_access_sync();
	address &= 0x0f;
	cia_write_reg(cpu.cia2, address, value);
	if (address == 0 || address == 2) cia2_port_a();
}

uint8_t cia2_read(uint32_t address)
{
	cia_access_sync();
	address &= 0x0f;
	switch (address) {
		case 0:	// IEC CLK/DATA in on bits 6/7
			return (cpu.cia2.R[0] & 0x3f) | READ_CLK_DATA() | drive1541_c64_in();
		case 1: {	// user port: nothing connected
			uint8_t v = (cpu.cia2.R[1] & cpu.cia2.R[3]) | ~cpu.cia2.R[3];
			if ((cpu.cia2.cra | cpu.cia2.crb) & 0x02) v = cia_timer_on_pb(cpu.cia2, v);
			return v;
		}
		default: return cia_read_reg(cpu.cia2, address);
	}
}

void resetCia2(void)
{
	cia_reset(cpu.cia2, 2);
	cia2_port_a();
}
