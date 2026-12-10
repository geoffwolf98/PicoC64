// savestate.cpp - C64 save states on the SD card (c64/STATEn.C64S)
//
// Saves the whole emulated machine (CPU, 64K RAM, colour RAM, VIC, CIAs, SID
// registers). Pointers inside the state are stored as offsets and rebuilt on
// load, so states survive firmware rebuilds as long as the state layout
// (sizeof) is unchanged.
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
// Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
#include "cart.h"
#include <string.h>
#include <stddef.h>
#include <stdio.h>
#include "cpu.h"
#include "roms.h"
#include "savestate.h"
#include "c64.h"
#include "reSID.h"
extern "C" {
#include "ff.h"
}
extern rarray_t PLA_READ[8];
extern warray_t PLA_WRITE[8];
extern uint8_t sid_shadow[32];
extern AudioPlaySID playSID;

#define MAGIC 0x53343643u   // "C64S"

struct state_hdr {
    uint32_t magic, version, cpu_size;
    int32_t charset_base, charset, bitmap;   // offsets: >=0 RAM, <0 -(1+char ROM offset), INT32_MIN null
    uint8_t pla_index;
    uint8_t sid[32];
    uint8_t ntsc;                            // in what was padding: 0 (PAL) in older files
};
static_assert(sizeof(state_hdr) == 60, "state file header size changed: old states would not load");

static int32_t enc_ptr(uint8_t *p) {
    if (!p) return INT32_MIN;
    if (p >= cpu.RAM && p < cpu.RAM + sizeof(cpu.RAM)) return (int32_t)(p - cpu.RAM);
    const uint8_t *c = (const uint8_t *)rom_characters;
    if (p >= c && p < c + 4096) return -1 - (int32_t)(p - c);
    return INT32_MIN;
}
static uint8_t *dec_ptr(int32_t v) {
    if (v == INT32_MIN) return nullptr;
    if (v >= 0) return cpu.RAM + v;
    return (uint8_t *)rom_characters + (-1 - v);
}

static void path_for(int slot, char *out, int len) { snprintf(out, len, "c64/STATE%d.C64S", slot); }

bool state_exists(int slot) {
    char p[32]; path_for(slot, p, sizeof(p));
    FILINFO fi;
    return f_stat(p, &fi) == FR_OK;
}

bool state_save(int slot) {
    char p[32]; path_for(slot, p, sizeof(p));
    state_hdr h;
    memset(&h, 0, sizeof(h));
    h.magic = MAGIC; h.version = 1; h.cpu_size = sizeof(cpu);
    h.charset_base = enc_ptr(cpu.vic.charsetPtrBase);
    h.charset = enc_ptr(cpu.vic.charsetPtr);
    h.bitmap = enc_ptr(cpu.vic.bitmapPtr);
    h.pla_index = 7;
    for (int i = 0; i < 8; i++) if ((void *)cpu.plamap_r == (void *)&PLA_READ[i]) h.pla_index = i;
    memcpy(h.sid, sid_shadow, 32);
    h.ntsc = vic_ntsc ? 1 : 0;
    FIL f; UINT n;
    if (f_open(&f, p, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;
    bool ok = f_write(&f, &h, sizeof(h), &n) == FR_OK && n == sizeof(h)
           && f_write(&f, &cpu, sizeof(cpu), &n) == FR_OK && n == sizeof(cpu);
    f_close(&f);
    return ok;
}

bool state_load(int slot) {
    char p[32]; path_for(slot, p, sizeof(p));
    FIL f; UINT n;
    state_hdr h;
    if (f_open(&f, p, FA_READ) != FR_OK) return false;
    if (f_read(&f, &h, sizeof(h), &n) != FR_OK || n != sizeof(h) || h.magic != MAGIC || h.cpu_size != sizeof(cpu)) {
        f_close(&f); return false;
    }
    // keep the live line timer object; everything else comes from the file
    static uint8_t timer_keep[sizeof(cpu.vic.lineClock)];
    memcpy(timer_keep, &cpu.vic.lineClock, sizeof(timer_keep));
    bool ok = f_read(&f, &cpu, sizeof(cpu), &n) == FR_OK && n == sizeof(cpu);
    f_close(&f);
    memcpy(&cpu.vic.lineClock, timer_keep, sizeof(timer_keep));
    if (!ok) return false;
    cpu.vic.charsetPtrBase = dec_ptr(h.charset_base);
    cpu.vic.charsetPtr = dec_ptr(h.charset);
    cpu.vic.bitmapPtr = dec_ptr(h.bitmap);
    { extern uint8_t cpuport_data; cpuport_data = cpu.RAM[1]; }   // data register is not in the state
    // interrupt timestamps are relative to this session's cycle counter
    cpu.cia1.irq_time = cpu.cia2.irq_time = cpu.cia1.irq_clear_time = cpu.cia2.irq_clear_time = cia_abs - 1000;
    cpu.cia1.fast = cpu.cia2.fast = 0;
    cpu.plamap_r = (rarray_t *)&PLA_READ[h.pla_index & 7];
    cpu.plamap_w = (warray_t *)&PLA_WRITE[h.pla_index & 7];
    if (cart_mode) pla_cart_changed();       // the cartridge in now, mapped by the port bits
    for (int i = 0; i < 25; i++) { sid_shadow[i] = h.sid[i]; playSID.setreg(i, h.sid[i]); }
    if ((h.ntsc != 0) != vic_ntsc) c64_SetNTSC(h.ntsc != 0, false);   // the machine the state was saved on
    return true;
}
