// vsf.cpp - load VICE C64 snapshot files (.vsf)
//
// Format (VICE src/snapshot.c): 19 byte magic "VICE Snapshot File\x1a", major,
// minor, 16 byte machine name, optionally a "VICE Version\x1a" block, then
// modules: 16 byte name, major, minor, DWORD size (includes the 22 byte module
// header), data. Snapshot 1.x (VICE 2.x) and 2.0 (VICE 3.x: 64 bit CPU clock), from
// x64 or x64sc (different VIC-II module layouts) are handled. Module layouts are from VICE maincpu.c, c64memsnapshot.c,
// ciacore.c, vicii-snapshot.c and sid-snapshot.c. Only state the Teensy64 core
// can represent is restored; cycle-exact pipeline state is dropped, which is
// harmless for snapshots taken at ordinary points in a program.
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
// Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
#include <string.h>
#include <stdint.h>
#include "cpu.h"
#include "cia1.h"
#include "cia2.h"
#include "vic.h"
#include "vsf.h"
#include "vdrive.h"
#include "drive1541.h"
#include "reSID.h"
extern "C" {
#include "ff.h"
}
extern rarray_t PLA_READ[8];
extern warray_t PLA_WRITE[8];
extern uint8_t sid_shadow[32];
extern AudioPlaySID playSID;
void vic_adrchange(void);
extern uint8_t cpuport_data;
void cpuport_update(void);

static const char MAGIC[] = "VICE Snapshot File\x1a";   // 19 bytes
static const char VMAGIC[] = "VICE Version\x1a";          // 13 bytes
#define HDR 37
#define MODHDR 22

bool vsf_is_snapshot(const char *path) {
    FIL f; UINT n; char b[HDR];
    if (f_open(&f, path, FA_READ) != FR_OK) return false;
    bool ok = f_read(&f, b, HDR, &n) == FR_OK && n == HDR && !memcmp(b, MAGIC, 19);
    f_close(&f);
    return ok;
}

const char *vsf_error(int e) {
    switch (e) {
        case VSF_ERR_OPEN: return "Cannot open file";
        case VSF_ERR_NOTVSF: return "Not a VICE snapshot";
        case VSF_ERR_MACHINE: return "Snapshot is not from a C64";
        case VSF_ERR_MISSING: return "Snapshot lacks CPU/RAM/CIA/VIC";
        case VSF_ERR_CART: return "Snapshot needs a cartridge";
        case VSF_ERR_READ: return "Read error in snapshot";
    }
    return "OK";
}

enum { M_CPU, M_MEM, M_CIA1, M_CIA2, M_VIC, M_VICSC, M_SID, M_CART, M_N };
static const char *const mnames[M_N] = { "MAINCPU", "C64MEM", "CIA1", "CIA2", "VIC-II", "VIC-IISC", "SID", "C64CART" };

// VIC-II module layouts: x64 ("VIC-II", vicii/vicii-snapshot.c) and x64sc ("VIC-IISC", or
// "VIC-II" in a C64SC snapshot before module 1.4; viciisc/vicii-snapshot.c)
struct viclay { uint16_t regs, colram, raster, irq, idle, vcbase, sbcoll, sscoll, size; };
static const viclay VIC_X64 = { 1119, 43, 1117, 1193, 1067, 1191, 1183, 1185, 1194 };
static const viclay VIC_X64SC = { 1, 761, 73, 78, 697, 701, 695, 694, 1785 };
#define VICBUF 1785

struct mod { uint32_t off, size; uint8_t ma, mi; };

static bool rd(FIL *f, uint32_t off, void *b, UINT len) {
    UINT n;
    return f_lseek(f, off) == FR_OK && f_read(f, b, len, &n) == FR_OK && n == len;
}

static void restore_timer(tciatimer &t, uint8_t cr, bool phi2_input) {
    // steady-state delay lines for a timer that was running (or stopped) at snapshot time
    t.idle = 1; t.count_delay = t.load_delay = t.oneshot_delay = 0;
    if ((cr & 1) && phi2_input) {
        t.idle = 0; t.count_delay = 0xff;
        t.oneshot_delay = (cr & 8) ? 0xff : 0;
    }
}

static void restore_cia(int which, const uint8_t *d) {
    tcia &c = which == 1 ? cpu.cia1 : cpu.cia2;
    cia_reset(c, which);
    c.R[0] = d[0]; c.R[1] = d[1]; c.R[2] = d[2]; c.R[3] = d[3];
    c.ta.counter = d[4] | d[5] << 8;
    c.tb.counter = d[6] | d[7] << 8;
    c.tod_10ths = d[8] & 0x0f; c.tod_sec = d[9] & 0x7f; c.tod_min = d[10] & 0x7f; c.tod_hr = d[11] & 0x9f;
    c.sdr = d[12];
    c.int_mask = d[13] & 0x1f;
    c.cra = d[14] & ~0x10;
    c.crb = d[15] & ~0x10;
    c.ta.latch = d[16] | d[17] << 8;
    c.tb.latch = d[18] | d[19] << 8;
    c.icr = d[20] & 0x9f;
    c.alm_10ths = d[23] & 0x0f; c.alm_sec = d[24] & 0x7f; c.alm_min = d[25] & 0x7f; c.alm_hr = d[26] & 0x9f;
    c.tod_latched = d[28] & 1;
    c.tod_halted = (d[28] & 2) ? 1 : 0;
    c.ltc_10ths = d[29]; c.ltc_sec = d[30]; c.ltc_min = d[31]; c.ltc_hr = d[32];
    restore_timer(c.ta, c.cra, (c.cra & 0x20) == 0);
    restore_timer(c.tb, c.crb, (c.crb & 0x60) == 0);
    c.irq_time = c.irq_clear_time = cia_abs - 1000;  // long ago, in this session's cycle count
    if ((c.icr & 0x80) && (c.icr & c.int_mask)) {   // interrupt asserted
        c.set_ir_delay = c.irq_delay = 0xff;
        c.irq_line = 1;
    }
    if (which == 2) cia2_write(2, c.R[2]);         // VIC bank and IEC lines
}

int vsf_load(const char *path) {
    FIL f;
    if (f_open(&f, path, FA_READ) != FR_OK) return VSF_ERR_OPEN;
    uint8_t h[HDR];
    if (!rd(&f, 0, h, HDR) || memcmp(h, MAGIC, 19)) { f_close(&f); return VSF_ERR_NOTVSF; }
    bool is_sc = !strncmp((const char *)h + 21, "C64SC", 16);
    if (strncmp((const char *)h + 21, "C64", 16) && !is_sc) { f_close(&f); return VSF_ERR_MACHINE; }
    uint32_t clk = h[19] >= 2 ? 8 : 4;          // VICE 3.x (snapshot 2.x) stores CPU clocks as 64 bit
    uint32_t fsize = (uint32_t)f_size(&f), off = HDR;
    // VICE 3.x: optional version block after the machine name
    uint8_t vb[13 + 4 + 4];
    if (rd(&f, off, vb, 13) && !memcmp(vb, VMAGIC, 13)) off += 13 + 4 + 4;   // magic, 4 version bytes, svn rev

    mod m[M_N]; memset(m, 0, sizeof(m));
    while (off + MODHDR <= fsize) {
        uint8_t mh[MODHDR];
        if (!rd(&f, off, mh, MODHDR)) break;
        uint32_t sz = mh[18] | mh[19] << 8 | mh[20] << 16 | (uint32_t)mh[21] << 24;
        if (sz < MODHDR || off + sz > fsize) break;
        char nm[17]; memcpy(nm, mh, 16); nm[16] = 0;
        for (int i = 0; i < M_N; i++)
            if (!strcmp(nm, mnames[i]) && !m[i].size) { m[i].off = off + MODHDR; m[i].size = sz - MODHDR; m[i].ma = mh[16]; m[i].mi = mh[17]; }
        off += sz;
    }
    if (m[M_VICSC].size) { m[M_VIC] = m[M_VICSC]; is_sc = true; }
    const viclay &vl = is_sc ? VIC_X64SC : VIC_X64;
    if (m[M_CPU].size < clk + 7 || m[M_MEM].size < 65540 || m[M_CIA1].size < 33 || m[M_CIA2].size < 33
        || m[M_VIC].size < vl.size) { f_close(&f); return VSF_ERR_MISSING; }
    uint8_t cpub[7], mem4[4], cia1b[33], cia2b[33], sidb[32], cart = 0;
    static uint8_t vicb[VICBUF];   // static: keep it off the small core0 stack
    if (!rd(&f, m[M_CPU].off + clk, cpub, 7) || !rd(&f, m[M_MEM].off, mem4, 4)
        || !rd(&f, m[M_CIA1].off, cia1b, 33) || !rd(&f, m[M_CIA2].off, cia2b, 33)
        || !rd(&f, m[M_VIC].off, vicb, vl.size)) { f_close(&f); return VSF_ERR_READ; }
    bool have_sid = m[M_SID].size >= 32 && rd(&f, m[M_SID].off + m[M_SID].size - 32, sidb, 32);
    // old (1.x) snapshots: first C64CART byte is the cartridge count/type, 0 = none
    if (clk == 4 && m[M_CART].size && rd(&f, m[M_CART].off, &cart, 1) && cart) { f_close(&f); return VSF_ERR_CART; }
    if (mem4[2] || mem4[3]) { f_close(&f); return VSF_ERR_CART; }   // EXROM/GAME asserted

    // ---- validated: reset the machine, then overwrite it ----
    vdrive_reset_bus();
    drive1541_reset();
    resetCia1();
    resetCia2();
    resetVic();
    cpu.exactTiming = 0;
    if (!rd(&f, m[M_MEM].off + 4, cpu.RAM, 65536)) { f_close(&f); return VSF_ERR_READ; }
    f_close(&f);

    // 6510 port (lines set as inputs are pulled high)
    cpu.RAM[0] = mem4[1];
    cpuport_data = mem4[0];
    cpuport_update();
    cpu._exrom = 1; cpu._game = 1;

    restore_cia(1, cia1b);
    restore_cia(2, cia2b);           // before the VIC: sets cpu.vic.bank

    // VIC-II
    memcpy(cpu.vic.COLORRAM, vicb + vl.colram, 1024);
    for (int i = 0; i < 1024; i++) cpu.vic.COLORRAM[i] &= 0x0f;
    cpu.vic.rasterLine = (vicb[vl.raster] | vicb[vl.raster + 1] << 8) % 312;
    const uint8_t *r = vicb + vl.regs;
    for (int i = 0; i <= 0x2E; i++) {
        if (i == 0x19 || i == 0x1E || i == 0x1F) continue;
        vic_write(i, r[i]);
    }
    cpu.vic.R[0x1E] = vicb[vl.sscoll];   // sprite-sprite collisions
    cpu.vic.R[0x1F] = vicb[vl.sbcoll];   // sprite-background collisions
    cpu.vic.R[0x19] = vicb[vl.irq] & 0x8f;
    cpu.vic.idle = vicb[vl.idle] ? 1 : 0;
    cpu.vic.vcbase = (vicb[vl.vcbase] | vicb[vl.vcbase + 1] << 8) & 0x3ff;
    cpu.vic.denLatch = r[0x11] & 0x10;
    vic_adrchange();

    // SID (the 32 register bytes are the last 32 bytes in every module version)
    if (have_sid)
        for (int i = 0; i < 25; i++) { sid_shadow[i] = sidb[i]; playSID.setreg(i, sidb[i]); }

    // CPU
    cpu.a = cpub[0]; cpu.x = cpub[1]; cpu.y = cpub[2]; cpu.sp = cpub[3];
    cpu.pc = cpub[4] | cpub[5] << 8;
    cpu.cpustatus = cpub[6] | 0x20;
    cpu.cia2.irq_edge = 0;                          // an active NMI was already taken
    cpu.nmiLine = 0;
    return VSF_OK;
}
