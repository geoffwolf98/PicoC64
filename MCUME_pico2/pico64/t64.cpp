/*
 * t64.cpp - .T64 tape archives (PicoC64)
 *
 * A T64 is not a tape recording: it is an archive of C64 files (made by the
 * C64S emulator) with a 64-byte header and a directory of 32-byte entries:
 *   $00 signature "C64..." (32 bytes), $20 version, $22 max entries, $24 used
 *   entries, $28 tape name (24 bytes)
 *   entry: $00 type (1 = file), $01 C64 file type, $02 start, $04 end,
 *          $08 offset in the T64 file, $10 name (16 bytes, PETSCII, padded)
 * Many T64s were written by tools that put a wrong end address in ($C3C6 is
 * the classic), so the length is taken from the gap to the next file's data
 * whenever the stated one does not fit (as VICE does).
 *
 * The T64 picked in the menu stays "in the datasette": a program that loads
 * further parts from tape (LOAD from device 1 through the KERNAL) gets them
 * from it, by name or, with no name, the next file in order. Loaders that
 * read the tape signal themselves (turbo tape) need a .TAP and cannot work.
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * GNU General Public License v3 or later; see COPYING. Credits: PICOC64.md.
 */
#include <stdint.h>
#include <string.h>
#include <stdio.h>
extern "C" {
#include "ff.h"
}
#include "cpu.h"
#include "t64.h"

t64_file t64_dir[T64_MAXFILES];

static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t le32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

// T64 headers start "C64 tape image file" or "C64S tape ..."; .crt headers start
// "C64 CARTRIDGE", so that must not count.
static bool t64_sig(const uint8_t *h) {
    return memcmp(h, "C64", 3) == 0 && memcmp(h, "C64 CARTRIDGE", 13) != 0;
}

bool t64_is_t64(const char *path) {
    FIL f; UINT n; uint8_t h[32];
    if (f_open(&f, path, FA_READ) != FR_OK) return false;
    bool ok = f_read(&f, h, 32, &n) == FR_OK && n == 32 && t64_sig(h);
    f_close(&f);
    return ok;
}

int t64_read_dir(const char *path, t64_file *out, int max) {
    FIL f; UINT n;
    uint8_t h[64];
    if (f_open(&f, path, FA_READ) != FR_OK) return -1;
    uint32_t fsize = f_size(&f);
    if (f_read(&f, h, 64, &n) != FR_OK || n != 64 || !t64_sig(h)) { f_close(&f); return -1; }
    int entries = le16(h + 0x22);
    if (entries == 0) entries = 1;              // some files say 0 and hold one
    if (entries > 1024) entries = 1024;
    int cnt = 0;
    for (int i = 0; i < entries && cnt < max; i++) {
        uint8_t e[32];
        if (f_read(&f, e, 32, &n) != FR_OK || n != 32) break;
        if (e[0] == 0) continue;                // free slot
        t64_file &t = out[cnt];
        t.type = e[1];
        t.start = le16(e + 2);
        uint16_t end = le16(e + 4);
        t.offset = le32(e + 8);
        if (t.offset >= fsize) continue;
        t.len = (uint16_t)(end - t.start);
        int k = 16;
        while (k > 0 && (e[0x10 + k - 1] == 0x20 || e[0x10 + k - 1] == 0xA0 || e[0x10 + k - 1] == 0)) k--;
        for (int j = 0; j < k; j++) {
            uint8_t c = e[0x10 + j];
            t.name[j] = (c >= 0x20 && c < 0x7F) ? c : (c >= 0xC1 && c <= 0xDA) ? c - 0x80 : '?';
        }
        t.name[k] = 0;
        cnt++;
    }
    f_close(&f);
    // the data really available for each file: up to the next file's data or the end of the T64
    for (int i = 0; i < cnt; i++) {
        uint32_t next = fsize;
        for (int j = 0; j < cnt; j++)
            if (out[j].offset > out[i].offset && out[j].offset < next) next = out[j].offset;
        uint32_t avail = next - out[i].offset;
        if (avail > 0x10000u - out[i].start) avail = 0x10000u - out[i].start;
        if (out[i].len == 0 || out[i].len > avail) out[i].len = (uint16_t)avail;
    }
    return cnt;
}

int t64_load(const char *path, const t64_file &t, uint16_t at) {
    uint16_t addr = at ? at : t.start;
    if ((uint32_t)addr + t.len > 0x10000) return -1;
    FIL f; UINT n;
    if (f_open(&f, path, FA_READ) != FR_OK) return -1;
    bool ok = f_lseek(&f, t.offset) == FR_OK && f_read(&f, &cpu.RAM[addr], t.len, &n) == FR_OK && n == t.len;
    f_close(&f);
    return ok ? addr + t.len : -1;
}

// ---- the inserted tape
static char tape_path[160];
static int tape_next;

void t64_mount(const char *path, int next) {
    snprintf(tape_path, sizeof(tape_path), "%s", path);
    tape_next = next;
}
void t64_unmount(void) { tape_path[0] = 0; }
bool t64_mounted(void) { return tape_path[0] != 0; }

// tape name matching: the name given may be shorter (a prefix), '?' matches any character,
// '*' ends the comparison
static bool tape_match(const char *want, int wl, const char *name) {
    for (int i = 0; i < wl; i++) {
        char w = want[i];
        if (w == '*') return true;
        if (!name[i]) return false;
        if (w != '?' && w != name[i]) return false;
    }
    return true;
}

// LOAD from device 1 (KERNAL $FFD5 trap). Name at ($BB) length $B7, secondary address $B9;
// A = 0 load / 1 verify; X/Y = load address used when the secondary address is 0.
bool t64_kernal_load(void) {
    if (!tape_path[0]) return false;
    t64_file *dir = t64_dir;
    int cnt = t64_read_dir(tape_path, dir, T64_MAXFILES);
    if (cnt <= 0) return false;
    int wl = cpu.RAM[0xB7];
    char want[17];
    if (wl > 16) wl = 16;
    for (int i = 0; i < wl; i++) {
        uint8_t c = cpu.RAM[(uint16_t)(cpu.RAM[0xBB] | (cpu.RAM[0xBC] << 8)) + i];
        want[i] = (c >= 0xC1 && c <= 0xDA) ? c - 0x80 : c;
    }
    int found = -1;
    for (int k = 0; k < cnt; k++) {               // from the tape position on, then from the start
        int i = (tape_next + k) % cnt;
        if (wl == 0 || tape_match(want, wl, dir[i].name)) { found = i; break; }
    }
    if (found < 0) return false;                  // the caller reports FILE NOT FOUND
    tape_next = found + 1;
    const t64_file &t = dir[found];
    uint16_t at = 0;
    // secondary address 0 relocates to X/Y (BASIC start), except files saved as fixed (type 3)
    if (cpu.RAM[0xB9] == 0 && t.type != 3) at = cpu.x | (cpu.y << 8);
    int end = (uint16_t)((at ? at : t.start) + t.len);
    if (cpu.a == 0) {
        end = t64_load(tape_path, t, at);
        if (end < 0) return false;
    }
    cpu.RAM[0xAE] = end & 0xff; cpu.RAM[0xAF] = end >> 8;
    cpu.RAM[0x90] = 0;                            // ST: OK
    cpu.x = end & 0xff; cpu.y = (end >> 8) & 0xff;
    cpu.cpustatus &= ~0x01;                       // carry clear: no error
    // return from the LOAD call (RTS)
    uint8_t lo = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 1)], hi = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 2)];
    cpu.sp += 2;
    cpu.pc = (uint16_t)((lo | (hi << 8)) + 1);
    return true;
}
