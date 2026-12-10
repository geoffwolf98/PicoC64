/*
 * cart.cpp - cartridges on the expansion port (PicoC64)
 *
 * Reads a .CRT file (the format VICE and CCS64 use): a 64-byte header with
 * "C64 CARTRIDGE", the hardware type and the EXROM/GAME lines, then CHIP
 * packets with the ROM data. This stage plays the plain ones (type 0):
 *   8K       EXROM low:           ROML at $8000
 *   16K      EXROM and GAME low:  ROML at $8000, ROMH at $A000
 *   Ultimax  GAME low:            ROML at $8000, ROMH at $E000, 4 KB of RAM
 * The memory map itself is in pla.cpp.
 *
 * The ROM goes into the 16 KB that holds the 1541 ROM (d1541_rom): there is
 * no other 16 KB free, and a cartridge game rarely needs the true drive. So
 * the true drive is off while a cartridge is in (the virtual drive still
 * works), and the 1541 ROM is read back from the SD card on eject.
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
#include "cart.h"
#include "roms.h"
#include "drive1541.h"

extern uint8_t d1541_rom[16384];   // drive1541.cpp
static char name[33];
static int last_type = 0;

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | p[2] << 8 | p[3]; }
static uint16_t be16(const uint8_t *p) { return (uint16_t)(p[0] << 8 | p[1]); }

bool cart_is_crt(const char *path) {
    FIL f; UINT n; uint8_t h[16];
    if (f_open(&f, path, FA_READ) != FR_OK) return false;
    bool ok = f_read(&f, h, 16, &n) == FR_OK && n == 16 && memcmp(h, "C64 CARTRIDGE", 13) == 0;
    f_close(&f);
    return ok;
}

const char *cart_name(void) { return cart_mode ? name : ""; }
int cart_type(void) { return last_type; }

const char *cart_error(int e) {
    static char b[40];
    switch (e) {
    case CART_ERR_OPEN: return "could not read the file";
    case CART_ERR_HEADER: return "not a .CRT cartridge file";
    case CART_ERR_TYPE: snprintf(b, sizeof(b), "type %d is not supported yet", last_type); return b;
    case CART_ERR_CHIP: return "a ROM chip is not where expected";
    case CART_ERR_MODE: return "EXROM/GAME both high: nothing mapped";
    }
    return "";
}

// give the buffer back to the 1541
static void restore_1541(void) {
    if (roms_reload_1541()) drive1541_rom_reloaded();
}

void cart_eject(bool reset) {
    if (!cart_mode) return;
    cart_mode = 0;
    cart_hw = CART_HW_PLAIN;
    cart_lo = cart_hi = nullptr;
    name[0] = 0;
    restore_1541();
    pla_cart_changed();
    if (reset) c64_HardReset();
}

int cart_insert(const char *path) {
    FIL f; UINT n;
    uint8_t h[64];
    if (f_open(&f, path, FA_READ) != FR_OK) return CART_ERR_OPEN;
    if (f_read(&f, h, 64, &n) != FR_OK || n != 64 || memcmp(h, "C64 CARTRIDGE", 13) != 0) {
        f_close(&f); return CART_ERR_HEADER;
    }
    uint32_t hlen = be32(h + 0x10);
    last_type = be16(h + 0x16);
    uint8_t exrom = h[0x18], game = h[0x19];
    // type 0: plain ROM; type 4: Simons' BASIC (16 KB, IO1 switches 8K/16K, starts in 16K)
    if (last_type != 0 && last_type != 4) { f_close(&f); return CART_ERR_TYPE; }
    uint8_t hw = last_type == 4 ? CART_HW_SIMONS : CART_HW_PLAIN;
    uint8_t mode = hw == CART_HW_SIMONS ? CART_16K
                 : !exrom ? (game ? CART_8K : CART_16K) : (!game ? CART_ULTIMAX : CART_NONE);
    if (mode == CART_NONE) { f_close(&f); return CART_ERR_MODE; }

    // from here on the 1541 ROM is overwritten
    bool had = cart_mode != 0;
    cart_mode = 0;
    cart_hw = CART_HW_PLAIN;
    pla_cart_changed();                         // nothing reads the buffer while it fills
    if (drive1541_enabled()) drive1541_enable(false);
    d1541_rom_loaded = false;
    memset(d1541_rom, 0xFF, sizeof(d1541_rom));
    uint8_t *lo = d1541_rom, *hi = d1541_rom + 8192;

    int err = CART_OK, chips = 0;
    uint32_t pos = hlen < 64 ? 64 : hlen;
    while (err == CART_OK) {
        uint8_t c[16];
        if (f_lseek(&f, pos) != FR_OK || f_read(&f, c, 16, &n) != FR_OK || n != 16) break;   // end of file
        if (memcmp(c, "CHIP", 4) != 0) break;
        uint32_t plen = be32(c + 4);
        uint16_t bank = be16(c + 10), addr = be16(c + 12), size = be16(c + 14);
        if (plen < 16) { err = CART_ERR_CHIP; break; }
        pos += plen;
        if (bank != 0) continue;                // types 0 and 4 have one bank
        uint8_t *dst = nullptr; bool mirror = false;
        if (addr == 0x8000 && (size == 0x2000 || size == 0x4000)) dst = lo;   // 16 KB runs on into ROMH
        else if (addr == 0x8000 && size == 0x1000) { dst = lo; mirror = true; }
        else if ((addr == 0xA000 || addr == 0xE000) && size == 0x2000) dst = hi;
        else if (addr == 0xF000 && size == 0x1000) { dst = hi + 0x1000; mirror = true; }
        if (!dst) { err = CART_ERR_CHIP; break; }
        if (f_read(&f, dst, size, &n) != FR_OK || n != size) { err = CART_ERR_OPEN; break; }
        if (mirror) memcpy(dst == lo ? lo + 0x1000 : hi, dst, 0x1000);
        chips++;
    }
    f_close(&f);
    if (err == CART_OK && chips == 0) err = CART_ERR_CHIP;
    if (err != CART_OK) {
        restore_1541();
        if (had) { name[0] = 0; c64_HardReset(); }   // the old cartridge is gone too
        return err;
    }
    memcpy(name, h + 0x20, 32);
    name[32] = 0;
    for (int i = 31; i >= 0 && (name[i] == ' ' || name[i] == 0); i--) name[i] = 0;
    cart_lo = lo;
    cart_hi = hi;
    cart_hw = hw;
    cart_boot = mode;
    cart_mode = mode;
    pla_cart_changed();
    c64_HardReset();
    return CART_OK;
}
