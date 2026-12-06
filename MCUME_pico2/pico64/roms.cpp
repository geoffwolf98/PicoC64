/*
 * roms.cpp - load the Commodore ROMs from the SD card (PicoC64)
 *
 * The C64 and 1541 ROMs are copyright Commodore (rights now claimed by
 * Cloanto), so PicoC64 does not include them. They are read at boot from
 * c64/roms/ (or c64/), under the usual names or VICE's file names:
 *   KERNAL  8 KB  kernal.bin   kernal-901227-03.bin
 *   BASIC   8 KB  basic.bin    basic-901226-01.bin
 *   CHARGEN 4 KB  chargen.bin  chargen-901225-01.bin
 *   1541   16 KB  1541.bin     dos1541-325302-01+901229-05.bin  (true drive only)
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * GNU General Public License v3 or later; see COPYING. Credits: PICOC64.md.
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
extern "C" {
#include "ff.h"
}
#include "roms.h"

unsigned char rom_basic[8192];
unsigned char rom_characters[4096];
extern uint8_t kernal_ram[8192];       // pla.cpp: the KERNAL runs from this RAM copy
extern uint8_t d1541_rom[16384];       // drive1541.cpp
bool d1541_rom_loaded = false;

static const char *dirs[] = { "c64/roms/", "c64/" };

static bool load_one(const char *const *names, uint8_t *dst, UINT size) {
    for (unsigned d = 0; d < sizeof(dirs) / sizeof(dirs[0]); d++)
        for (unsigned n = 0; names[n]; n++) {
            char path[96];
            snprintf(path, sizeof(path), "%s%s", dirs[d], names[n]);
            FIL f; UINT br = 0;
            if (f_open(&f, path, FA_READ) != FR_OK) continue;
            bool ok = f_size(&f) == size && f_read(&f, dst, size, &br) == FR_OK && br == size;
            f_close(&f);
            if (ok) return true;
        }
    return false;
}

static const char *const dos_names[] = { "1541.bin", "dos1541-325302-01+901229-05.bin", "1541-II.bin",
                                         "dos1541ii-251968-03.bin", "1541.rom", nullptr };

// PicoC64: read the 1541 ROM again (a cartridge had the buffer)
bool roms_reload_1541(void) {
    d1541_rom_loaded = load_one(dos_names, d1541_rom, 16384);
    return d1541_rom_loaded;
}

int roms_load(void) {
    static const char *const kernal[] = { "kernal.bin", "kernal-901227-03.bin", "kernal.901227-03.bin",
                                          "kernal-901227-02.bin", "KERNAL.ROM", nullptr };
    static const char *const basic[] = { "basic.bin", "basic-901226-01.bin", "basic.901226-01.bin",
                                         "BASIC.ROM", nullptr };
    static const char *const chargen[] = { "chargen.bin", "chargen-901225-01.bin", "characters.901225-01.bin",
                                           "char.bin", "CHAR.ROM", nullptr };
    int missing = 0;
    if (!load_one(kernal, kernal_ram, 8192)) missing |= ROM_KERNAL;
    if (!load_one(basic, rom_basic, 8192)) missing |= ROM_BASIC;
    if (!load_one(chargen, rom_characters, 4096)) missing |= ROM_CHARGEN;
    d1541_rom_loaded = load_one(dos_names, d1541_rom, 16384);
    if (!d1541_rom_loaded) missing |= ROM_1541;
    return missing;
}
