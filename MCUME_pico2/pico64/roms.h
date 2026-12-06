#ifndef Teensy64_roms_h_
#define Teensy64_roms_h_

#define APPLY_PATCHES 1

// Commodore ROMs, loaded from the SD card at boot (roms.cpp); the KERNAL goes
// straight into kernal_ram (pla.cpp) and the 1541 DOS into d1541_rom (drive1541.cpp)
extern unsigned char rom_basic[8192];
extern unsigned char rom_characters[4096];
extern bool d1541_rom_loaded;
bool roms_reload_1541(void);

enum { ROM_KERNAL = 1, ROM_BASIC = 2, ROM_CHARGEN = 4, ROM_1541 = 8 };
int roms_load(void);      // returns the ROM_ bits of the files not found

#endif
