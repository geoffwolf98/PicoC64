/*
 * t64.h - .T64 tape archives (PicoC64)
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * GNU General Public License v3 or later; see COPYING. Credits: PICOC64.md.
 */
#ifndef PICOC64_T64_H
#define PICOC64_T64_H
#include <stdint.h>

#define T64_MAXFILES 64

struct t64_file {
    char name[17];          // ASCII, trailing spaces removed
    uint8_t type;           // C64 file type byte ($82 PRG from disk, 1 or 3 from tape)
    uint16_t start, len;
    uint32_t offset;
};

extern t64_file t64_dir[T64_MAXFILES];   // shared by the menu and the tape LOAD (never at once)
bool t64_is_t64(const char *path);                 // by content: "C64" tape header
int t64_read_dir(const char *path, t64_file *out, int max);   // number of files, or -1
// load file i of the T64 into C64 RAM at its own address (or at 'at' if nonzero);
// returns the end address (one past the last byte), or -1
int t64_load(const char *path, const t64_file &f, uint16_t at);

// the "inserted tape": the last T64 picked, served to KERNAL LOAD from device 1
void t64_mount(const char *path, int next);
void t64_unmount(void);
bool t64_mounted(void);
bool t64_kernal_load(void);   // patches.cpp: LOAD from device 1; false = not handled

#endif
