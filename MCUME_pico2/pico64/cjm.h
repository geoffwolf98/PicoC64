// cjm.h - THEC64 .cjm game settings files (a .cjm next to a game, same name)
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
// Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
#ifndef CJM_H
#define CJM_H
#include <stdint.h>
#include <stdbool.h>

// What a joystick button does: a joystick direction/fire, or a C64 key (PicoCalc key code)
enum { CJM_NONE = 0, CJM_JU, CJM_JD, CJM_JL, CJM_JR, CJM_JF };
#define CJM_KEY(code) (0x100 | (code))
#define CJM_IS_KEY(a)  ((a) & 0x100)

#define CJM_BUTTONS 15   // positions in a J: line: up, down, left, right, left fire, right fire, ...

struct cjm_t {
    bool loaded;            // a .cjm was found for the current game
    int8_t video;           // -1 not given, 0 PAL, 1 NTSC
    bool accuratedisk;      // THEC64 "accurate disk": PicoC64's true drive
    int8_t port;            // primary joystick port 1 or 2, 0 if not given
    bool have_map;          // the primary J: line gave a button list
    uint16_t map[CJM_BUTTONS];
    char title[32];         // T: line, if any
};
extern cjm_t cjm;

// Look for a .cjm with the same name as the game (or, for a file unzipped to c64/_zip,
// the zip it came from) and load it; clears the settings when there is none.
// Returns true if one was found.
bool cjm_load_for(const char *game_path, const char *zip_path);
void cjm_clear(void);
bool cjm_parse(const char *text, cjm_t *out);   // for tests
const char *cjm_summary(void);                  // e.g. "NTSC, port 1, true drive"

// PicoC64: one 1 KB work buffer shared by short, never nested jobs on core 0 (reading a .cjm,
// reading config_ftp.conf, a screenshot row), instead of a static buffer each: the heap and
// the Bluetooth stack need that RAM.
extern char picoc64_scratch[1024];
#endif
