// cjm.cpp - THEC64 .cjm game settings files
//
// A .cjm is a small text file next to a game, with the game's name and the extension .cjm
// (Game.d64 -> Game.cjm), as used by THEC64 and THEC64 Mini. Lines are "type:value":
//   X:64,pal,accuratedisk,driveicon,fullheight    machine flags
//   J:2*:JU,JD,JL,JR,JF,JF,SP,F1,,RS,...          joystick port 2 (* = primary) and what each
//                                                 joystick button does
//   T:title  A:author  Y:year  E:genre  V:...     (only T: is kept)
// PicoC64 uses: pal / ntsc, accuratedisk (true drive), the primary port, and the primary
// J: line's entries for the Bluetooth pad's extra buttons. Everything else is ignored.
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
// Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include "cjm.h"
extern "C" {
#include "ff.h"
}

cjm_t cjm;
char picoc64_scratch[1024];

void cjm_clear(void) {
    memset(&cjm, 0, sizeof(cjm));
    cjm.video = -1;
}

// one J: entry -> action
static uint16_t cjm_action(const char *t) {
    if (!*t) return CJM_NONE;
    if (!strcmp(t, "JU")) return CJM_JU;
    if (!strcmp(t, "JD")) return CJM_JD;
    if (!strcmp(t, "JL")) return CJM_JL;
    if (!strcmp(t, "JR")) return CJM_JR;
    if (!strcmp(t, "JF")) return CJM_JF;
    if (!strcmp(t, "SP")) return CJM_KEY(0x20);
    if (!strcmp(t, "RS")) return CJM_KEY(0xB1);             // RUN/STOP
    if (!strcmp(t, "RT") || !strcmp(t, "RE") || !strcmp(t, "CR") || !strcmp(t, "EN")) return CJM_KEY(0x0D);   // RETURN
    if (t[0] == 'F' && t[1] >= '1' && t[1] <= '8' && !t[2]) return CJM_KEY(0x81 + t[1] - '1');
    if (!t[1] && t[0] >= 'A' && t[0] <= 'Z') return CJM_KEY(t[0] - 'A' + 'a');   // unshifted letter
    if (!t[1] && t[0] >= '0' && t[0] <= '9') return CJM_KEY(t[0]);
    return CJM_NONE;                                         // anything else: not supported
}

bool cjm_parse(const char *text, cjm_t *out) {
    memset(out, 0, sizeof(*out));
    out->video = -1;
    char line[160];
    const char *p = text;
    while (*p) {
        int n = 0;
        while (*p && *p != '\n' && *p != '\r') { if (n < (int)sizeof(line) - 1) line[n++] = *p; p++; }
        while (*p == '\n' || *p == '\r') p++;
        line[n] = 0;
        // upper case outside the title, no spaces
        if (line[0] == 'T' && line[1] == ':') { snprintf(out->title, sizeof(out->title), "%s", line + 2); continue; }
        char *w = line;
        for (char *r = line; *r; r++) if (*r != ' ' && *r != '\t') *w++ = toupper((unsigned char)*r);
        *w = 0;
        if (line[0] == 'X' && line[1] == ':') {
            char *tok = strtok(line + 2, ",");
            while (tok) {
                if (!strcmp(tok, "PAL")) out->video = 0;
                else if (!strcmp(tok, "NTSC")) out->video = 1;
                else if (!strcmp(tok, "ACCURATEDISK")) out->accuratedisk = true;
                tok = strtok(NULL, ",");
            }
        } else if (line[0] == 'J' && line[1] == ':' && (line[2] == '1' || line[2] == '2')) {
            int port = line[2] - '0';
            const char *q = line + 3;
            bool primary = false;
            while (*q && *q != ':') { if (*q == '*') primary = true; if (*q == 'M') port = 0; q++; }   // "1M" = mouse
            if (*q != ':' || !port) continue;
            q++;
            if (!primary) continue;
            out->port = port;
            if (!*q) continue;                       // "J:2*:" alone: port only
            out->have_map = true;
            for (int i = 0; i < CJM_BUTTONS; i++) {
                char t[8]; int k = 0;
                while (*q && *q != ',') { if (k < 7) t[k++] = *q; q++; }
                t[k] = 0;
                out->map[i] = cjm_action(t);
                if (*q == ',') q++; else { for (int j = i + 1; j < CJM_BUTTONS; j++) out->map[j] = CJM_NONE; break; }
            }
        }
    }
    out->loaded = true;
    return true;
}

static bool cjm_try(const char *path) {
    char p[200];
    snprintf(p, sizeof(p), "%s", path);
    char *dot = strrchr(p, '.');
    char *sl = strrchr(p, '/');
    if (!dot || (sl && dot < sl)) return false;
    static const char *ext[] = {".cjm", ".CJM", ".Cjm"};
    for (int i = 0; i < 3; i++) {
        if ((size_t)(dot - p) + 5 > sizeof(p)) return false;
        strcpy(dot, ext[i]);
        FIL f;
        if (f_open(&f, p, FA_READ) != FR_OK) continue;
        char *buf = picoc64_scratch;
        UINT n = 0;
        f_read(&f, buf, sizeof(picoc64_scratch) - 1, &n);
        f_close(&f);
        buf[n] = 0;
        return cjm_parse(buf, &cjm);
    }
    return false;
}

bool cjm_load_for(const char *game_path, const char *zip_path) {
    cjm_clear();
    if (game_path && cjm_try(game_path)) return true;
    if (zip_path && zip_path[0] && cjm_try(zip_path)) return true;
    cjm_clear();
    return false;
}

const char *cjm_summary(void) {
    static char s[48];
    if (!cjm.loaded) return "";
    int k = snprintf(s, sizeof(s), ".cjm:");
    if (cjm.video >= 0) k += snprintf(s + k, sizeof(s) - k, " %s", cjm.video ? "NTSC" : "PAL");
    if (cjm.port) k += snprintf(s + k, sizeof(s) - k, " port %d", cjm.port);
    if (cjm.accuratedisk && k < (int)sizeof(s)) k += snprintf(s + k, sizeof(s) - k, " true drive");
    if (cjm.have_map && k < (int)sizeof(s)) k += snprintf(s + k, sizeof(s) - k, " pad keys");
    if (k == 5) snprintf(s, sizeof(s), ".cjm: nothing PicoC64 uses");
    return s;
}
