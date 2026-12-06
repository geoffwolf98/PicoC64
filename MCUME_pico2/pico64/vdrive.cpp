/*
 * vdrive.cpp - KERNAL-level virtual 1541 for the PicoCalc C64 (pico64 / PicoC64)
 *
 * Emulates a 1541 drive at the KERNAL serial-bus routine level (TALK, LISTEN,
 * SECOND, TKSA, CIOUT, ACPTR, UNTLK, UNLSN), backed by .d64 image files on the
 * SD card. Anything that talks to the drive through the KERNAL works: LOAD,
 * SAVE, "$" directory, OPEN/GET#/PRINT# on PRG/SEQ files, the command channel
 * (block read/write U1/U2/B-R/B-W/B-P/B-A/B-F, scratch, rename, new, init) and
 * buffer channels ("#"). Programs that use fastloaders or drive code
 * (M-W/M-E) bypass the KERNAL; for those, drive 8 can be switched to the
 * processor-level 1541 in drive1541.cpp ("true drive"), and the traps then
 * hand device 8 traffic to the original KERNAL serial code.
 *
 * Behaviour (status messages, directory format, block commands) follows the
 * virtual drive in VICE (vdrive), used as a reference. GPL v2 or later.
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * This program is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
 * Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
 */
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "cpu.h"
#include "vdrive.h"
#include "drive1541.h"
extern "C" {
#include "ff.h"
}

#define ST (cpu.RAM[0x90])
#ifdef VDRIVE_LOG
#define VDLOG(...) fprintf(stderr, __VA_ARGS__)
#else
#define VDLOG(...)
#endif

/* ---------------------------------------------------------------- image */

struct drive_t {
    bool mounted, readonly;
    bool g64;          // GCR image: only the true drive (drive1541) can read it
    bool d81;          // 1581 image: 80 tracks of 40 sectors, directory on track 40
    FIL fil;
    char path[160];
    int tracks;
    char status[48];
    int statpos;
    char cmd[64];
    int cmdlen;
};

enum { CH_NONE, CH_READ, CH_WRITE, CH_DIR, CH_BUF };

struct chan_t {
    int mode;
    uint8_t buf[256];
    int pos, len;          // read: next byte / end; write: next free (2..256)
    int t, s;              // current sector
    int nt;                // read: next track (0 = last sector)
    int first_t, first_s, blocks;
    uint8_t ftype;
    char name[17];
    bool notfound;
};

static drive_t drv[2];          // [0] = device 8, [1] = device 9
static chan_t ch[2][16];
static uint8_t dirbuf[8192];    // directory listing (one at a time)
static int dirlen, dirpos, dirdrive = -1;
static uint8_t bam[512];        // .d64: 18/0; .d81: 40/1 (tracks 1-40) and 40/2 (tracks 41-80)
static bool bam81;              // which layout bam[] holds

// drive activity for the on-screen indicator (pico64.cpp)
static uint32_t act_seq, act_bytes;
static uint8_t act_dev = 8, act_t;
static bool act_w;

static int listen_dev = -1, talk_dev = -1, listen_ch = 0, talk_ch = 0;
static int listen_mode = 0;     // 0 none, 1 data, 2 collecting open name
static char namebuf[64];
static int namelen;

static int drvidx(int dev) { return (dev == 8) ? 0 : (dev == 9) ? 1 : -1; }

static int spt(int t) { return t <= 17 ? 21 : t <= 24 ? 19 : t <= 30 ? 18 : 17; }
static int spt(const drive_t &d, int t) { return d.d81 ? 40 : spt(t); }
static int dir_track(const drive_t &d) { return d.d81 ? 40 : 18; }
static int dir_first(const drive_t &d) { return d.d81 ? 3 : 1; }   // first directory sector

static long secoff(const drive_t &d, int t, int s) {
    if (d.d81) return ((t - 1) * 40L + s) * 256L;
    long o = 0;
    for (int i = 1; i < t; i++) o += spt(i);
    return (o + s) * 256L;
}

static bool valid_ts(drive_t &d, int t, int s) {
    return t >= 1 && t <= d.tracks && s >= 0 && s < spt(d, t);
}

static void activity(drive_t &d, int t, bool w) {
    act_seq++; act_dev = (&d == &drv[1]) ? 9 : 8; act_t = t; act_w = w;
}

static bool rd_sector(drive_t &d, int t, int s, uint8_t *buf) {
    if (!valid_ts(d, t, s)) return false;
    UINT n;
    if (f_lseek(&d.fil, secoff(d, t, s)) != FR_OK) return false;
    activity(d, t, false);
    return f_read(&d.fil, buf, 256, &n) == FR_OK && n == 256;
}

static bool wr_sector(drive_t &d, int t, int s, const uint8_t *buf) {
    if (d.readonly || !valid_ts(d, t, s)) return false;
    UINT n;
    if (f_lseek(&d.fil, secoff(d, t, s)) != FR_OK) return false;
    activity(d, t, true);
    bool ok = f_write(&d.fil, buf, 256, &n) == FR_OK && n == 256;
    f_sync(&d.fil);
    return ok;
}

static void set_status(drive_t &d, int code, const char *msg, int t = 0, int s = 0) {
    snprintf(d.status, sizeof(d.status), "%02d,%s,%02d,%02d\r", code, msg, t, s);
    d.statpos = 0;
}

/* ---------------------------------------------------------------- BAM */

static bool bam_load(drive_t &d) {
    bam81 = d.d81;
    if (d.d81) return rd_sector(d, 40, 1, bam) && rd_sector(d, 40, 2, bam + 256);
    return rd_sector(d, 18, 0, bam);
}
static bool bam_save(drive_t &d) {
    if (d.d81) return wr_sector(d, 40, 1, bam) && wr_sector(d, 40, 2, bam + 256);
    return wr_sector(d, 18, 0, bam);
}

// a track's BAM entry: free count, then the sector bits (1 = free)
// .d64: 4 bytes at 4*t in 18/0; .d81: 6 bytes from $10 in 40/1 or 40/2
static uint8_t *bam_entry(int t) {
    if (bam81) return &bam[(t > 40 ? 256 : 0) + 0x10 + ((t - 1) % 40) * 6];
    return &bam[4 * t];
}

static bool bam_isfree(int t, int s) { return bam_entry(t)[1 + (s >> 3)] & (1 << (s & 7)); }

static void bam_set(int t, int s, bool isfree) {
    uint8_t *p = bam_entry(t);
    bool was = bam_isfree(t, s);
    if (isfree && !was) { p[1 + (s >> 3)] |= (1 << (s & 7)); p[0]++; }
    if (!isfree && was) { p[1 + (s >> 3)] &= ~(1 << (s & 7)); p[0]--; }
}

static int blocks_free(drive_t &d) {
    int n = 0, last = d.d81 ? 80 : 35, dt = dir_track(d);
    for (int t = 1; t <= last && t <= d.tracks; t++) if (t != dt) n += bam_entry(t)[0];
    return n;
}

// allocate a data sector, tracks nearest to the directory first
static bool bam_alloc(drive_t &d, int *t, int *s) {
    int dt = dir_track(d), last = d.d81 ? 80 : 35;
    for (int dist = 1; dist < last; dist++) {
        for (int sign = -1; sign <= 1; sign += 2) {
            int tt = dt + sign * dist;
            if (tt < 1 || tt > last || tt > d.tracks) continue;
            for (int ss = 0; ss < spt(d, tt); ss++)
                if (bam_isfree(tt, ss)) { bam_set(tt, ss, false); *t = tt; *s = ss; return true; }
        }
    }
    return false;
}

/* ---------------------------------------------------------------- names */

// compare PETSCII name (A0 padded) against pattern with * and ?
static bool name_match(const uint8_t *dirname, const char *pat) {
    int i = 0;
    for (; i < 16; i++) {
        char p = pat[i];
        uint8_t c = dirname[i];
        if (p == '*') return true;
        if (p == 0) return c == 0xA0;
        if (c == 0xA0) return false;
        if (p != '?' && (uint8_t)p != c) return false;
    }
    return pat[i] == 0 || pat[i] == '*';
}

// find directory entry; returns true and fills sector/offset
static bool dir_find(drive_t &d, const char *pat, uint8_t *sec, int *dt, int *ds, int *off) {
    int t = dir_track(d), s = dir_first(d), guard = 0;
    while (t && guard++ < 40) {
        if (!rd_sector(d, t, s, sec)) return false;
        for (int e = 0; e < 8; e++) {
            uint8_t *en = sec + e * 32;
            if ((en[2] & 7) && (en[2] & 0x80) && name_match(en + 5, pat)) {
                *dt = t; *ds = s; *off = e * 32; return true;
            }
        }
        t = sec[0]; s = sec[1];
    }
    return false;
}

static void free_chain(drive_t &d, int t, int s) {
    uint8_t b[256];
    int guard = 0;
    while (t && guard++ < 800 && rd_sector(d, t, s, b)) {
        bam_set(t, s, true);
        t = b[0]; s = b[1];
    }
}

static int scratch(drive_t &d, const char *pat) {
    uint8_t sec[256];
    int n = 0, dt, ds, off;
    if (!bam_load(d)) return 0;
    while (dir_find(d, pat, sec, &dt, &ds, &off)) {
        free_chain(d, sec[off + 3], sec[off + 4]);
        sec[off + 2] = 0;
        wr_sector(d, dt, ds, sec);
        n++;
    }
    bam_save(d);
    return n;
}

static bool dir_add(drive_t &d, const char *name, uint8_t type, int ft, int fs, int blocks) {
    uint8_t sec[256];
    int t = dir_track(d), s = dir_first(d), guard = 0;
    while (guard++ < 40) {
        if (!rd_sector(d, t, s, sec)) return false;
        for (int e = 0; e < 8; e++) {
            uint8_t *en = sec + e * 32;
            if (en[2] == 0) {
                en[2] = type | 0x80; en[3] = ft; en[4] = fs;
                memset(en + 5, 0xA0, 16);
                for (int i = 0; i < 16 && name[i]; i++) en[5 + i] = (uint8_t)name[i];
                memset(en + 21, 0, 9);
                en[30] = blocks & 0xff; en[31] = blocks >> 8;
                return wr_sector(d, t, s, sec);
            }
        }
        if (sec[0] == 0) {   // extend the directory on its own track
            int ns = -1, dtk = dir_track(d);
            for (int i = dir_first(d); i < spt(d, dtk); i++) if (bam_isfree(dtk, i)) { ns = i; break; }
            if (ns < 0) return false;
            bam_set(dtk, ns, false);
            sec[0] = dtk; sec[1] = ns;
            wr_sector(d, t, s, sec);
            uint8_t blank[256]; memset(blank, 0, 256); blank[1] = 0xFF;
            wr_sector(d, dtk, ns, blank);
        }
        t = sec[0]; s = sec[1];
    }
    return false;
}

/* ---------------------------------------------------------------- directory */

static void dir_put(uint8_t b) { if (dirlen < (int)sizeof(dirbuf)) dirbuf[dirlen++] = b; }

static void build_dir(drive_t &d) {
    uint8_t sec[256];
    dirlen = dirpos = 0;
    uint16_t addr = 0x0401;
    dir_put(0x01); dir_put(0x04);
    auto line = [&](int num, const char *txt, int n) {
        addr += 4 + n + 1;
        dir_put(addr & 0xff); dir_put(addr >> 8);
        dir_put(num & 0xff); dir_put(num >> 8);
        for (int i = 0; i < n; i++) dir_put(txt[i]);
        dir_put(0);
    };
    if (!bam_load(d)) memset(bam, 0, sizeof(bam));
    // disk name and ID: .d64 in 18/0 from $90, .d81 in 40/0 from $04
    uint8_t hdr[256];
    const uint8_t *hn;
    if (d.d81) { if (!rd_sector(d, 40, 0, hdr)) memset(hdr, 0xA0, 256); hn = hdr + 0x04; }
    else hn = bam + 0x90;
    char l[40];
    int n = 0;
    l[n++] = 0x12; l[n++] = '"';
    for (int i = 0; i < 16; i++) l[n++] = (hn[i] == 0xA0) ? ' ' : hn[i];
    l[n++] = '"'; l[n++] = ' ';
    l[n++] = hn[18]; l[n++] = hn[19]; l[n++] = ' '; l[n++] = hn[21]; l[n++] = hn[22];
    line(0, l, n);
    static const char *types[] = {"DEL", "SEQ", "PRG", "USR", "REL", "???", "???", "???"};
    int t = dir_track(d), s = dir_first(d), guard = 0;
    bool full = false;
    while (t && !full && guard++ < 40 && rd_sector(d, t, s, sec)) {
        for (int e = 0; e < 8; e++) {
            uint8_t *en = sec + e * 32;
            if (en[2] == 0) continue;
            // keep room for the BLOCKS FREE line and the end marker (a .d81 can list ~300 files)
            if (dirlen > (int)sizeof(dirbuf) - 80) { full = true; break; }
            int blocks = en[30] | (en[31] << 8);
            n = 0;
            if (blocks < 10) l[n++] = ' ';
            if (blocks < 100) l[n++] = ' ';
            l[n++] = '"';
            int k = 0;
            while (k < 16 && en[5 + k] != 0xA0) l[n++] = en[5 + k++];
            l[n++] = '"';
            for (; k < 16; k++) l[n++] = ' ';
            l[n++] = (en[2] & 0x80) ? ' ' : '*';
            memcpy(l + n, types[en[2] & 7], 3); n += 3;
            l[n++] = (en[2] & 0x40) ? '<' : ' ';
            line(blocks, l, n);
        }
        t = sec[0]; s = sec[1];
    }
    const char *bf = "BLOCKS FREE.             ";
    line(blocks_free(d), bf, strlen(bf));
    dir_put(0); dir_put(0);
}

/* ---------------------------------------------------------------- open/close */

static void parse_name(const char *in, char *name, bool *replace, char *type, char *mode) {
    *replace = false; *type = 0; *mode = 'R';
    const char *p = in;
    if (*p == '@') { *replace = true; p++; }
    const char *colon = strchr(p, ':');
    if (colon) p = colon + 1;
    int n = 0;
    while (*p && *p != ',' && n < 16) name[n++] = *p++;
    name[n] = 0;
    while (*p == ',') {
        p++;
        char c = toupper((unsigned char)*p);
        if (c == 'P' || c == 'S' || c == 'U' || c == 'L') *type = c;
        else if (c == 'R' || c == 'W' || c == 'A' || c == 'M') *mode = c;
        while (*p && *p != ',') p++;
    }
}

static bool load_next(drive_t &d, chan_t &c) {
    if (c.nt == 0) return false;
    int t = c.buf[0], s = c.buf[1];
    if (!rd_sector(d, t, s, c.buf)) return false;
    c.t = t; c.s = s;
    c.nt = c.buf[0];
    c.pos = 2;
    c.len = c.nt ? 256 : (c.buf[1] + 1);
    return true;
}

static void exec_command(int di, const char *cmd);

static void do_open(int di, int chn, const char *raw) {
    VDLOG("[vdrive] dev%d OPEN ch%d \"%s\" pc=$%04X\n", di + 8, chn, raw, cpu.pc);
    drive_t &d = drv[di];
    chan_t &c = ch[di][chn];
    memset(&c, 0, sizeof(c));
    if (chn != 15) act_bytes = 0;      // the indicator counts this file's bytes
    if (chn == 15) { if (raw[0]) exec_command(di, raw); return; }
    if (raw[0] == '$') {
        build_dir(d); dirdrive = di;
        c.mode = CH_DIR;
        set_status(d, 0, " OK");
        return;
    }
    if (raw[0] == '#') {
        c.mode = CH_BUF; c.pos = 0;
        set_status(d, 0, " OK");
        return;
    }
    char name[17], type, mode;
    bool replace;
    parse_name(raw, name, &replace, &type, &mode);
    bool write = (chn == 1) || mode == 'W';
    if (!write) {
        uint8_t sec[256];
        int dt, ds, off;
        if (chn == 0 && name[0] == 0) strcpy(name, "*");
        if (!dir_find(d, name, sec, &dt, &ds, &off)) {
            c.mode = CH_READ; c.notfound = true;
            set_status(d, 62, "FILE NOT FOUND");
            return;
        }
        c.mode = CH_READ;
        c.buf[0] = sec[off + 3]; c.buf[1] = sec[off + 4]; c.nt = 1;
        if (!load_next(d, c)) { c.notfound = true; set_status(d, 66, "ILLEGAL TRACK OR SECTOR"); return; }
        set_status(d, 0, " OK");
        return;
    }
    // write
    if (d.readonly) { c.mode = CH_NONE; set_status(d, 26, "WRITE PROTECT ON"); return; }
    if (!name[0]) { set_status(d, 34, "SYNTAX ERROR"); return; }
    uint8_t sec[256];
    int dt, ds, off;
    if (dir_find(d, name, sec, &dt, &ds, &off)) {
        if (!replace) { set_status(d, 63, "FILE EXISTS"); return; }
        scratch(d, name);
    }
    if (!bam_load(d) || !bam_alloc(d, &c.first_t, &c.first_s)) { set_status(d, 72, "DISK FULL"); return; }
    bam_save(d);
    c.mode = CH_WRITE;
    c.t = c.first_t; c.s = c.first_s;
    c.pos = 2; c.blocks = 1;
    c.ftype = (type == 'S') ? 1 : (type == 'U') ? 3 : (type == 'P' || chn == 1) ? 2 : 1;
    strncpy(c.name, name, 16);
    set_status(d, 0, " OK");
}

static void write_byte(int di, chan_t &c, uint8_t b) {
    drive_t &d = drv[di];
    if (c.mode == CH_BUF) { c.buf[c.pos & 255] = b; c.pos = (c.pos + 1) & 255; return; }
    if (c.mode != CH_WRITE) return;
    if (c.pos == 256) {
        int nt, ns;
        if (!bam_load(d) || !bam_alloc(d, &nt, &ns)) { set_status(d, 72, "DISK FULL"); c.mode = CH_NONE; return; }
        bam_save(d);
        c.buf[0] = nt; c.buf[1] = ns;
        wr_sector(d, c.t, c.s, c.buf);
        c.t = nt; c.s = ns; c.pos = 2; c.blocks++;
    }
    c.buf[c.pos++] = b;
}

static void do_close(int di, int chn) {
    drive_t &d = drv[di];
    chan_t &c = ch[di][chn];
    if (c.mode == CH_WRITE) {
        c.buf[0] = 0; c.buf[1] = c.pos - 1;
        wr_sector(d, c.t, c.s, c.buf);
        bam_load(d);
        dir_add(d, c.name, c.ftype, c.first_t, c.first_s, c.blocks);
        bam_save(d);
    }
    c.mode = CH_NONE;
    if (chn == 15) for (int i = 0; i < 15; i++) ch[di][i].mode = CH_NONE;
}

static uint8_t read_byte(int di, int chn, bool *eoi, bool *fail) {
    drive_t &d = drv[di];
    *eoi = false; *fail = false;
    if (chn == 15) {
        uint8_t b = d.status[d.statpos++];
        if (d.status[d.statpos] == 0) { *eoi = true; set_status(d, 0, " OK"); }
        return b;
    }
    chan_t &c = ch[di][chn];
    switch (c.mode) {
    case CH_DIR:
        if (dirdrive != di || dirpos >= dirlen) { *fail = true; return 0x0D; }
        if (dirpos == dirlen - 1) *eoi = true;
        return dirbuf[dirpos++];
    case CH_BUF: {
        uint8_t b = c.buf[c.pos & 255];
        c.pos = (c.pos + 1) & 255;
        return b;
    }
    case CH_READ: {
        if (c.notfound) { *fail = true; return 0x0D; }
        if (c.pos >= c.len && !load_next(d, c)) { *fail = true; return 0x0D; }
        uint8_t b = c.buf[c.pos++];
        if (c.pos >= c.len && c.nt == 0) *eoi = true;
        return b;
    }
    }
    *fail = true;
    return 0x0D;
}

/* ---------------------------------------------------------------- commands */

static int parse_nums(const char *p, int *v, int max) {
    int n = 0;
    while (*p && n < max) {
        while (*p && !isdigit((unsigned char)*p)) p++;
        if (!*p) break;
        int x = 0;
        while (isdigit((unsigned char)*p)) x = x * 10 + (*p++ - '0');
        v[n++] = x;
    }
    return n;
}

void vdrive_format(int di, const char *name, const char *id);

static void exec_command(int di, const char *cmd) {
    VDLOG("[vdrive] dev%d CMD \"%.20s\" (len %d)\n", di + 8, cmd, (int)strlen(cmd));
    drive_t &d = drv[di];
    char c0 = toupper((unsigned char)cmd[0]);
    char c1 = toupper((unsigned char)cmd[1]);
    int v[5];
    set_status(d, 0, " OK");
    if (c0 == 'I' || c0 == 'V') return;
    if (c0 == 'U' && (c1 == 'I' || c1 == 'J' || c1 == ':' || c1 == '9')) { set_status(d, 73, "CBM DOS V2.6 1541"); return; }
    if ((c0 == 'U' && (c1 == '1' || c1 == 'A')) || (c0 == 'B' && c1 == '-' && toupper(cmd[2]) == 'R')) {
        if (parse_nums(cmd + 2, v, 4) < 4) { set_status(d, 30, "SYNTAX ERROR"); return; }
        chan_t &c = ch[di][v[0] & 15];
        if (!rd_sector(d, v[2], v[3], c.buf)) { set_status(d, 66, "ILLEGAL TRACK OR SECTOR", v[2], v[3]); return; }
        c.mode = CH_BUF; c.pos = (c0 == 'B') ? 1 : 0;
        return;
    }
    if ((c0 == 'U' && (c1 == '2' || c1 == 'B')) || (c0 == 'B' && c1 == '-' && toupper(cmd[2]) == 'W')) {
        if (parse_nums(cmd + 2, v, 4) < 4) { set_status(d, 30, "SYNTAX ERROR"); return; }
        if (d.readonly) { set_status(d, 26, "WRITE PROTECT ON", v[2], v[3]); return; }
        chan_t &c = ch[di][v[0] & 15];
        if (!wr_sector(d, v[2], v[3], c.buf)) set_status(d, 66, "ILLEGAL TRACK OR SECTOR", v[2], v[3]);
        return;
    }
    if (c0 == 'B' && c1 == '-' && toupper(cmd[2]) == 'P') {
        if (parse_nums(cmd + 3, v, 2) == 2) ch[di][v[0] & 15].pos = v[1] & 255;
        return;
    }
    if (c0 == 'B' && c1 == '-' && (toupper(cmd[2]) == 'A' || toupper(cmd[2]) == 'F')) {
        if (parse_nums(cmd + 3, v, 3) < 3) { set_status(d, 30, "SYNTAX ERROR"); return; }
        if (d.readonly) { set_status(d, 26, "WRITE PROTECT ON"); return; }
        if (!valid_ts(d, v[1], v[2]) || !bam_load(d)) { set_status(d, 66, "ILLEGAL TRACK OR SECTOR", v[1], v[2]); return; }
        if (toupper(cmd[2]) == 'A' && !bam_isfree(v[1], v[2])) { set_status(d, 65, "NO BLOCK", v[1], v[2]); return; }
        bam_set(v[1], v[2], toupper(cmd[2]) == 'F');
        bam_save(d);
        return;
    }
    if (c0 == 'M' && c1 == '-') {   // memory commands: no drive CPU here
        if (toupper(cmd[2]) == 'R') {
            int n = (unsigned char)cmd[5]; if (n == 0) n = 1; if (n > 40) n = 40;
            memset(d.status, 0, sizeof(d.status));
            d.status[n] = 0; for (int i = 0; i < n; i++) d.status[i] = 0;
            d.statpos = 0;
        }
        return;
    }
    if (c0 == 'S') {
        if (d.readonly) { set_status(d, 26, "WRITE PROTECT ON"); return; }
        const char *p = strchr(cmd, ':'); p = p ? p + 1 : cmd + 1;
        char pat[17]; int n = 0; while (*p && *p != ',' && n < 16) pat[n++] = *p++; pat[n] = 0;
        int cnt = scratch(d, pat);
        set_status(d, 1, " FILES SCRATCHED", cnt, 0);
        return;
    }
    if (c0 == 'R') {
        if (d.readonly) { set_status(d, 26, "WRITE PROTECT ON"); return; }
        const char *p = strchr(cmd, ':'); p = p ? p + 1 : cmd + 1;
        const char *eq = strchr(p, '=');
        if (!eq) { set_status(d, 34, "SYNTAX ERROR"); return; }
        char nn[17] = {0}, on[17] = {0};
        memcpy(nn, p, (eq - p) < 16 ? (eq - p) : 16);
        const char *o = eq + 1; const char *oc = strchr(o, ':'); if (oc) o = oc + 1;
        strncpy(on, o, 16);
        uint8_t sec[256]; int dt, ds, off;
        if (dir_find(d, nn, sec, &dt, &ds, &off)) { set_status(d, 63, "FILE EXISTS"); return; }
        if (!dir_find(d, on, sec, &dt, &ds, &off)) { set_status(d, 62, "FILE NOT FOUND"); return; }
        memset(sec + off + 5, 0xA0, 16);
        for (int i = 0; i < 16 && nn[i]; i++) sec[off + 5 + i] = nn[i];
        wr_sector(d, dt, ds, sec);
        return;
    }
    if (c0 == 'N') {
        if (d.readonly) { set_status(d, 26, "WRITE PROTECT ON"); return; }
        const char *p = strchr(cmd, ':'); p = p ? p + 1 : cmd + 1;
        char nm[17] = {0}, id[3] = "00";
        int n = 0; while (*p && *p != ',' && n < 16) nm[n++] = *p++;
        if (*p == ',') { id[0] = p[1] ? p[1] : '0'; id[1] = p[2] ? p[2] : '0'; }
        vdrive_format(di, nm, id);
        return;
    }
    set_status(d, 31, "SYNTAX ERROR");
}

/* ---------------------------------------------------------------- public API */

void vdrive_format(int di, const char *name, const char *id) {
    drive_t &d = drv[di];
    if (d.d81) return;                 // formatting is for .d64 only
    uint8_t b[256];
    memset(b, 0, 256);
    for (int t = 1; t <= d.tracks; t++)
        for (int s = 0; s < spt(t); s++)
            if (t != 18) wr_sector(d, t, s, b);
    memset(bam, 0, sizeof(bam));
    bam81 = false;
    bam[0] = 18; bam[1] = 1; bam[2] = 0x41;
    for (int t = 1; t <= 35; t++) {
        int n = spt(t);
        bam[4 * t] = n;
        uint32_t bits = (1u << n) - 1;
        bam[4 * t + 1] = bits & 0xff; bam[4 * t + 2] = (bits >> 8) & 0xff; bam[4 * t + 3] = (bits >> 16) & 0xff;
    }
    bam_set(18, 0, false); bam_set(18, 1, false);
    memset(bam + 0x90, 0xA0, 0x1B);
    for (int i = 0; i < 16 && name[i]; i++) bam[0x90 + i] = toupper((unsigned char)name[i]);
    bam[0xA2] = id[0]; bam[0xA3] = id[1]; bam[0xA5] = '2'; bam[0xA6] = 'A';
    bam_save(d);
    memset(b, 0, 256); b[1] = 0xFF;
    wr_sector(d, 18, 1, b);
}

bool vdrive_mount(int dev, const char *path, bool readonly) {
    int di = drvidx(dev);
    if (di < 0) return false;
    vdrive_eject(dev);
    drive_t &d = drv[di];
    BYTE mode = FA_READ | (readonly ? 0 : FA_WRITE);
    if (f_open(&d.fil, path, mode) != FR_OK) {
        if (!readonly || f_open(&d.fil, path, FA_READ) != FR_OK) return false;
        readonly = true;
    }
    FSIZE_t sz = f_size(&d.fil);
    char sig[8]; UINT br = 0;
    d.g64 = (f_read(&d.fil, sig, 8, &br) == FR_OK && br == 8 && memcmp(sig, "GCR-1541", 8) == 0);
    if (d.g64) {
        // G64: raw GCR tracks (copy-protected originals); drive 8 only, read-only, true drive
        if (dev != 8) { f_close(&d.fil); return false; }
        if (!readonly) { f_close(&d.fil); f_open(&d.fil, path, FA_READ); readonly = true; }
        d.tracks = 0;
        d.d81 = false;
    } else if (sz == 819200 || sz == 822400) {
        // D81: 1581 image (822400 has an error byte per sector at the end)
        d.d81 = true;
        d.tracks = 80;
    } else {
        d.d81 = false;
        d.tracks = (sz >= 196608) ? 40 : 35;
        if (sz < 174848) { f_close(&d.fil); return false; }
    }
    d.mounted = true; d.readonly = readonly;
    strncpy(d.path, path, sizeof(d.path) - 1);
    memset(ch[di], 0, sizeof(ch[di]));
    set_status(d, 73, d.d81 ? "COPYRIGHT CBM DOS V10 1581" : "CBM DOS V2.6 1541");
    if (dev == 8 && drive1541_enabled()) drive1541_disk_changed();
    return true;
}

void vdrive_eject(int dev) {
    int di = drvidx(dev);
    if (di < 0) return;
    if (drv[di].mounted) {
        for (int i = 0; i < 16; i++) if (ch[di][i].mode == CH_WRITE) do_close(di, i);
        f_close(&drv[di].fil);
    }
    drv[di].mounted = false;
    drv[di].path[0] = 0;
    if (dev == 8 && drive1541_enabled()) drive1541_disk_changed();
}

bool vdrive_create_blank(const char *path, const char *name) {
    FIL f;
    if (f_open(&f, path, FA_CREATE_NEW | FA_WRITE) != FR_OK) return false;
    uint8_t b[256];
    memset(b, 0, 256);
    UINT n;
    for (int i = 0; i < 683; i++) f_write(&f, b, 256, &n);
    f_close(&f);
    drive_t &d = drv[1];
    bool was = d.mounted;
    char oldpath[160]; strcpy(oldpath, d.path); bool oldro = d.readonly;
    if (!vdrive_mount(9, path, false)) return false;
    vdrive_format(1, name, "01");
    if (was) vdrive_mount(9, oldpath, oldro);
    else vdrive_eject(9);
    return true;
}

// the true drive reads the image file directly: a 1541 cannot read a 1581 disk
FIL *vdrive_fil(int dev) { int di = drvidx(dev); return (di >= 0 && drv[di].mounted && !drv[di].d81) ? &drv[di].fil : nullptr; }
bool vdrive_is_d81(int dev) { int di = drvidx(dev); return di >= 0 && drv[di].mounted && drv[di].d81; }

// for the drive indicator: changes on every sector read or written
uint32_t vdrive_activity(int *dev, int *track, bool *write, uint32_t *bytes) {
    *dev = act_dev; *track = act_t; *write = act_w; *bytes = act_bytes;
    return act_seq;
}
bool vdrive_mounted(int dev) { int di = drvidx(dev); return di >= 0 && drv[di].mounted; }
bool vdrive_is_g64(int dev) { int di = drvidx(dev); return di >= 0 && drv[di].mounted && drv[di].g64; }
bool vdrive_readonly(int dev) { int di = drvidx(dev); return di >= 0 && drv[di].readonly; }
const char *vdrive_path(int dev) { int di = drvidx(dev); return di >= 0 ? drv[di].path : ""; }

bool vdrive_set_readonly(int dev, bool ro) {
    int di = drvidx(dev);
    if (di < 0 || !drv[di].mounted) return false;
    if (drv[di].g64) return false;                 // G64 images stay read-only
    char p[160]; strcpy(p, drv[di].path);
    return vdrive_mount(dev, p, ro);
}

/* ---------------------------------------------------------------- KERNAL traps */

static void rts(void) {
    uint8_t lo = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 1)];
    uint8_t hi = cpu.RAM[0x100 + (uint8_t)(cpu.sp + 2)];
    cpu.sp += 2;
    cpu.pc = (lo | (hi << 8)) + 1;
    cpu.cpustatus &= ~0x01;   // CLC
}

/* True drive mode: device 8 traffic is handed to the original KERNAL serial
 * code (and so to the emulated 1541 on the IEC bus). The trap replaced the
 * first instruction of each routine, so it is executed here, then the CPU
 * continues inside the ROM routine. */
static bool truedrive8 = false, pt_listen = false, pt_talk = false;

void vdrive_set_truedrive(bool on) { truedrive8 = on; pt_listen = pt_talk = false; }

static void setnz(uint8_t v) { cpu.cpustatus = (cpu.cpustatus & ~0x82) | (v & 0x80) | (v ? 0 : 0x02); }

static void passthrough(uint16_t addr) {
    switch (addr) {
    case 0xED09: cpu.a |= 0x40; setnz(cpu.a); cpu.pc = 0xED0E; break;   // TALK:   ORA #$40 (BIT skips LISTEN)
    case 0xED0C: cpu.a |= 0x20; setnz(cpu.a); cpu.pc = 0xED0E; break;   // LISTEN: ORA #$20
    case 0xEDB9: cpu.RAM[0x95] = cpu.a; cpu.pc = 0xEDBB; break;          // SECOND: STA $95
    case 0xEDC7: cpu.RAM[0x95] = cpu.a; cpu.pc = 0xEDC9; break;          // TKSA:   STA $95
    case 0xEDDD: {                                                       // CIOUT:  BIT $94
        uint8_t m = cpu.RAM[0x94];
        cpu.cpustatus = (cpu.cpustatus & ~0xC2) | (m & 0xC0) | ((cpu.a & m) ? 0 : 0x02);
        cpu.pc = 0xEDDF; break;
    }
    case 0xEE13: cpu.cpustatus |= 0x04; cpu.pc = 0xEE14; break;          // ACPTR:  SEI
    case 0xEDEF: cpu.cpustatus |= 0x04; cpu.pc = 0xEDF0; break;          // UNTLK:  SEI
    case 0xEDFE: cpu.a = 0x3F; setnz(cpu.a); cpu.pc = 0xEE00; break;     // UNLSN:  LDA #$3F
    }
}

void vdrive_trap(uint16_t addr) {
    uint8_t a = cpu.a;
    if (truedrive8 && drv[0].mounted && !drv[0].d81) {   // a .d81 stays on the virtual drive
        bool pt = false;
        switch (addr) {
        case 0xED0C: pt_listen = pt = ((a & 0x1F) == 8); break;
        case 0xED09: pt_talk = pt = ((a & 0x1F) == 8); break;
        case 0xEDB9: case 0xEDDD: pt = pt_listen; break;
        case 0xEDFE: pt = pt_listen; pt_listen = false; break;
        case 0xEDC7: case 0xEE13: pt = pt_talk; break;
        case 0xEDEF: pt = pt_talk; pt_talk = false; break;
        }
        if (pt) { passthrough(addr); return; }
    }
    switch (addr) {
    case 0xED0C:   // LISTEN
        listen_dev = a & 0x1F; listen_mode = 0;
        if (drvidx(listen_dev) < 0 || !drv[drvidx(listen_dev)].mounted || drv[drvidx(listen_dev)].g64) { ST |= 0x80; listen_dev = -1; }
        break;
    case 0xED09:   // TALK
        talk_dev = a & 0x1F;
        if (drvidx(talk_dev) < 0 || !drv[drvidx(talk_dev)].mounted || drv[drvidx(talk_dev)].g64) { ST |= 0x80; talk_dev = -1; }
        break;
    case 0xEDB9: { // SECOND (after LISTEN)
        if (listen_dev < 0) { ST |= 0x80; break; }
        int di = drvidx(listen_dev);
        listen_ch = a & 0x0F;
        switch (a & 0xF0) {
        case 0xF0: listen_mode = 2; namelen = 0; break;
        case 0xE0: do_close(di, listen_ch); listen_mode = 0; break;
        default:   listen_mode = 1;
                   if (listen_ch == 15) drv[di].cmdlen = 0;
                   break;
        }
        break;
    }
    case 0xEDC7:   // TKSA (after TALK)
        talk_ch = a & 0x0F;
        break;
    case 0xEDDD: { // CIOUT
        if (listen_dev < 0) { ST |= 0x80; break; }
        int di = drvidx(listen_dev);
        if (listen_mode == 2) { if (namelen < 63) namebuf[namelen++] = a; }
        else if (listen_mode == 1) {
            if (listen_ch == 15) { if (drv[di].cmdlen < 63) drv[di].cmd[drv[di].cmdlen++] = a; }
            else { write_byte(di, ch[di][listen_ch], a); act_bytes++; }
        }
        break;
    }
    case 0xEDFE: { // UNLSN
        if (listen_dev >= 0) {
            int di = drvidx(listen_dev);
            if (listen_mode == 2) {
                while (namelen && (namebuf[namelen - 1] == '\r')) namelen--;
                namebuf[namelen] = 0;
                do_open(di, listen_ch, namebuf);
            } else if (listen_mode == 1 && listen_ch == 15 && drv[di].cmdlen) {
                drive_t &d = drv[di];
                while (d.cmdlen && d.cmd[d.cmdlen - 1] == '\r') d.cmdlen--;
                d.cmd[d.cmdlen] = 0;
                exec_command(di, d.cmd);
                d.cmdlen = 0;
            }
        }
        listen_dev = -1; listen_mode = 0;
        break;
    }
    case 0xEE13: { // ACPTR
        if (talk_dev < 0) { ST |= 0x02; cpu.a = 0x0D; rts(); return; }
        bool eoi, fail;
        uint8_t b = read_byte(drvidx(talk_dev), talk_ch, &eoi, &fail);
        if (!fail && talk_ch != 15) act_bytes++;
        if (fail) ST |= 0x42;
        else if (eoi) ST |= 0x40;
        cpu.a = b;
        // set N/Z flags for the returned value
        cpu.cpustatus = (cpu.cpustatus & ~0x82) | (b & 0x80) | (b == 0 ? 0x02 : 0);
        rts();
        return;
    }
    case 0xEDEF:   // UNTLK
        talk_dev = -1;
        break;
    default:
        break;
    }
    rts();
}

void vdrive_reset_bus(void) { listen_dev = talk_dev = -1; listen_mode = 0; }
