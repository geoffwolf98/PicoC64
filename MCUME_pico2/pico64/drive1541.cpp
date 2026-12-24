/*
 *  drive1541.cpp - processor-level 1541 emulation for PicoC64 (drive 8)
 *
 *  6502/6522/GCR emulation adapted from Frodo 4 (C) Christian Bauer,
 *  GNU GPL v2 or later.  Changes for PicoC64: single-track GCR buffer
 *  regenerated on head moves, FatFs I/O through the vdrive image handle,
 *  IEC lines wired to the Teensy64 CIA2 core.
 *
 *  Frodo: https://github.com/cebix/frodo4  (GPL v2 or later, used here under v3)
 *  The 1541 DOS ROM is loaded from the SD card (roms.cpp), not included.
 *  PicoC64 changes: GPL v3 or later; see COPYING and PICOC64.md.
 */

#include <stdint.h>
#include <string.h>
extern "C" {
#include "ff.h"
}
#include "drive1541.h"
#include "vdrive.h"
#include "d1541_via.h"

#ifndef PRECISE_CPU_CYCLES
#define PRECISE_CPU_CYCLES 0
#endif

#include "disknoise.h"
#define D1541_RAMFUNC   /* whole object is placed in RAM by memmap_pico64.ld */

#include "roms.h"
uint8_t d1541_rom[16384];         // the 1541 DOS ROM, loaded from the SD card (roms.cpp)

enum { INT_VIA1IRQ, INT_VIA2IRQ, INT_RESET1541 };

/* ------------------------------------------------------------------ */
/*  GCR disk: one half-track of GCR data at a time                     */
/* ------------------------------------------------------------------ */

static const unsigned GCR_SECTOR_SIZE = 5 + 10 + 9 + 5 + 325 + 16;
static const unsigned MAX_NUM_HALFTRACKS = 84;
static const unsigned DISK_CHANGE_SEQ_CYCLES = 500000;

static const uint8_t num_sectors[41] = {
    0,
    21,21,21,21,21,21,21,21,21,21,21,21,21,21,21,21,21,
    19,19,19,19,19,19,19,
    18,18,18,18,18,18,
    17,17,17,17,17,
    17,17,17,17,17
};
static const uint16_t sector_offset[41] = {
    0,
    0,21,42,63,84,105,126,147,168,189,210,231,252,273,294,315,336,
    357,376,395,414,433,452,471,
    490,508,526,544,562,580,
    598,615,632,649,666,
    683,700,717,734,751
};

class GCRDisk {
public:
    void Reset() {
        current_halftrack = 2 * (18 - 1);
        gcr_offset = 0;
        disk_change_seq = 0;
        motor_on = false;
        disknoise_event(DN_MOTOR_OFF);
        on_sync = false;
        byte_ready = false;
    }
    void Mount(uint32_t cyc);
    void Unmount() { num_tracks = 0; loaded_halftrack = -1; g64 = false; }
    void Invalidate() { loaded_halftrack = -1; }

    void WriteSector();
    void FormatTrack();
    void SetMotor(bool on) { motor_on = on; disknoise_event(on ? DN_MOTOR_ON : DN_MOTOR_OFF); }
    void SetBitRate(uint8_t rate) {
        static const uint8_t cpb[4] = { 32, 30, 28, 26 };
        cycles_per_byte = cpb[rate];
    }
    void MoveHeadOut() {
        if (!motor_on) return;
        if (current_halftrack > 0) { --current_halftrack; disknoise_event(DN_STEP); }
        else disknoise_event(DN_KNOCK);                 // against the track 1 stop
    }
    void MoveHeadIn()  { if (motor_on && current_halftrack < MAX_NUM_HALFTRACKS - 1) { ++current_halftrack; disknoise_event(DN_STEP); } }

    bool SyncFound(uint32_t c) { rotate_disk(c); return on_sync; }
    bool ByteReady(uint32_t c) { rotate_disk(c); return byte_ready; }
    uint8_t ReadGCRByte(uint32_t c) { rotate_disk(c); byte_ready = false; return byte_latch; }
    bool WPSensorClosed(uint32_t c) {
        advance_disk_change_seq(c);
        if (disk_change_seq == 3 || disk_change_seq == 1) return true;
        if (disk_change_seq == 2) return false;
        return num_tracks && vdrive_readonly(8);
    }
    unsigned Halftrack() const { return current_halftrack; }
    bool MotorOn() const { return motor_on; }
    int Loaded() const { return loaded_halftrack; }
    uint32_t writes = 0;

    uint8_t *ram = nullptr;

private:
    bool track_data(void);
    int read_sector(unsigned track, unsigned sector, uint8_t *buf);
    bool write_sector(unsigned track, unsigned sector, const uint8_t *buf);
    void gcr_conv4(const uint8_t *from, uint8_t *to);
    void sector2gcr(unsigned track, unsigned sector, const uint8_t *block, uint8_t *gcr);
    void advance_disk_change_seq(uint32_t c) {
        if (disk_change_seq > 0 && (uint32_t)(c - disk_change_cycle) >= DISK_CHANGE_SEQ_CYCLES) {
            --disk_change_seq;
            disk_change_cycle = c;
        }
    }
    void rotate_disk(uint32_t c);

    unsigned num_tracks = 0;
    uint8_t disk_id1 = 0, disk_id2 = 0;
    unsigned current_halftrack = 34;
    int loaded_halftrack = -1;
    unsigned track_len = 0;
    uint8_t gcr[8192];                  // one track: 21 * 375 for D64, up to 7928 in a G64
    bool g64 = false;
    uint16_t g64_nht = 0;
    uint32_t g64_off[MAX_NUM_HALFTRACKS];
    uint8_t g64_speed[MAX_NUM_HALFTRACKS];   // 0-3, or 0xFF for a speed map
    uint8_t g64_cpb = 0;                // bit rate of the loaded G64 track (0 = drive's setting)
    uint32_t gcr_offset = 0;
    uint32_t cycles_per_byte = 30;
    uint32_t last_byte_cycle = 0;
    uint32_t disk_change_cycle = 0;
    uint8_t byte_latch = 0;
    uint8_t disk_change_seq = 0;
    bool motor_on = false;
    bool on_sync = false;
    bool byte_ready = false;
};

static uint8_t trackbuf[256];       // one sector at a time (was a whole track: 5 KB)

int GCRDisk::read_sector(unsigned track, unsigned sector, uint8_t *buf) {
    FIL *f = vdrive_fil(8);
    if (!f || track < 1 || track > num_tracks || sector >= num_sectors[track]) return -1;
    UINT br = 0;
    if (f_lseek(f, (FSIZE_t)(sector_offset[track] + sector) << 8) != FR_OK) return -1;
    if (f_read(f, buf, 256, &br) != FR_OK || br != 256) return -1;
    return 0;
}

bool GCRDisk::write_sector(unsigned track, unsigned sector, const uint8_t *buf) {
    FIL *f = vdrive_fil(8);
    if (!f || vdrive_readonly(8) || track < 1 || track > num_tracks || sector >= num_sectors[track]) return false;
    UINT bw = 0;
    if (f_lseek(f, (FSIZE_t)(sector_offset[track] + sector) << 8) != FR_OK) return false;
    if (f_write(f, buf, 256, &bw) != FR_OK || bw != 256) return false;
    f_sync(f);
    return true;
}

void GCRDisk::Mount(uint32_t cyc) {
    loaded_halftrack = -1;
    num_tracks = 0;
    g64 = false;
    FIL *f = vdrive_fil(8);
    if (!f) return;
    if (vdrive_is_g64(8)) {
        // G64 header: "GCR-1541", version, number of half-tracks, max track size (LE16),
        // then a 32-bit offset per half-track (track 1 first) and a 32-bit speed zone per half-track
        uint8_t h[12]; UINT br = 0;
        if (f_lseek(f, 0) != FR_OK || f_read(f, h, 12, &br) != FR_OK || br != 12) return;
        g64_nht = h[9] > MAX_NUM_HALFTRACKS ? MAX_NUM_HALFTRACKS : h[9];
        uint8_t t[4];
        for (unsigned i = 0; i < g64_nht; i++) {
            if (f_lseek(f, 12 + 4 * i) != FR_OK || f_read(f, t, 4, &br) != FR_OK) return;
            g64_off[i] = t[0] | (t[1] << 8) | (t[2] << 16) | ((uint32_t)t[3] << 24);
            if (f_lseek(f, 12 + 4 * h[9] + 4 * i) != FR_OK || f_read(f, t, 4, &br) != FR_OK) return;
            uint32_t sp = t[0] | (t[1] << 8) | (t[2] << 16) | ((uint32_t)t[3] << 24);
            g64_speed[i] = sp < 4 ? (uint8_t)sp : 0xFF;
        }
        g64 = true;
        num_tracks = 42;
        disk_change_cycle = cyc;
        disk_change_seq = 3;
        return;
    }
    FSIZE_t sz = f_size(f);
    num_tracks = (sz >= 768 * 256) ? 40 : (sz >= 683 * 256) ? 35 : 0;
    if (!num_tracks) return;
    uint8_t bam[256];
    if (read_sector(18, 0, bam) == 0) { disk_id1 = bam[162]; disk_id2 = bam[163]; }
    disk_change_cycle = cyc;
    disk_change_seq = 3;
}

static const uint16_t gcr_table[16] = {
    0x0a, 0x0b, 0x12, 0x13, 0x0e, 0x0f, 0x16, 0x17,
    0x09, 0x19, 0x1a, 0x1b, 0x0d, 0x1d, 0x1e, 0x15
};

void GCRDisk::gcr_conv4(const uint8_t *from, uint8_t *to) {
    uint16_t g;
    g = (gcr_table[*from >> 4] << 5) | gcr_table[*from & 15];
    *to++ = g >> 2;
    *to = (g << 6) & 0xc0;
    from++;
    g = (gcr_table[*from >> 4] << 5) | gcr_table[*from & 15];
    *to++ |= (g >> 4) & 0x3f;
    *to = (g << 4) & 0xf0;
    from++;
    g = (gcr_table[*from >> 4] << 5) | gcr_table[*from & 15];
    *to++ |= (g >> 6) & 0x0f;
    *to = (g << 2) & 0xfc;
    from++;
    g = (gcr_table[*from >> 4] << 5) | gcr_table[*from & 15];
    *to++ |= (g >> 8) & 0x03;
    *to = g;
}

void GCRDisk::sector2gcr(unsigned track, unsigned sector, const uint8_t *block, uint8_t *g) {
    uint8_t buf[4];
    memset(g, 0xff, 5); g += 5;                     // SYNC
    buf[0] = 0x08;                                   // header mark
    buf[1] = sector ^ track ^ disk_id2 ^ disk_id1;
    buf[2] = sector;
    buf[3] = track;
    gcr_conv4(buf, g); g += 5;
    buf[0] = disk_id2; buf[1] = disk_id1; buf[2] = 0x0f; buf[3] = 0x0f;
    gcr_conv4(buf, g); g += 5;
    memset(g, 0x55, 9); g += 9;                      // gap
    memset(g, 0xff, 5); g += 5;                      // SYNC
    uint8_t sum;
    buf[0] = 0x07;                                   // data mark
    sum  = buf[1] = block[0];
    sum ^= buf[2] = block[1];
    sum ^= buf[3] = block[2];
    gcr_conv4(buf, g); g += 5;
    for (unsigned i = 3; i < 255; i += 4) {
        sum ^= buf[0] = block[i];
        sum ^= buf[1] = block[i + 1];
        sum ^= buf[2] = block[i + 2];
        sum ^= buf[3] = block[i + 3];
        gcr_conv4(buf, g); g += 5;
    }
    sum ^= buf[0] = block[255];
    buf[1] = sum; buf[2] = 0; buf[3] = 0;
    gcr_conv4(buf, g); g += 5;
    memset(g, 0x55, 16);                             // gap
}

// make sure the GCR buffer holds the current half-track; false = no data here
bool GCRDisk::track_data(void) {
    if (g64) {
        if (loaded_halftrack == (int)current_halftrack) return true;
        if (current_halftrack >= g64_nht || !g64_off[current_halftrack]) return false;
        FIL *f = vdrive_fil(8);
        uint8_t l[2]; UINT br = 0;
        if (!f || f_lseek(f, g64_off[current_halftrack]) != FR_OK || f_read(f, l, 2, &br) != FR_OK || br != 2)
            return false;
        unsigned len = l[0] | (l[1] << 8);
        if (len == 0) return false;
        if (len > sizeof(gcr)) len = sizeof(gcr);
        if (f_read(f, gcr, len, &br) != FR_OK || br != len) return false;
        track_len = len;
        uint8_t sp = g64_speed[current_halftrack];
        static const uint8_t cpb[4] = { 32, 30, 28, 26 };
        g64_cpb = sp < 4 ? cpb[sp] : 0;       // speed maps (>3) not supported: use the drive's rate
        loaded_halftrack = current_halftrack;
        if (gcr_offset >= track_len) gcr_offset %= track_len;
        return true;
    }
    if (current_halftrack & 1) return false;
    unsigned track = current_halftrack / 2 + 1;
    if (track > num_tracks) return false;
    if (loaded_halftrack == (int)current_halftrack) return true;
    FIL *f = vdrive_fil(8);
    unsigned ns = num_sectors[track];
    UINT br = 0;
    if (!f || f_lseek(f, (FSIZE_t)sector_offset[track] << 8) != FR_OK) { loaded_halftrack = -1; return false; }
    for (unsigned s = 0; s < ns; s++) {
        if (f_read(f, trackbuf, 256, &br) != FR_OK || br != 256) { loaded_halftrack = -1; return false; }
        sector2gcr(track, s, trackbuf, gcr + s * GCR_SECTOR_SIZE);
    }
    track_len = ns * GCR_SECTOR_SIZE;
    loaded_halftrack = current_halftrack;
    if (gcr_offset >= track_len) gcr_offset %= track_len;
    return true;
}

D1541_RAMFUNC void GCRDisk::rotate_disk(uint32_t c) {
    advance_disk_change_seq(c);
    if (motor_on && disk_change_seq == 0 && num_tracks && track_data()) {
        uint32_t cpb = (g64 && g64_cpb) ? g64_cpb : cycles_per_byte;
        uint32_t elapsed = c - last_byte_cycle;
        uint32_t advance = elapsed / cpb;
        if (advance > 0) {
            gcr_offset += advance;
            while (gcr_offset >= track_len) gcr_offset -= track_len;
            const uint8_t *p = gcr + gcr_offset;
            uint8_t prev = gcr_offset ? p[-1] : gcr[track_len - 1];
            on_sync = ((prev & 0x03) == 0x03) && (p[0] == 0xff);
            if (!on_sync) {
                if (!byte_ready) { byte_latch = p[0]; byte_ready = true; }
            } else {
                byte_ready = false;
            }
            last_byte_cycle += advance * cpb;
        }
    } else {
        last_byte_cycle = c;
        on_sync = false;
        byte_ready = false;
    }
}

void GCRDisk::WriteSector() {
    if (g64) return;                       // G64 images are read-only
    unsigned track = ram[0x18];
    unsigned sector = ram[0x19];
    uint16_t buf = ram[0x30] | (ram[0x31] << 8);
    writes++;
    if (buf <= 0x0700 && write_sector(track, sector, ram + buf)) {
        if (loaded_halftrack == (int)((track - 1) * 2))
            sector2gcr(track, sector, ram + buf, gcr + sector * GCR_SECTOR_SIZE);
    }
}

void GCRDisk::FormatTrack() {
    if (g64) return;
    unsigned track = ram[0x51];
    uint8_t bufnum = ram[0x3d];
    disk_id1 = ram[0x12 + bufnum];
    disk_id2 = ram[0x13 + bufnum];
    uint8_t buf[256];
    memset(buf, 1, 256);
    buf[0] = 0x4b;
    writes++;
    if (track < 1 || track > num_tracks) return;
    for (unsigned s = 0; s < num_sectors[track]; s++) write_sector(track, s, buf);
    loaded_halftrack = -1;
}

/* ------------------------------------------------------------------ */
/*  1541 6502                                                          */
/* ------------------------------------------------------------------ */

static uint8_t c64_iec = 0x38;      // C64 side IEC lines (bit5 DATA, bit4 CLK, bit3 ATN), 1 = released

class MOS6502_1541 {
public:
    MOS6502_1541(GCRDisk *gcr, uint8_t *Ram, uint8_t *Rom)
        : ram(Ram), rom(Rom), the_gcr_disk(gcr), v1(this, INT_VIA1IRQ), v2(this, INT_VIA2IRQ) {
        a = x = y = 0; sp = 0xff;
        n_flag = z_flag = 0;
        v_flag = d_flag = c_flag = false;
        i_flag = true;
        cycle_counter = 0;
        borrowed_cycles = 0;
        via1 = &v1;
        via2 = &v2;
        Reset();
    }
    int EmulateLine(int cycles_left);
    void CountVIATimers(int cycles) { via1->CountTimers(cycles); via2->CountTimers(cycles); }
    void Reset();
    void AsyncReset() { int_line[INT_RESET1541] = true; Idle = false; Waiting = false; }
    uint32_t CycleCounter() const { return cycle_counter; }
    void TriggerInterrupt(unsigned which) { int_line[which] = true; Idle = false; Waiting = false; }
    void ClearInterrupt(unsigned which) { int_line[which] = false; }
    void TriggerIECInterrupt() { via1->TriggerCA1Interrupt(); }
    uint8_t CalcIECLines() const {
        uint8_t iec = IECLines & c64_iec;
        iec &= ((iec ^ atn_ack) << 2) | 0xdf;       // ATN acknowledge pulls DATA low
        return iec;
    }
    uint8_t IECLines;
    bool Idle;
    bool jammed;
    uint16_t PC() const { return pc; }
    bool Waiting = false;          // spinning on an IEC poll loop, sleep until the bus changes
    bool CheckWaitLoop();
    bool IRQ_PENDING_EXT() const { return (int_line[INT_VIA1IRQ] || int_line[INT_VIA2IRQ]) && !i_flag; }
    uint8_t LedPort() const { return via2->PBOut() & 0x08; }

private:
    inline uint8_t read_byte(uint16_t adr) {
        if (adr >= 0x8000) return rom[adr & 0x3fff];
        if (adr < 0x0800) return ram[adr];
        return read_io(adr);
    }
    uint8_t read_io(uint16_t adr);
    uint16_t read_word(uint16_t adr) { return read_byte(adr) | (read_byte(adr + 1) << 8); }
    void write_byte(uint16_t adr, uint8_t byte);
    void set_iec_lines(uint8_t inv_out) {
        IECLines = ((inv_out & 0x02) << 4) | ((inv_out & 0x08) << 1) | 0x08;
        atn_ack = (~inv_out & 0x10) >> 1;
    }
    bool set_overflow_enabled() const { return (via2->PCR() & 0x0e) == 0x0e; }
    uint8_t read_zp(uint16_t adr) { return ram[adr & 0xff]; }
    uint16_t read_zp_word(uint16_t adr) { return ram[adr & 0xff] | (ram[(adr + 1) & 0xff] << 8); }
    void write_zp(uint16_t adr, uint8_t byte) { ram[adr & 0xff] = byte; }
    void illegal_op(uint16_t adr) { jammed = true; --pc; }
    void do_adc(uint8_t byte);
    void do_sbc(uint8_t byte);

    uint8_t *ram;
    uint8_t *rom;
    GCRDisk *the_gcr_disk;
    uint32_t cycle_counter;
    bool int_line[3];
    bool nmi_triggered;
    uint8_t n_flag, z_flag;
    bool v_flag, d_flag, i_flag, c_flag;
    uint8_t a, x, y, sp;
    uint16_t pc;
    int borrowed_cycles;
    uint8_t atn_ack;
    MOS6522 v1, v2;
    MOS6522 *via1, *via2;
};

void MOS6502_1541::Reset() {
    int_line[INT_VIA1IRQ] = int_line[INT_VIA2IRQ] = int_line[INT_RESET1541] = false;
    nmi_triggered = false;
    IECLines = 0x38;
    atn_ack = 0x08;
    via1->Reset();
    via2->Reset();
    Idle = false;
    Waiting = false;
    pc = read_word(0xfffc);
    jammed = false;
}

D1541_RAMFUNC uint8_t MOS6502_1541::read_io(uint16_t adr) {
    if ((adr & 0x1800) == 0x0000) return ram[adr & 0x07ff];
    if ((adr & 0x1c00) == 0x1800) {
        switch (adr & 0xf) {
        case 0: {
            uint8_t iec = ~CalcIECLines();
            uint8_t in = ((iec & 0x20) >> 5) | ((iec & 0x10) >> 2) | ((iec & 0x08) << 4) | 0x1a;
            via1->SetPBIn(in);
            break;
        }
        case 1: case 15:
            via1->SetPAIn(0xff);
            break;
        }
        return via1->ReadRegister(adr);
    }
    if ((adr & 0x1c00) == 0x1c00) {
        switch (adr & 0xf) {
        case 0: {
            uint8_t in = the_gcr_disk->WPSensorClosed(cycle_counter) ? 0 : 0x10;
            if (!the_gcr_disk->SyncFound(cycle_counter)) in |= 0x80;
            via2->SetPBIn(in);
            break;
        }
        case 1: case 15:
            via2->SetPAIn(the_gcr_disk->ReadGCRByte(cycle_counter));
            break;
        }
        return via2->ReadRegister(adr);
    }
    return adr >> 8;
}

D1541_RAMFUNC void MOS6502_1541::write_byte(uint16_t adr, uint8_t byte) {
    if (adr >= 0x8000) return;
    if ((adr & 0x1800) == 0x0000) { ram[adr & 0x07ff] = byte; return; }
    if ((adr & 0x1c00) == 0x1800) {
        via1->WriteRegister(adr, byte);
        if ((adr & 0xf) == 0 || (adr & 0xf) == 2) set_iec_lines(~(via1->PBOut()));
        return;
    }
    if ((adr & 0x1c00) == 0x1c00) {
        uint8_t old_pb_out = via2->PBOut();
        via2->WriteRegister(adr, byte);
        if ((adr & 0xf) == 0 || (adr & 0xf) == 2) {
            uint8_t pb_out = via2->PBOut();
            uint8_t changed = old_pb_out ^ pb_out;
            if (changed & 0x03) {
                if ((old_pb_out & 3) == ((pb_out + 1) & 3)) the_gcr_disk->MoveHeadOut();
                else if ((old_pb_out & 3) == ((pb_out - 1) & 3)) the_gcr_disk->MoveHeadIn();
            }
            if (changed & 0x04) the_gcr_disk->SetMotor(pb_out & 0x04);
            if (changed & 0x60) the_gcr_disk->SetBitRate((pb_out >> 5) & 0x03);
        }
    }
}

void MOS6502_1541::do_adc(uint8_t byte) {
    if (!d_flag) {
        uint16_t tmp = a + byte + (c_flag ? 1 : 0);
        c_flag = tmp > 0xff;
        v_flag = !((a ^ byte) & 0x80) && ((a ^ tmp) & 0x80);
        z_flag = n_flag = a = tmp;
    } else {
        uint16_t al, ah;
        al = (a & 0x0f) + (byte & 0x0f) + (c_flag ? 1 : 0);
        if (al > 9) al += 6;
        ah = (a >> 4) + (byte >> 4);
        if (al > 0x0f) ah++;
        z_flag = a + byte + (c_flag ? 1 : 0);
        n_flag = ah << 4;
        v_flag = (((ah << 4) ^ a) & 0x80) && !((a ^ byte) & 0x80);
        if (ah > 9) ah += 6;
        c_flag = ah > 0x0f;
        a = (ah << 4) | (al & 0x0f);
    }
}

void MOS6502_1541::do_sbc(uint8_t byte) {
    uint16_t tmp = a - byte - (c_flag ? 0 : 1);
    if (!d_flag) {
        c_flag = tmp < 0x100;
        v_flag = ((a ^ tmp) & 0x80) && ((a ^ byte) & 0x80);
        z_flag = n_flag = a = tmp;
    } else {
        uint16_t al, ah;
        al = (a & 0x0f) - (byte & 0x0f) - (c_flag ? 0 : 1);
        ah = (a >> 4) - (byte >> 4);
        if (al & 0x10) { al -= 6; ah--; }
        if (ah & 0x10) ah -= 6;
        c_flag = tmp < 0x100;
        v_flag = ((a ^ tmp) & 0x80) && ((a ^ byte) & 0x80);
        z_flag = n_flag = tmp;
        a = (ah << 4) | (al & 0x0f);
    }
}

D1541_RAMFUNC int MOS6502_1541::EmulateLine(int cycles_left) {
    const int cycles_start = cycles_left;
    uint8_t tmp, tmp2;
    uint16_t adr, tmp_adr;
    int last_cycles = 0;

#define IS_CPU_1541
#define RESET_PENDING (int_line[INT_RESET1541])
#define IRQ_PENDING (int_line[INT_VIA1IRQ] || int_line[INT_VIA2IRQ])
#define CHECK_SO \
    if (set_overflow_enabled() && the_gcr_disk->ByteReady(cycle_counter)) { \
        v_flag = true; \
    }

#include "d1541_emulline.h"

        case 0xf2:      // extension opcodes from the patched ROM
            if (pc < 0xc000) {
                illegal_op(pc - 1);
            } else switch (read_byte_imm()) {
                case 0x00:  // DOS idle loop: sleep if no error and no attention
                    Idle = !(ram[0x26c] | ram[0x7c]);
                    jump(0xebff);
                    break;
                case 0x01:  // write sector
                    the_gcr_disk->WriteSector();
                    jump(0xf5dc);
                    break;
                case 0x02:  // format track
                    the_gcr_disk->FormatTrack();
                    jump(0xfd8b);
                    break;
                default:
                    illegal_op(pc - 1);
                    break;
            }
            ENDOP(2);
        }

        cycle_counter += last_cycles;
    }
    return cycles_start - cycles_left;     // cycles used (runs until the budget is exceeded)
}

/* Busy-wait detection: loops such as  LDA $1800 / BPL *-3  or
 * LDA $1800 / AND #m / BNE *-5  only watch the IEC inputs, so the drive can
 * sleep until the C64 changes the bus (or an interrupt arrives). */
D1541_RAMFUNC bool MOS6502_1541::CheckWaitLoop() {
    uint8_t op = read_byte(pc);
    if ((op != 0xad && op != 0x2c) || read_byte(pc + 1) != 0x00 || read_byte(pc + 2) != 0x18) return false;
    uint8_t br = read_byte(pc + 3), off = read_byte(pc + 4), mask = 0xff;
    bool is_and = false;
    if (op == 0xad && br == 0x29) {                // LDA $1800 / AND #m / Bxx *-5
        mask = off; br = read_byte(pc + 5); off = read_byte(pc + 6);
        if (off != 0xf9) return false;
        is_and = true;
    } else if (off != 0xfb) return false;           // LDA|BIT $1800 / Bxx *-3
    uint8_t v = read_io(0x1800);
    uint8_t r = v & mask;
    bool nf = r & 0x80, vf = v & 0x40, zf = (op == 0x2c) ? ((a & v) == 0) : (r == 0);
    bool taken;
    switch (br) {
    case 0x10: taken = !nf; break;
    case 0x30: taken = nf; break;
    case 0x50: if (op != 0x2c || is_and) return false; taken = !vf; break;
    case 0x70: if (op != 0x2c || is_and) return false; taken = vf; break;
    case 0xd0: taken = !zf; break;
    case 0xf0: taken = zf; break;
    default: return false;
    }
    if (!taken || IRQ_PENDING_EXT()) return false;
    Waiting = true;
    return true;
}

/* VIA bodies (Frodo VIA.cpp, non-SC) */
void MOS6522::Reset() {
    pra = ddra = prb = ddrb = 0;
    t1c = t1l = t2c = t2l = 0xffff;
    sr = 0;
    acr = pcr = 0;
    ifr = ier = 0;
    t1_irq_blocked = false;
    t2_irq_blocked = false;
}
void MOS6522::clear_irq(uint8_t flag) {
    ifr &= ~flag;
    if ((ifr & ier & 0x7f) == 0) {
        ifr &= 0x7f;
        the_cpu->ClearInterrupt(irq_type);
    }
}
inline void MOS6522::trigger_irq() {
    ifr |= 0x80;
    the_cpu->TriggerInterrupt(irq_type);
}
void MOS6522::TriggerCA1Interrupt() {
    if (pcr & 0x01) {
        ifr |= 0x02;
        if (ier & 0x02) trigger_irq();
    }
}
D1541_RAMFUNC void MOS6522::CountTimers(int cycles) {
    unsigned long tmp;
    t1c = tmp = t1c - cycles;
    if (tmp > 0xffff) {
        if (!t1_irq_blocked) {
            ifr |= 0x40;
            if (ier & 0x40) trigger_irq();
        }
        if ((acr & 0x40) == 0) t1_irq_blocked = true;
        t1c = t1l;
    }
    if ((acr & 0x20) == 0) {
        t2c = tmp = t2c - cycles;
        if (tmp > 0xffff) {
            if (!t2_irq_blocked) {
                t2_irq_blocked = true;
                ifr |= 0x20;
                if (ier & 0x20) trigger_irq();
            }
        }
    }
}
void MOS6522::GetState(MOS6522State *) const {}
void MOS6522::SetState(const MOS6522State *) {}

/* ------------------------------------------------------------------ */
/*  Glue                                                               */
/* ------------------------------------------------------------------ */

static uint8_t d_ram[2048];
static uint8_t *d_rom = nullptr;
static GCRDisk d_gcr_obj;
static MOS6502_1541 d_cpu_obj(&d_gcr_obj, d_ram, d1541_rom);
static GCRDisk *d_gcr = nullptr;
static MOS6502_1541 *d_cpu = nullptr;
bool drive1541_on = false;
#define d_on drive1541_on
static int d_debt = 0, d_pend = 0;
bool d_wait_detect = true;
static uint8_t d_chk = 0;
uint32_t drive1541_icount = 0;

static void patch(uint16_t off, const uint8_t *p, unsigned n) { memcpy(d_rom + off, p, n); }

static void d_patch(void) {
    d_rom = d1541_rom;                  // in .data (RAM), patched in place
    static const uint8_t p_nop[]  = { 0xea, 0xea };
    static const uint8_t p_idle[] = { 0xf2, 0x00 };
    static const uint8_t p_wr[]   = { 0x20, 0xf2, 0xf5, 0xf2, 0x01 };
    static const uint8_t p_fmt[]  = { 0xf2, 0x02 };
    static const uint8_t f1[] = { 0xfb, 0x4c, 0xc9, 0xea };     // fast reset: skip ZP test
    static const uint8_t f2[] = { 0x4c, 0xea, 0xea };           // skip ROM test
    static const uint8_t f3[] = { 0x4c, 0x22, 0xeb };           // skip RAM test
    static const uint8_t f4[] = { 0xea, 0xea, 0xa9, 0x00 };
    patch(0x2ab1, f1, 4); patch(0x2ad1, f2, 3); patch(0x2b00, f3, 3); patch(0x2af2, f4, 4);
    patch(0x2ae4, p_nop, 2); patch(0x2ae8, p_nop, 2);
    patch(0x2c9b, p_idle, 2); patch(0x3594, p_wr, 5); patch(0x3b0c, p_fmt, 2);
}

// PicoC64: a cartridge borrows d1541_rom (cart.cpp); when the 1541 ROM is read back in from the
// SD card it needs the same patches again
void drive1541_rom_reloaded(void) { if (d_cpu) d_patch(); }

static bool d_init(void) {
    if (d_cpu) return true;
    d_patch();
    d_gcr = &d_gcr_obj;
    d_gcr->ram = d_ram;
    memset(d_ram, 0, sizeof(d_ram));
    d_cpu = &d_cpu_obj;
    d_cpu->Reset();
    return true;
}

void drive1541_enable(bool on) {
    if (!on) disknoise_event(DN_MOTOR_OFF);
    if (on && !d1541_rom_loaded) on = false;          // no 1541 ROM on the SD card: no true drive
    if (on && !d_init()) return;
    d_on = on;
    if (on) {
        drive1541_reset();
        drive1541_disk_changed();
    }
    vdrive_set_truedrive(on);
}

bool drive1541_enabled(void) { return d_on; }

void drive1541_reset(void) {
    if (!d_cpu) return;
    memset(d_ram, 0, sizeof(d_ram));
    d_gcr->Reset();
    d_cpu->Reset();
    d_debt = 0;
}

void drive1541_disk_changed(void) {
    if (!d_cpu) return;
    if (vdrive_mounted(8)) d_gcr->Mount(d_cpu->CycleCounter());
    else d_gcr->Unmount();
    d_cpu->Idle = false;
    d_cpu->Waiting = false;
}

D1541_RAMFUNC void drive1541_run(int cycles) {
    // VIA timers are counted in batches (Frodo counts once per raster line)
    d_pend += cycles;
    if (d_pend >= 63) { d_cpu->CountVIATimers(d_pend); d_pend = 0; }
    if (d_cpu->Idle || d_cpu->Waiting) { d_debt = 0; return; }
    d_debt += cycles;
    if (d_debt > 0) { d_debt -= d_cpu->EmulateLine(d_debt); drive1541_icount++; }
    if (d_cpu->Idle || (d_wait_detect && !(++d_chk & 7) && d_cpu->CheckWaitLoop())) d_debt = 0;
}

D1541_RAMFUNC void drive1541_c64_out(uint8_t pra, uint8_t ddra) {
    uint8_t old = c64_iec;
    c64_iec = ~pra & ddra & 0x38;           // 1 = released (DDR input = 7406 pulls line low)
    if (!d_on) return;
    if (old != c64_iec) d_cpu->Waiting = false;
    if ((old & 0x08) && !(c64_iec & 0x08)) d_cpu->TriggerIECInterrupt();   // ATN 1->0
}

D1541_RAMFUNC uint8_t drive1541_c64_in(void) {
    if (!d_on) return 0;
    return (d_cpu->CalcIECLines() & 0x30) << 2;  // bit7 DATA, bit6 CLK
}

uint8_t *drive1541_ram(void) { return d_ram; }
void drive1541_status(int *track, bool *motor, uint32_t *writes) {
    *track = d_gcr ? d_gcr->Halftrack() / 2 + 1 : 0;
    *motor = d_on && d_gcr && d_gcr->MotorOn();
    *writes = d_gcr ? d_gcr->writes : 0;
}
bool drive1541_led(void) { return d_on && d_cpu && d_cpu->LedPort(); }
bool drive1541_busy(void) { return d_on && d_cpu && !d_cpu->Idle && !d_cpu->Waiting; }

#ifndef PICO_BUILD
#include <stdio.h>
void drive1541_debug(void) {
    if (!d_cpu) return;
    printf("drv pc=$%04X ht=%u (T%u) motor=%d loaded=%d jam=%d iec=%02X c64=%02X\n", d_cpu->PC(), d_gcr->Halftrack(),
           d_gcr->Halftrack() / 2 + 1, d_gcr->MotorOn(), d_gcr->Loaded(), d_cpu->jammed, d_cpu->IECLines, c64_iec);
}
#endif
