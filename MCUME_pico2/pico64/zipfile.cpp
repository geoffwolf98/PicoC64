/*
 * zipfile.cpp - read .zip archives from the SD card for PicoC64: list the
 * entries, and extract one (stored or deflated) to a file.
 *
 * The deflate decoder is simimod's inflate.c (0BSD, geoffwolf98), itself
 * altered from puff.c, Copyright (C) 2002-2013 Mark Adler, under the zlib
 * licence:
 *   This software is provided 'as-is', without any express or implied
 *   warranty.  In no event will the author be held liable for any damages
 *   arising from the use of this software.  Permission is granted to
 *   anyone to use this software for any purpose, including commercial
 *   applications, and to alter it and redistribute it freely, subject to
 *   the following restrictions: 1. The origin of this software must not
 *   be misrepresented; you must not claim that you wrote the original
 *   software.  If you use this software in a product, an acknowledgment
 *   in the product documentation would be appreciated but is not
 *   required.  2. Altered source versions must be plainly marked as
 *   such, and must not be misrepresented as being the original software.
 *   3. This notice may not be removed or altered from any source
 *   distribution.
 * Altered for PicoC64: streaming input from a FatFs file, output through a
 * 32 KB ring window flushed to a file, so archives of any size can be
 * extracted with the window borrowed from the idle frame buffer.
 *
 * PicoC64 changes: GPL v3 or later; see COPYING and PICOC64.md.
 */
#include <stdint.h>
#include <string.h>
#include <ctype.h>
extern "C" {
#include "ff.h"
}
#include "zipfile.h"

/* ---------------------------------------------------------- streaming inflate */

#define MAXBITS 15
#define MAXLCODES 286
#define MAXDCODES 30
#define FIXLCODES 288
#define WSIZE 32768u

typedef struct {
    FIL *fin;
    uint32_t inleft;                 // compressed bytes still to read from the file
    uint8_t *ibuf; uint32_t ipos, ilen;
    uint32_t bitbuf; int bitcnt;
    uint8_t *win; uint32_t outpos;   // total bytes produced; window index = outpos % WSIZE
    uint32_t outlen;                 // expected size
    FIL *fout;
    uint32_t flushed;
    int err;
} st_t;

typedef struct {
    int16_t count[MAXBITS + 1];
    int16_t symbol[FIXLCODES];
} huff_t;

static huff_t lencode, distcode;
static int16_t lengths[MAXLCODES + MAXDCODES];
static const uint32_t IBUF = 4096;

static int in_byte(st_t *s) {
    if (s->ipos >= s->ilen) {
        if (!s->inleft) { s->err = 1; return -1; }
        UINT n = s->inleft < IBUF ? s->inleft : IBUF, br = 0;
        if (f_read(s->fin, s->ibuf, n, &br) != FR_OK || br != n) { s->err = 1; return -1; }
        s->inleft -= n; s->ilen = n; s->ipos = 0;
    }
    return s->ibuf[s->ipos++];
}

static void flush(st_t *s) {
    uint32_t n = s->outpos - s->flushed;     // never more than WSIZE
    uint32_t start = s->flushed % WSIZE;
    UINT bw;
    while (n && !s->err) {
        uint32_t k = (start + n > WSIZE) ? WSIZE - start : n;
        if (f_write(s->fout, s->win + start, k, &bw) != FR_OK || bw != k) s->err = 1;
        s->flushed += k; n -= k; start = 0;
    }
}

static inline void out_byte(st_t *s, uint8_t b) {
    s->win[s->outpos % WSIZE] = b;
    s->outpos++;
    if (s->outpos - s->flushed == WSIZE) flush(s);
}

static int bits(st_t *s, int need) {
    uint32_t val = s->bitbuf;
    while (s->bitcnt < need) {
        int b = in_byte(s);
        if (b < 0) return 0;
        val |= (uint32_t)b << s->bitcnt;
        s->bitcnt += 8;
    }
    s->bitbuf = val >> need;
    s->bitcnt -= need;
    return (int)(val & ((1u << need) - 1));
}

static int stored(st_t *s) {
    s->bitbuf = 0; s->bitcnt = 0;
    int a = in_byte(s), b = in_byte(s), c = in_byte(s), d = in_byte(s);
    if (s->err) return -1;
    uint32_t len = a | (b << 8);
    if ((c ^ 0xff) != (int)(len & 0xff) || (d ^ 0xff) != (int)(len >> 8)) return -1;
    while (len--) { int v = in_byte(s); if (v < 0) return -1; out_byte(s, (uint8_t)v); }
    return 0;
}

static int decode(st_t *s, const huff_t *h) {
    int len, code = 0, first = 0, count, index = 0;
    for (len = 1; len <= MAXBITS; len++) {
        code |= bits(s, 1);
        if (s->err) return -1;
        count = h->count[len];
        if (code - count < first) return h->symbol[index + (code - first)];
        index += count; first += count; first <<= 1; code <<= 1;
    }
    return -1;
}

static int construct(huff_t *h, const int16_t *length, int n) {
    int sym, len, left;
    int16_t offs[MAXBITS + 1];
    for (len = 0; len <= MAXBITS; len++) h->count[len] = 0;
    for (sym = 0; sym < n; sym++) h->count[length[sym]]++;
    if (h->count[0] == n) return 0;
    left = 1;
    for (len = 1; len <= MAXBITS; len++) {
        left <<= 1; left -= h->count[len];
        if (left < 0) return left;
    }
    offs[1] = 0;
    for (len = 1; len < MAXBITS; len++) offs[len + 1] = (int16_t)(offs[len] + h->count[len]);
    for (sym = 0; sym < n; sym++)
        if (length[sym] != 0) h->symbol[offs[length[sym]]++] = (int16_t)sym;
    return left;
}

static int codes(st_t *s, const huff_t *lc, const huff_t *dc) {
    static const uint16_t lbase[29] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
                                        35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258 };
    static const uint8_t lext[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
                                      3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
    static const uint16_t dbase[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
                                        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
                                        8193, 12289, 16385, 24577 };
    static const uint8_t dext[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
                                      7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };
    for (;;) {
        int sym = decode(s, lc);
        if (sym < 0) return -1;
        if (sym < 256) {
            out_byte(s, (uint8_t)sym);
        } else if (sym == 256) {
            return 0;
        } else {
            sym -= 257;
            if (sym >= 29) return -1;
            uint32_t len = lbase[sym] + (uint32_t)bits(s, lext[sym]);
            sym = decode(s, dc);
            if (sym < 0 || sym >= 30) return -1;
            uint32_t dist = dbase[sym] + (uint32_t)bits(s, dext[sym]);
            if (s->err || dist > s->outpos || dist > WSIZE) return -1;
            while (len--) out_byte(s, s->win[(s->outpos - dist) % WSIZE]);
        }
        if (s->err || s->outpos > s->outlen) return -1;
    }
}

static int fixed(st_t *s) {
    static bool built;
    static huff_t flen, fdist;
    if (!built) {
        int sym;
        for (sym = 0; sym < 144; sym++) lengths[sym] = 8;
        for (; sym < 256; sym++) lengths[sym] = 9;
        for (; sym < 280; sym++) lengths[sym] = 7;
        for (; sym < FIXLCODES; sym++) lengths[sym] = 8;
        construct(&flen, lengths, FIXLCODES);
        for (sym = 0; sym < MAXDCODES; sym++) lengths[sym] = 5;
        construct(&fdist, lengths, MAXDCODES);
        built = true;
    }
    return codes(s, &flen, &fdist);
}

static int dynamic(st_t *s) {
    static const uint8_t order[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
    int nlen = bits(s, 5) + 257, ndist = bits(s, 5) + 1, ncode = bits(s, 4) + 4, index, err;
    if (s->err || nlen > MAXLCODES || ndist > MAXDCODES) return -1;
    for (index = 0; index < ncode; index++) lengths[order[index]] = (int16_t)bits(s, 3);
    for (; index < 19; index++) lengths[order[index]] = 0;
    if (s->err || construct(&lencode, lengths, 19) != 0) return -1;
    index = 0;
    while (index < nlen + ndist) {
        int sym = decode(s, &lencode), len = 0, rep;
        if (sym < 0) return -1;
        if (sym < 16) { lengths[index++] = (int16_t)sym; continue; }
        if (sym == 16) {
            if (index == 0) return -1;
            len = lengths[index - 1];
            rep = 3 + bits(s, 2);
        } else if (sym == 17) rep = 3 + bits(s, 3);
        else rep = 11 + bits(s, 7);
        if (s->err || index + rep > nlen + ndist) return -1;
        while (rep--) lengths[index++] = (int16_t)len;
    }
    if (lengths[256] == 0) return -1;
    err = construct(&lencode, lengths, nlen);
    if (err < 0 || (err > 0 && nlen - lencode.count[0] != 1)) return -1;
    err = construct(&distcode, lengths + nlen, ndist);
    if (err < 0 || (err > 0 && ndist - distcode.count[0] != 1)) return -1;
    return codes(s, &lencode, &distcode);
}

/* ------------------------------------------------------------------- zip */

static uint16_t le16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t le32(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

// find the central directory: returns the entry count (offset in *cd_off), or -1.
// The end record is the last 22 bytes plus any archive comment; comments up to ~500 bytes are handled.
static int find_cd(FIL *f, uint32_t *cd_off) {
    uint8_t b[528]; UINT br;
    FSIZE_t sz = f_size(f);
    uint32_t span = sz < sizeof(b) ? (uint32_t)sz : sizeof(b);
    if (span < 22 || f_lseek(f, sz - span) != FR_OK || f_read(f, b, span, &br) != FR_OK || br != span) return -1;
    for (int i = (int)span - 22; i >= 0; i--)
        if (b[i] == 'P' && b[i + 1] == 'K' && b[i + 2] == 5 && b[i + 3] == 6) {
            *cd_off = le32(b + i + 16);
            return le16(b + i + 10);
        }
    return -1;
}

static bool ends_with_any(const char *name, const char *exts) {
    // exts like ".D64|.G64|.PRG"
    size_t n = strlen(name);
    const char *e = exts;
    while (*e) {
        const char *bar = strchr(e, '|');
        size_t k = bar ? (size_t)(bar - e) : strlen(e);
        if (n >= k && strncasecmp(name + n - k, e, k) == 0) return true;
        if (!bar) break;
        e = bar + 1;
    }
    return false;
}

int zip_list(const char *zippath, const char *exts, char (*names)[96], int maxn) {
    FIL f;
    if (f_open(&f, zippath, FA_READ) != FR_OK) return -1;
    uint32_t off;
    int n = find_cd(&f, &off), count = 0;
    uint8_t h[46]; UINT br;
    for (int i = 0; i < n && count < maxn; i++) {
        if (f_lseek(&f, off) != FR_OK || f_read(&f, h, 46, &br) != FR_OK || br != 46 || le32(h) != 0x02014b50) break;
        uint16_t nl = le16(h + 28), xl = le16(h + 30), cl = le16(h + 32);
        char name[96];
        UINT k = nl < sizeof(name) - 1 ? nl : sizeof(name) - 1;
        if (f_read(&f, name, k, &br) != FR_OK) break;
        name[k] = 0;
        off += 46 + nl + xl + cl;
        uint16_t method = le16(h + 10);
        if ((method != 0 && method != 8) || !name[0] || name[strlen(name) - 1] == '/') continue;
        if (!ends_with_any(name, exts)) continue;
        strcpy(names[count++], name);
    }
    f_close(&f);
    return count;
}

int zip_extract(const char *zippath, const char *entry, const char *outpath, uint8_t *work) {
    FIL f, o;
    if (f_open(&f, zippath, FA_READ) != FR_OK) return -1;
    uint32_t off;
    int n = find_cd(&f, &off), rc = -2;
    uint8_t h[46]; UINT br;
    for (int i = 0; i < n; i++) {
        if (f_lseek(&f, off) != FR_OK || f_read(&f, h, 46, &br) != FR_OK || br != 46 || le32(h) != 0x02014b50) break;
        uint16_t nl = le16(h + 28), xl = le16(h + 30), cl = le16(h + 32);
        char name[96];
        UINT k = nl < sizeof(name) - 1 ? nl : sizeof(name) - 1;
        f_read(&f, name, k, &br);
        name[k] = 0;
        off += 46 + nl + xl + cl;
        if (strcmp(name, entry)) continue;
        uint16_t method = le16(h + 10);
        uint32_t csize = le32(h + 20), usize = le32(h + 24), loff = le32(h + 42);
        uint8_t lh[30];
        if (f_lseek(&f, loff) != FR_OK || f_read(&f, lh, 30, &br) != FR_OK || le32(lh) != 0x04034b50) break;
        if (f_lseek(&f, loff + 30 + le16(lh + 26) + le16(lh + 28)) != FR_OK) break;
        if (f_open(&o, outpath, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) { rc = -3; break; }
        st_t s;
        memset(&s, 0, sizeof(s));
        s.fin = &f; s.inleft = csize; s.ibuf = work + WSIZE;
        s.win = work; s.outlen = usize; s.fout = &o;
        if (method == 0) {
            while (s.outpos < usize && !s.err) { int v = in_byte(&s); if (v < 0) break; out_byte(&s, (uint8_t)v); }
        } else {
            int last, type, r;
            do {
                last = bits(&s, 1);
                type = bits(&s, 2);
                if (s.err) break;
                r = type == 0 ? stored(&s) : type == 1 ? fixed(&s) : type == 2 ? dynamic(&s) : -1;
                if (r < 0) { s.err = 1; break; }
            } while (!last);
        }
        flush(&s);
        f_close(&o);
        rc = (!s.err && s.outpos == usize) ? 0 : -4;
        if (rc) f_unlink(outpath);
        break;
    }
    f_close(&f);
    return rc;
}

bool is_zip(const char *path) {
    size_t n = strlen(path);
    return n > 4 && strcasecmp(path + n - 4, ".zip") == 0;
}
