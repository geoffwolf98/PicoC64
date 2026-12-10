/*
 * ftpserver.cpp - small FTP server for PicoC64 (lwIP raw API, polled, one client)
 *
 * Reads /config_ftp.conf from the SD card root, same format as TheKiwil's
 * PicoCalc_FTP:  ssid=...  password=...  ftp_user=...  ftp_password=...
 * plus country=XX (Wi-Fi regulatory domain, e.g. GB; worldwide if not set).
 * Over-long command lines, paths and config values are refused, never cut short, and
 * a client is disconnected after 3 wrong passwords (logins pause after 10 in a row).
 * Passive mode only (PASV / EPSV). Commands: USER PASS SYST FEAT OPTS PWD XPWD
 * CWD XCWD CDUP TYPE MODE STRU PASV EPSV LIST NLST RETR STOR DELE MKD XMKD
 * RMD XRMD RNFR RNTO SIZE NOOP QUIT ABOR.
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
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/tcp.h"
#include "lwip/netif.h"
#include "ftpserver.h"
extern "C" {
#include "ff.h"
}

static char cfg_ssid[64], cfg_pass[64], cfg_user[32], cfg_upass[32], cfg_country[3];
static char status_line[48] = "";
static char client_line[48] = "";
static char last_line[48] = "";
static bool running = false;

const char *ftp_status(void) { return status_line; }
const char *ftp_client(void) { return client_line; }
const char *ftp_last(void) { return last_line; }

/* ------------------------------------------------------------ config */

// copy a config value, refusing (not cutting) one that does not fit
static bool cfg_copy(char *dst, size_t size, const char *v, const char *key) {
    if (strlen(v) >= size) {
        snprintf(status_line, sizeof(status_line), "config_ftp.conf: %.12s too long", key);
        return false;
    }
    strcpy(dst, v);
    return true;
}

extern char picoc64_scratch[1024];            // cjm.cpp: shared work buffer
static bool read_config(void) {
    FIL f;
    char *buf = picoc64_scratch;
    const UINT bufsize = sizeof(picoc64_scratch);
    UINT n = 0;
    cfg_ssid[0] = cfg_pass[0] = cfg_user[0] = cfg_upass[0] = cfg_country[0] = 0;
    if (f_open(&f, "/config_ftp.conf", FA_READ) != FR_OK) {
        snprintf(status_line, sizeof(status_line), "No /config_ftp.conf (ssid=...)");
        return false;
    }
    f_read(&f, buf, bufsize - 1, &n);
    bool big = f_size(&f) > bufsize - 1;
    f_close(&f);
    if (big) { snprintf(status_line, sizeof(status_line), "config_ftp.conf too big (1 KB max)"); return false; }
    buf[n] = 0;
    char *line = strtok(buf, "\r\n");
    while (line) {
        char *eq = strchr(line, '=');
        if (eq) {
            *eq = 0;
            const char *k = line, *v = eq + 1;
            bool ok = true;
            if (!strcmp(k, "ssid")) ok = cfg_copy(cfg_ssid, 33, v, k);              // 802.11: 32 bytes
            else if (!strcmp(k, "password")) ok = cfg_copy(cfg_pass, 64, v, k);     // WPA2: 63 characters
            else if (!strcmp(k, "ftp_user")) ok = cfg_copy(cfg_user, sizeof(cfg_user), v, k);
            else if (!strcmp(k, "ftp_password")) ok = cfg_copy(cfg_upass, sizeof(cfg_upass), v, k);
            else if (!strcmp(k, "country")) {
                if (strlen(v) != 2 || !isalpha((unsigned char)v[0]) || !isalpha((unsigned char)v[1])) {
                    snprintf(status_line, sizeof(status_line), "country= needs 2 letters, e.g. GB");
                    ok = false;
                } else { cfg_country[0] = toupper((unsigned char)v[0]); cfg_country[1] = toupper((unsigned char)v[1]); cfg_country[2] = 0; }
            }
            if (!ok) return false;
        }
        line = strtok(NULL, "\r\n");
    }
    if (!cfg_ssid[0]) { snprintf(status_line, sizeof(status_line), "No ssid= in /config_ftp.conf"); return false; }
    return true;
}

// Wi-Fi regulatory domain for the CYW43, from country= (read before the chip starts).
// Not set or unreadable: worldwide, channels 1-11 only, which is legal everywhere.
uint32_t ftp_country_code(void) {
    read_config();
    if (!cfg_country[0]) return CYW43_COUNTRY_WORLDWIDE;
    return CYW43_COUNTRY(cfg_country[0], cfg_country[1], 0);
}
const char *ftp_country(void) { return cfg_country; }

/* ------------------------------------------------------------ session state */

enum { D_NONE, D_LIST, D_NLST, D_RETR, D_STOR };

static struct tcp_pcb *listen_pcb = nullptr, *ctrl = nullptr;
static struct tcp_pcb *pasv_listen = nullptr, *data = nullptr;
static char linebuf[300];
static int linelen = 0;
static bool line_too_long = false;
static bool user_ok = false, logged_in = false;
static int bad_logins = 0;            // this connection
static int bad_in_row = 0;            // all connections since the last good login
static uint32_t lock_until_ms = 0;    // logins refused until then
#define FTP_PATH 200                  // longest path the server handles (FatFs names fit easily)
static char cwd[FTP_PATH] = "/";
static char rnfr[FTP_PATH] = "";
static int pending = D_NONE;      // data command waiting for the data connection
static int dmode = D_NONE;        // active transfer
static FIL dfile;
static bool dfile_open = false;
static DIR ddir;
static bool ddir_open = false;
static bool deof = false;
static uint32_t dbytes = 0;
static uint16_t pasv_port = 50000;

static void reply(const char *s) {
    if (!ctrl) return;
    tcp_write(ctrl, s, strlen(s), TCP_WRITE_FLAG_COPY);
    tcp_output(ctrl);
}

static void replyf(const char *fmt, const char *a = "", long b = 0) {
    char out[300];
    snprintf(out, sizeof(out), fmt, a, b);
    reply(out);
}

// Build an absolute FatFs path from cwd + argument, resolving . and .. . Returns false
// (and out is left empty) when the result would not fit: never a shortened path.
static bool make_path(const char *arg, char *out, int len) {
    char tmp[FTP_PATH * 2];
    out[0] = 0;
    int n = (arg[0] == '/') ? snprintf(tmp, sizeof(tmp), "%s", arg) : snprintf(tmp, sizeof(tmp), "%s/%s", cwd, arg);
    if (n < 0 || n >= (int)sizeof(tmp)) return false;
    char *parts[64]; int np = 0;
    char *p = strtok(tmp, "/");
    while (p) {
        if (!strcmp(p, ".") || !*p) {}
        else if (!strcmp(p, "..")) { if (np) np--; }
        else if (np < 64) parts[np++] = p;
        else return false;
        p = strtok(NULL, "/");
    }
    int o = 0;
    for (int i = 0; i < np; i++) {
        int w = snprintf(out + o, len - o, "/%s", parts[i]);
        if (w < 0 || w >= len - o) { out[0] = 0; return false; }
        o += w;
    }
    if (!np) strcpy(out, "/");
    return true;
}

static bool is_dir(const char *path) {
    if (!strcmp(path, "/")) return true;
    FILINFO fi;
    return f_stat(path, &fi) == FR_OK && (fi.fattrib & AM_DIR);
}

/* ------------------------------------------------------------ data connection */

static void data_close(bool ok) {
    if (dfile_open) { f_close(&dfile); dfile_open = false; }
    if (ddir_open) { f_closedir(&ddir); ddir_open = false; }
    if (data) {
        tcp_arg(data, nullptr); tcp_recv(data, nullptr); tcp_sent(data, nullptr); tcp_err(data, nullptr);
        if (tcp_close(data) != ERR_OK) tcp_abort(data);
        data = nullptr;
    }
    if (pasv_listen) { tcp_close(pasv_listen); pasv_listen = nullptr; }
    if (dmode != D_NONE) {
        reply(ok ? "226 Transfer complete\r\n" : "426 Transfer aborted\r\n");
        snprintf(last_line, sizeof(last_line), "%s %lu bytes", ok ? "Done" : "Aborted", (unsigned long)dbytes);
    }
    dmode = D_NONE;
    pending = D_NONE;
}

static void fmt_date(char *out, WORD fdate, WORD ftime) {
    static const char *mon[] = {"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
    int m = ((fdate >> 5) & 15); if (m < 1 || m > 12) m = 1;
    sprintf(out, "%s %2d %5d", mon[m - 1], fdate & 31, 1980 + (fdate >> 9));
}

// push as much data as fits into the data connection
static void data_fill(void) {
    if (!data) return;
    char buf[1024];
    while (!deof && tcp_sndbuf(data) > 300) {
        int n = 0;
        if (dmode == D_RETR) {
            UINT got = 0;
            int want = tcp_sndbuf(data) < sizeof(buf) ? tcp_sndbuf(data) : sizeof(buf);
            f_read(&dfile, buf, want, &got);
            if (got == 0) { deof = true; break; }
            n = got;
        } else {   // LIST / NLST: one directory entry per pass
            FILINFO fi;
            if (f_readdir(&ddir, &fi) != FR_OK || !fi.fname[0]) { deof = true; break; }
            if (dmode == D_NLST) n = snprintf(buf, sizeof(buf), "%s\r\n", fi.fname);
            else {
                char d[20];
                fmt_date(d, fi.fdate, fi.ftime);
                n = snprintf(buf, sizeof(buf), "%s 1 c64 c64 %10lu %s %s\r\n",
                             (fi.fattrib & AM_DIR) ? "drwxr-xr-x" : "-rw-r--r--",
                             (unsigned long)fi.fsize, d, fi.fname);
            }
        }
        if (tcp_write(data, buf, n, TCP_WRITE_FLAG_COPY) != ERR_OK) break;
        dbytes += n;
    }
    tcp_output(data);
    if (deof && tcp_sndqueuelen(data) == 0) data_close(true);
}

static err_t data_sent(void *arg, struct tcp_pcb *pcb, u16_t len) {
    data_fill();
    return ERR_OK;
}

static err_t data_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    if (!p) {   // peer closed: upload finished
        if (dmode == D_STOR) data_close(true);
        return ERR_OK;
    }
    if (dmode == D_STOR && dfile_open) {
        for (struct pbuf *q = p; q; q = q->next) {
            UINT w;
            if (f_write(&dfile, q->payload, q->len, &w) != FR_OK || w != q->len) {
                tcp_recved(pcb, p->tot_len); pbuf_free(p);
                data_close(false);
                return ERR_ABRT;
            }
            dbytes += w;
        }
    }
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ERR_OK;
}

static void data_err(void *arg, err_t err) { data = nullptr; data_close(false); }

static void data_start(void) {
    dmode = pending; pending = D_NONE;
    deof = false; dbytes = 0;
    tcp_sent(data, data_sent);
    tcp_recv(data, data_recv);
    tcp_err(data, data_err);
    if (dmode != D_STOR) data_fill();
}

static err_t pasv_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    if (err != ERR_OK || !pcb) return ERR_VAL;
    if (data) { tcp_abort(pcb); return ERR_ABRT; }
    data = pcb;
    tcp_close(pasv_listen); pasv_listen = nullptr;
    if (pending != D_NONE) data_start();
    else { tcp_recv(data, data_recv); tcp_err(data, data_err); }
    return ERR_OK;
}

static bool open_pasv(void) {
    if (pasv_listen) { tcp_close(pasv_listen); pasv_listen = nullptr; }
    if (data) { tcp_abort(data); data = nullptr; }
    struct tcp_pcb *p = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (!p) return false;
    for (int tries = 0; tries < 50; tries++) {
        pasv_port = 50000 + ((pasv_port - 50000 + 1) % 1000);
        if (tcp_bind(p, IP_ANY_TYPE, pasv_port) == ERR_OK) {
            pasv_listen = tcp_listen_with_backlog(p, 1);
            if (!pasv_listen) return false;
            tcp_accept(pasv_listen, pasv_accept);
            return true;
        }
    }
    tcp_close(p);
    return false;
}

// start a data command now if the data connection is up, otherwise when it arrives
static void begin_data(int mode) {
    pending = mode;
    if (data) data_start();
}

/* ------------------------------------------------------------ commands */

static void ctrl_close(void);
static bool ctrl_aborted = false;     // ctrl_close had to abort the connection inside a callback

static void do_command(char *line) {
    char *arg = strchr(line, ' ');
    if (arg) { *arg++ = 0; while (*arg == ' ') arg++; } else arg = (char *)"";
    for (char *c = line; *c; c++) *c = toupper((unsigned char)*c);
    char path[FTP_PATH];

    if (!strcmp(line, "USER")) { user_ok = !cfg_user[0] || !strcmp(arg, cfg_user); logged_in = false; reply("331 Password required\r\n"); return; }
    if (!strcmp(line, "PASS")) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (lock_until_ms && (int32_t)(lock_until_ms - now) > 0) {
            reply("421 Too many failed logins, try again later\r\n");
            ctrl_close();
            return;
        }
        lock_until_ms = 0;
        if (user_ok && (!cfg_upass[0] || !strcmp(arg, cfg_upass))) {
            logged_in = true; bad_logins = bad_in_row = 0;
            reply("230 Logged in\r\n");
            snprintf(last_line, sizeof(last_line), "Logged in");
            return;
        }
        bad_logins++; bad_in_row++;
        snprintf(last_line, sizeof(last_line), "Login failed (%d)", bad_in_row);
        if (bad_in_row >= 10) {                 // e.g. password guessing over several connections
            lock_until_ms = now + 5 * 60 * 1000;
            snprintf(last_line, sizeof(last_line), "%d failed logins: paused 5 min", bad_in_row);
            bad_in_row = 0;
            reply("421 Too many failed logins, try again later\r\n");
            ctrl_close();
            return;
        }
        if (bad_logins >= 3) { reply("421 Too many failed logins\r\n"); ctrl_close(); return; }
        sleep_ms(1000);                         // slows guessing down (the emulator is paused here)
        reply("530 Login incorrect\r\n");
        return;
    }
    if (!strcmp(line, "QUIT")) { reply("221 Bye\r\n"); return; }
    if (!strcmp(line, "SYST")) { reply("215 UNIX Type: L8\r\n"); return; }
    if (!strcmp(line, "FEAT")) { reply("211-Features:\r\n SIZE\r\n UTF8\r\n EPSV\r\n PASV\r\n211 End\r\n"); return; }
    if (!strcmp(line, "OPTS") || !strcmp(line, "NOOP") || !strcmp(line, "MODE") || !strcmp(line, "STRU")) { reply("200 OK\r\n"); return; }
    if (!logged_in) { reply("530 Not logged in\r\n"); return; }

    if (!strcmp(line, "PWD") || !strcmp(line, "XPWD")) { replyf("257 \"%s\" is current directory\r\n", cwd); return; }
    // every command below that takes a path refuses one that is too long
    static const char *const pathcmds[] = {"CWD", "XCWD", "LIST", "NLST", "RETR", "STOR", "SIZE", "DELE",
                                           "RMD", "XRMD", "MKD", "XMKD", "RNFR", "RNTO"};
    for (unsigned i = 0; i < sizeof(pathcmds) / sizeof(pathcmds[0]); i++)
        if (!strcmp(line, pathcmds[i])) {
            const char *a = arg;
            if (i == 2 || i == 3) { if (*a == '-') { while (*a && *a != ' ') a++; while (*a == ' ') a++; } if (!*a) a = "."; }
            if (!make_path(a, path, sizeof(path))) { reply("553 Path too long\r\n"); return; }
            break;
        }
    if (!strcmp(line, "CWD") || !strcmp(line, "XCWD")) {
        if (is_dir(path)) { strcpy(cwd, path); reply("250 OK\r\n"); } else reply("550 No such directory\r\n");
        return;
    }
    if (!strcmp(line, "CDUP")) { make_path("..", path, sizeof(path)); strcpy(cwd, path); reply("250 OK\r\n"); return; }
    if (!strcmp(line, "TYPE")) { reply("200 Type set\r\n"); return; }
    if (!strcmp(line, "PASV")) {
        if (!open_pasv()) { reply("425 Cannot open data port\r\n"); return; }
        const ip4_addr_t *ip = netif_ip4_addr(netif_default);
        uint32_t a = ip4_addr_get_u32(ip);
        char r[80];
        snprintf(r, sizeof(r), "227 Entering Passive Mode (%u,%u,%u,%u,%u,%u)\r\n",
                 (unsigned)(a & 255), (unsigned)((a >> 8) & 255), (unsigned)((a >> 16) & 255), (unsigned)(a >> 24),
                 pasv_port >> 8, pasv_port & 255);
        reply(r);
        return;
    }
    if (!strcmp(line, "EPSV")) {
        if (!open_pasv()) { reply("425 Cannot open data port\r\n"); return; }
        char r[64]; snprintf(r, sizeof(r), "229 Entering Extended Passive Mode (|||%u|)\r\n", pasv_port);
        reply(r);
        return;
    }
    if (!strcmp(line, "PORT") || !strcmp(line, "EPRT")) { reply("502 Use passive mode\r\n"); return; }
    if (!strcmp(line, "LIST") || !strcmp(line, "NLST")) {
        if (f_opendir(&ddir, path) != FR_OK) { reply("550 Cannot list\r\n"); return; }
        ddir_open = true;
        reply("150 Directory listing\r\n");
        begin_data(line[0] == 'L' ? D_LIST : D_NLST);
        return;
    }
    if (!strcmp(line, "RETR")) {
        if (f_open(&dfile, path, FA_READ) != FR_OK) { reply("550 File not found\r\n"); return; }
        dfile_open = true;
        reply("150 Sending file\r\n");
        snprintf(last_line, sizeof(last_line), "Get %.38s", arg);
        begin_data(D_RETR);
        return;
    }
    if (!strcmp(line, "STOR")) {
        if (f_open(&dfile, path, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) { reply("550 Cannot create file\r\n"); return; }
        dfile_open = true;
        reply("150 Ready to receive\r\n");
        snprintf(last_line, sizeof(last_line), "Put %.38s", arg);
        begin_data(D_STOR);
        return;
    }
    if (!strcmp(line, "SIZE")) {
        FILINFO fi;
        if (f_stat(path, &fi) == FR_OK) { char r[40]; snprintf(r, sizeof(r), "213 %lu\r\n", (unsigned long)fi.fsize); reply(r); }
        else reply("550 No such file\r\n");
        return;
    }
    if (!strcmp(line, "DELE") || !strcmp(line, "RMD") || !strcmp(line, "XRMD")) {
        reply(f_unlink(path) == FR_OK ? "250 Deleted\r\n" : "550 Delete failed\r\n");
        return;
    }
    if (!strcmp(line, "MKD") || !strcmp(line, "XMKD")) {
        if (f_mkdir(path) == FR_OK) replyf("257 \"%s\" created\r\n", path); else reply("550 Cannot create\r\n");
        return;
    }
    if (!strcmp(line, "RNFR")) { strcpy(rnfr, path); reply("350 Ready for RNTO\r\n"); return; }
    if (!strcmp(line, "RNTO")) {
        reply(rnfr[0] && f_rename(rnfr, path) == FR_OK ? "250 Renamed\r\n" : "550 Rename failed\r\n");
        rnfr[0] = 0;
        return;
    }
    if (!strcmp(line, "ABOR")) { data_close(false); reply("226 Aborted\r\n"); return; }
    reply("502 Command not implemented\r\n");
}

/* ------------------------------------------------------------ control connection */

static void ctrl_close(void) {
    data_close(false);
    if (ctrl) {
        tcp_arg(ctrl, nullptr); tcp_recv(ctrl, nullptr); tcp_err(ctrl, nullptr);
        if (tcp_close(ctrl) != ERR_OK) { tcp_abort(ctrl); ctrl_aborted = true; }
        ctrl = nullptr;
    }
    snprintf(client_line, sizeof(client_line), "No client");
}

static err_t ctrl_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    ctrl_aborted = false;
    if (!p) { ctrl_close(); return ctrl_aborted ? ERR_ABRT : ERR_OK; }
    for (struct pbuf *q = p; q; q = q->next) {
        const char *s = (const char *)q->payload;
        for (int i = 0; i < q->len; i++) {
            char c = s[i];
            if (c == '\n') {
                linebuf[linelen] = 0;
                if (linelen && linebuf[linelen - 1] == '\r') linebuf[linelen - 1] = 0;
                linelen = 0;
                if (line_too_long) { line_too_long = false; reply("500 Command line too long\r\n"); }   // never run a cut-short command
                else do_command(linebuf);
                if (!ctrl) break;
            } else if (linelen < (int)sizeof(linebuf) - 1) linebuf[linelen++] = c;
            else line_too_long = true;
        }
    }
    if (ctrl) tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    return ctrl_aborted ? ERR_ABRT : ERR_OK;
}

static void ctrl_err(void *arg, err_t err) { ctrl = nullptr; ctrl_close(); }

static err_t ctrl_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
    if (err != ERR_OK || !pcb) return ERR_VAL;
    if (ctrl) ctrl_close();       // one client at a time: newest wins
    ctrl = pcb;
    linelen = 0; line_too_long = false; user_ok = logged_in = false; bad_logins = 0; strcpy(cwd, "/"); rnfr[0] = 0;
    tcp_recv(ctrl, ctrl_recv);
    tcp_err(ctrl, ctrl_err);
    snprintf(client_line, sizeof(client_line), "Client %s", ipaddr_ntoa(&pcb->remote_ip));
    reply("220 PicoC64 FTP ready\r\n");
    return ERR_OK;
}

/* ------------------------------------------------------------ public */

// Joining: WPA/WPA2 mixed, as simimod, and keep trying for up to 45 s: with a weak signal the
// first scan often misses the network, and the old code gave up at the first "not found".
static uint32_t join_start_ms, join_try_ms;
static int join_tries;
static bool join(void) {
    join_tries++;
    join_try_ms = to_ms_since_boot(get_absolute_time());
    snprintf(status_line, sizeof(status_line), join_tries > 1 ? "Joining %.24s (try %d)" : "Joining %.30s",
             cfg_ssid, join_tries);
    return cyw43_arch_wifi_connect_async(cfg_ssid, cfg_pass[0] ? cfg_pass : NULL,
                                         cfg_pass[0] ? CYW43_AUTH_WPA2_MIXED_PSK : CYW43_AUTH_OPEN) == 0;
}

int ftp_start(void) {
    if (!read_config()) return -1;          // status_line says why
    cyw43_arch_enable_sta_mode();
    cyw43_wifi_pm(&cyw43_state, CYW43_PERFORMANCE_PM);   // no radio power saving while FTP is open
    netif_set_hostname(netif_default, "picoc64");
    join_tries = 0;
    join_start_ms = to_ms_since_boot(get_absolute_time());
    if (!join()) {
        snprintf(status_line, sizeof(status_line), "Wi-Fi start failed");
        return -1;
    }
    running = true;
    snprintf(client_line, sizeof(client_line), "No client");
    last_line[0] = 0;
    return 0;
}

// call often; returns 1 once the server is listening
int ftp_poll(void) {
    if (!running) return -1;
    cyw43_arch_poll();
    if (listen_pcb) { if (dmode == D_RETR || dmode == D_LIST || dmode == D_NLST) data_fill(); return 1; }
    int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    if (st == CYW43_LINK_UP) {
        struct tcp_pcb *p = tcp_new_ip_type(IPADDR_TYPE_V4);
        if (!p || tcp_bind(p, IP_ANY_TYPE, 21) != ERR_OK) { snprintf(status_line, sizeof(status_line), "Cannot bind port 21"); return -1; }
        listen_pcb = tcp_listen_with_backlog(p, 1);
        tcp_accept(listen_pcb, ctrl_accept);
        snprintf(status_line, sizeof(status_line), "ftp://%s", ip4addr_ntoa(netif_ip4_addr(netif_default)));
        return 1;
    }
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (st == CYW43_LINK_BADAUTH) {
        snprintf(status_line, sizeof(status_line), "Wrong Wi-Fi password");
        return -1;
    }
    bool failed = (st == CYW43_LINK_FAIL || st == CYW43_LINK_NONET);
    if (failed || now - join_try_ms > 15000) {               // failed, or no answer for 15 s: try again
        if (now - join_start_ms > 45000) {
            snprintf(status_line, sizeof(status_line), st == CYW43_LINK_NONET ? "Network not found (weak signal?)" :
                     "Wi-Fi connect failed");
            return -1;
        }
        cyw43_wifi_leave(&cyw43_state, CYW43_ITF_STA);
        for (int i = 0; i < 20; i++) { cyw43_arch_poll(); sleep_ms(5); }
        join();
    }
    return 0;
}

void ftp_stop(void) {
    ctrl_close();
    if (listen_pcb) { tcp_close(listen_pcb); listen_pcb = nullptr; }
    if (running) {
        for (int i = 0; i < 20; i++) { cyw43_arch_poll(); sleep_ms(5); }
        cyw43_arch_disable_sta_mode();
    }
    running = false;
}
