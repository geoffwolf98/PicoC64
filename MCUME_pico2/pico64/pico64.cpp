#include "pico.h"
#include "pico/stdlib.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/spi.h"
#include "hardware/watchdog.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include <string.h>

extern "C" {
  #include "iopins.h"  
  #include "emuapi.h"
  #include "i2ckbd.h"
}
#include "keyboard_osd.h"
#include "c64.h"
#include "vdrive.h"
#include "drive1541.h"
#include "roms.h"
#include "zipfile.h"
#ifndef PICOC64_VERSION
#define PICOC64_VERSION "dev"
#endif
#include "ftpserver.h"
#include "radio.h"
#include "btpad.h"
#include "cjm.h"
#include "savestate.h"
#include "vsf.h"
#include "cart.h"
#include "t64.h"
#include "cpu.h"
extern "C" {
#include "ff.h"
}
extern volatile bool audio_mute;

#include <stdio.h>
#include "pico_dsp.h"
#include "disknoise.h"

extern "C" {
  #include "../display/lcdspi/lcdspi.h"
}

volatile bool vbl=true;

// ---- keyboard I2C, in the background (core 1 only). The link runs at 10 kHz, so a transfer
// takes 2 to 3 ms. Every transfer here is 1 or 2 bytes and fits in the I2C hardware's FIFO: it
// is started, core 1 goes on (or sleeps), and the interrupt at its STOP wakes the core again.
static uint64_t kb_t0 = 0;
static void kb_i2c_irq(void) { i2c_get_hw(I2C_KBD_MOD)->intr_mask = 0; }     // only there to wake core 1
static void kb_i2c_init(void) {
    init_i2c_kbd();
    i2c_get_hw(I2C_KBD_MOD)->intr_mask = 0;
    int irq = I2C0_IRQ + i2c_get_index(I2C_KBD_MOD);
    irq_set_exclusive_handler(irq, kb_i2c_irq);
    irq_set_enabled(irq, true);
}
// tx = NULL: read n bytes
static void kb_i2c_start(const uint8_t *tx, int n) {
    i2c_hw_t *hw = i2c_get_hw(I2C_KBD_MOD);
    hw->enable = 0;                                  // also empties the FIFOs
    hw->tar = I2C_KBD_ADDR;
    hw->enable = 1;
    (void)hw->clr_intr;
    for (int k = 0; k < n; k++)
        hw->data_cmd = (tx ? tx[k] : I2C_IC_DATA_CMD_CMD_BITS) | (k == n - 1 ? I2C_IC_DATA_CMD_STOP_BITS : 0);
    kb_t0 = time_us_64();
    hw->intr_mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS;
}
// 0 still running, 1 done (bytes read are in rx), -1 failed or took over 25 ms
static int kb_i2c_check(uint8_t *rx, int n) {
    i2c_hw_t *hw = i2c_get_hw(I2C_KBD_MOD);
    if (!(hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS)) {
        if (time_us_64() - kb_t0 < 25000) return 0;
        hw->intr_mask = 0; hw->enable = 0;
        return -1;
    }
    hw->intr_mask = 0;
    (void)hw->clr_stop_det;
    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) return -1;       // no answer
    if ((int)hw->rxflr < n) return -1;
    for (int k = 0; k < n; k++) rx[k] = (uint8_t)hw->data_cmd;
    return 1;
}

// F10 cycles: 0 keyboard, 1 joystick in port 2, 2 joystick in port 1.
// In joystick modes the arrows move and Space or Enter fires; other keys still type.
static volatile int joyMode = 0;
static volatile bool turbo = false;
static int joyBits = 0;
static volatile int bt_mask = 0;   // Bluetooth pad, already mapped to MASK_JOY bits
static bool ctrlDown = false;

// ---- menu key queue (filled on core 1, read on core 0)
static volatile bool inMenu = false, menuRequest = false;
static volatile bool shotRequest = false;     // Ctrl+F10: screenshot at the end of this frame
static volatile uint8_t mq[32];
static volatile int mq_head = 0, mq_tail = 0;
static void menu_push(int code) {
    int n = (mq_head + 1) & 31;
    if (n != mq_tail) { mq[mq_head] = code; mq_head = n; }
}
static int menu_pop(void) {
    if (mq_tail == mq_head) return -1;
    int c = mq[mq_tail]; mq_tail = (mq_tail + 1) & 31;
    return c;
}

static int joyMask(int code) {
    bool p2 = (joyMode == 1);
    switch (code) {
        case 0xB5: return p2 ? MASK_JOY2_UP    : MASK_JOY1_UP;
        case 0xB6: return p2 ? MASK_JOY2_DOWN  : MASK_JOY1_DOWN;
        case 0xB4: return p2 ? MASK_JOY2_LEFT  : MASK_JOY1_LEFT;
        case 0xB7: return p2 ? MASK_JOY2_RIGHT : MASK_JOY1_RIGHT;
        case 0x20: case 0x0A: case 0x0D:
                   return p2 ? MASK_JOY2_BTN   : MASK_JOY1_BTN;
    }
    return 0;
}

extern void (*volatile core1_hook)(void);
static void kbd_poll_core1(void);

bool repeating_timer_callback(struct repeating_timer *t) {
#ifndef PICOCALC
    uint16_t bClick = emu_DebounceLocalKeys();
    emu_Input(bClick);
#endif
    vbl = !vbl;
    return true;
}

// Runs on core 1 (from the audio loop), every 20 ms
static volatile bool clk_pause = false, clk_paused = false;

// Battery: STM32 register 0x0B, second byte = percent, bit 7 = charging (read every 5 s).
static volatile int battery_pct = -1;
static volatile bool battery_chg = false;
// ---- backlights (STM32 registers 0x05 LCD, 0x0A keyboard; write = reg | 0x80, value)
// Core 0 asks, core 1 (which owns the keyboard I2C bus) writes.
static volatile int lcd_bl_req = -1, kbd_bl_req = -1;
static volatile uint32_t last_input_ms = 0;          // last key or pad activity, for auto-dim

static void kbd_event(int code, int state) {
    if (state == 2) return;                      // hold: key is already down
    bool pressed = (state == 1);
    last_input_ms = to_ms_since_boot(get_absolute_time());
    if (code == 0xA5) ctrlDown = pressed;        // Ctrl: shortcuts below, and the C64 CTRL key
    if (code == 0x89 && pressed) {               // F9: pelrun uf2loader menu, Ctrl+F9: restart
        if (ctrlDown) {
            watchdog_hw->scratch[0] = 0;
        } else {
            watchdog_hw->scratch[0] = 0xe98cc638u;
            watchdog_hw->scratch[1] = 1;
        }
        watchdog_reboot(0, 0, 10);
        while (true) tight_loop_contents();
    }
    if (code == 0x90 && pressed && ctrlDown) {   // Ctrl+F10: screenshot (F10 never reaches the C64)
        if (!inMenu) shotRequest = true;
        return;
    }
    if (code >= 0xA1 && code <= 0xA5 && inMenu) return;   // modifiers: not for the menu
    if (inMenu) {                            // menu open: keys go to the menu
        if (pressed) menu_push(code);
        return;
    }
    if (code == 0x90) {                          // F10: open menu
        if (pressed) menuRequest = true;
        return;
    }
    int m = joyMode ? joyMask(code) : 0;
    if (m) {
        if (pressed) joyBits |= m; else joyBits &= ~m;
        emu_SetPad(joyBits | bt_mask);
    } else if (state == 1 || state == 3) {
        picoCalc_KeyEvent(code, pressed);
    }
}
// One job at a time on the bus. A battery or backlight job is a write and, a poll later, a
// read of the answer; the key FIFO is not read in between, as that lost key events.
static void kbd_poll_core1(void) {
#ifdef PICOCALC
    enum { IDLE, KEY_W, KEY_R, BAT_W, BAT_R, BL_W, BL_R };
    static uint8_t st = IDLE, then = IDLE;           // running now; the read owed at the next poll
    static uint8_t nkeys = 0;
    static uint16_t bat_ticks = 270;
    static uint64_t next = 0;
    static bool inited = false;
    static const uint8_t reg_key = 0x09, reg_bat = 0x0b;
    if (!inited) { kb_i2c_init(); inited = true; }

    if (st != IDLE) {
        uint8_t buf[2] = {0, 0};
        int r = kb_i2c_check(buf, (st == KEY_R || st == BAT_R || st == BL_R) ? 2 : 0);
        if (r == 0) return;
        uint8_t was = st;
        st = IDLE;
        if (was == KEY_W && r > 0) { st = KEY_R; kb_i2c_start(NULL, 2); return; }
        if (was == BAT_W && r > 0) then = BAT_R;
        if (was == BL_W && r > 0) then = BL_R;       // the STM32 answers a write with [reg, value]
        if (was == BAT_R && r > 0 && buf[0] == reg_bat) { battery_chg = buf[1] & 0x80; battery_pct = buf[1] & 0x7f; }
        if (was == KEY_R && r > 0 && (buf[0] || buf[1])) {
            kbd_event(buf[1], buf[0]);               // state: 1 pressed, 2 held, 3 released
            if (++nkeys < 8 && !clk_pause) { st = KEY_W; kb_i2c_start(&reg_key, 1); return; }   // more?
        }
    }
    if (clk_pause) { clk_paused = true; return; }    // core 0 wants the bus, or changes the clock
    clk_paused = false;
    uint64_t now = time_us_64();
    if (now < next) return;
    next = now + 17000;                              // core 1 wakes every 5.8 ms: every third time
    nkeys = 0;
    if (then != IDLE) { st = then; then = IDLE; kb_i2c_start(NULL, 2); return; }
    int v; uint8_t reg;
    if ((v = lcd_bl_req) >= 0) { lcd_bl_req = -1; reg = 0x05; }
    else if ((v = kbd_bl_req) >= 0) { kbd_bl_req = -1; reg = 0x0A; }
    else reg = 0;
    if (reg) {
        uint8_t msg[2] = { (uint8_t)(reg | 0x80), (uint8_t)v };
        st = BL_W; kb_i2c_start(msg, 2); return;
    }
    if (++bat_ticks >= 287) { bat_ticks = 0; st = BAT_W; kb_i2c_start(&reg_bat, 1); return; }
    st = KEY_W; kb_i2c_start(&reg_key, 1);
#endif
}

PICO_DSP tft;
static int skip=0;

// Frame buffer for decoupling VIC rendering from LCD output
// Store in byte-swapped format for direct DMA transfer to display
#define FB_WIDTH 320
#define FB_HEIGHT 240
static uint8_t __attribute__((aligned(4))) frame_buffer[FB_WIDTH * 320 * 2]; // byte-swapped RGB565, up to 320 output lines

// ---- vertical screen scaling: the C64 frame is 320x240 (200 lines + 20-line borders)
struct scale_t { int H, src0, src1; const char *name; };
static const scale_t scales[4] = {
    {240, 0, 240, "x1.0"},
    {288, 0, 240, "x1.2"},
    {320, 0, 240, "x1.33 fill"},
    {300, 20, 220, "x1.5 (no border)"},
};
static int scale_mode = 0;
static bool bt_enabled = false;
static uint16_t out_first[FB_HEIGHT], out_count[FB_HEIGHT];
static volatile bool scale_clear = false;
static void set_scale(int m) {
    scale_mode = m;
    const scale_t &sc = scales[m];
    int n = sc.src1 - sc.src0;
    for (int y = 0; y < FB_HEIGHT; y++) {
        if (y < sc.src0 || y >= sc.src1) { out_count[y] = 0; continue; }
        int a = (y - sc.src0) * sc.H / n, b = (y + 1 - sc.src0) * sc.H / n;
        out_first[y] = a; out_count[y] = b - a;
    }
    scale_clear = true;
}
static bool frame_ready = false;

// DMA infrastructure for frame buffer transfers
static int fb_dma_ch = -1;
static volatile bool fb_dma_busy = false;

// DMA interrupt handler for frame buffer transfers
static void fb_dma_isr() {
  uint32_t mask = 1u << fb_dma_ch;
  if (dma_hw->ints0 & mask) {
    dma_hw->ints0 = mask; // clear interrupt
    fb_dma_busy = false;
    lcd_spi_raise_cs(); // Close SPI transfer when DMA completes
  }
}

// Initialize DMA for frame buffer transfers
static void fb_dma_init() {
  if (fb_dma_ch >= 0) return; // already initialized
  
  fb_dma_ch = dma_claim_unused_channel(true);
  dma_channel_config cfg = dma_channel_get_default_config(fb_dma_ch);
  channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
  channel_config_set_dreq(&cfg, TFT_SPIDREQ);
  channel_config_set_read_increment(&cfg, true);
  channel_config_set_write_increment(&cfg, false);
  
  dma_channel_configure(fb_dma_ch, &cfg,
                        &spi_get_hw(TFT_SPIREG)->dr, // SPI data register
                        NULL, 0, false); // read_addr and count set per transfer
  
  // Set up interrupt handler - use DMA_IRQ_0 (SD card uses DMA_IRQ_1)
  irq_set_exclusive_handler(DMA_IRQ_0, fb_dma_isr);
  dma_channel_set_irq0_enabled(fb_dma_ch, true);
  irq_set_enabled(DMA_IRQ_0, true);
}

// Start DMA transfer of entire frame buffer
static void fb_dma_send_frame() {
  if (fb_dma_busy) return; // Previous transfer still in progress
  
  // Set up SPI window for entire frame (0,0) to (319,239)
  int H = scales[scale_mode].H, y0 = (320 - H) / 2;
  define_region_spi(0, y0, FB_WIDTH-1, y0 + H - 1, 1); // centred on the 320x320 panel

  // Start DMA transfer - frame buffer is already in byte-swapped format
  fb_dma_busy = true;
  dma_channel_transfer_from_buffer_now(fb_dma_ch, frame_buffer, FB_WIDTH * H * 2);
}
static uint32_t frame_start_time = 0;

#include "hardware/clocks.h"
#include "hardware/vreg.h"

// Fill SCRATCH_X (now only the bottom of core 0's stack) with a marker, so the
// Bluetooth screen can show how close the stack has come to the end.
#define STACK_FILL 0x5AFE5AFEu
uint32_t stack_free_bytes(void) {
    uint32_t *p = (uint32_t *)0x20080000;
    uint32_t n = 0;
    while (n < 1024 && p[n] == STACK_FILL) n++;
    return n * 4;
}

void roms_missing_screen(int missing);
int main(void) {
    for (uint32_t *p = (uint32_t *)0x20080000; p < (uint32_t *)0x20081000; p++) *p = STACK_FILL;
    // the display/audio code uses fixed DMA channels: reserve them so the
    // Wi-Fi/Bluetooth driver (which claims "any free" channel) cannot take them
    dma_channel_claim(TFT_DMA_CHANNEL);
    for (int c = AUD_DMA_CHANNEL; c < AUD_DMA_CHANNEL + 3; c++) dma_channel_claim(c);
//    vreg_set_voltage(VREG_VOLTAGE_1_05);
//    set_sys_clock_khz(125000, true);    
//    set_sys_clock_khz(150000, true);    
//    set_sys_clock_khz(133000, true);    
//    set_sys_clock_khz(200000, true);    
//    set_sys_clock_khz(210000, true);    
//    set_sys_clock_khz(230000, true);    
//    set_sys_clock_khz(225000, true);    

    set_sys_clock_khz(150000, true);   // default (stock clock); PICOC64.CFG "cpu=" can change it
    *((uint32_t *)(0x40010000+0x58)) = 2 << 16; //CLK_HSTX_DIV = 2 << 16; // HSTX clock/2
    stdio_init_all();

    emu_init();
    {   // the Commodore ROMs come from the SD card (not included, for copyright reasons)
        int missing = roms_load();
        if (missing & (ROM_KERNAL | ROM_BASIC | ROM_CHARGEN)) roms_missing_screen(missing);
    }
    
    // Initialize DMA for frame buffer transfers
    fb_dma_init();
    
    char * filename;
#ifdef FILEBROWSER
    // while (true) {      
    //     if (menuActive()) {
    //         uint16_t bClick = emu_DebounceLocalKeys();
    //         int action = handleMenu(bClick);
    //         filename = menuSelection();   
    //         if (action == ACTION_RUN) {
    //           break;    
    //         }
    //         tft.waitSync();
    //     }
    // }
#endif    
    emu_start();
    emu_Init(filename);
    tft.startRefresh();
    struct repeating_timer timer;
    add_repeating_timer_ms(25, repeating_timer_callback, NULL, &timer);
    core1_hook = kbd_poll_core1;    
    uint32_t lines = 0;
    while (true) {
        emu_Step();
        if ((++lines & 31) == 0) radio_poll();     // Wi-Fi/Bluetooth chip, if started
    }
}

static unsigned short palette16[PALETTE_SIZE];
void emu_SetPaletteEntry(unsigned char r, unsigned char g, unsigned char b, int index)
{
    if (index<PALETTE_SIZE) {
        palette16[index]  = RGBVAL16(r,g,b);        
    }
}

void emu_DrawLinePal16(unsigned char * VBuf, int width, int height, int line) 
{
    if (skip == 0) {
         tft.writeLinePal(width,height,line, VBuf, palette16);
    }
}

void __not_in_flash_func(emu_DrawLine16)(unsigned short * VBuf, int width, int height, int line)
{
    // PicoCalc: copy the line into the frame buffer (byte-swapped RGB565);
    // the whole frame goes to the LCD by DMA at vsync, without blocking the emulator.
    if (line < 0 || line >= FB_HEIGHT || out_count[line] == 0) return;
    int w = width > FB_WIDTH ? FB_WIDTH : width;
    uint8_t *row = &frame_buffer[out_first[line] * FB_WIDTH * 2];
    uint32_t *dst = (uint32_t *)row;
    const uint16_t *src = VBuf;
    for (int i = 0; i < w; i += 2) {
        uint32_t a = src[i], b = src[i + 1];
        *dst++ = ((a >> 8) | ((a & 0xff) << 8)) | (((b >> 8) | ((b & 0xff) << 8)) << 16);
    }
    for (int k = 1; k < out_count[line]; k++) memcpy(row + k * FB_WIDTH * 2, row, FB_WIDTH * 2);
}

// ======================================================================
// Screenshots (Ctrl+F10): the C64 picture as it was last drawn, unscaled (320x240, or
// 320x200 in the x1.5 mode, which has no border lines), as a 24-bit BMP in c64/shots/.
// Runs on core 0 at the end of a frame, so the frame buffer holds a whole frame.
// ======================================================================
static void put16(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static bool take_screenshot(char *name, int namelen) {
    static int next = 1;
    char path[48];
    f_mkdir(ROMSDIR "/shots");
    FILINFO fi;
    for (; next <= 9999; next++) {
        snprintf(path, sizeof(path), ROMSDIR "/shots/SHOT%04d.BMP", next);
        if (f_stat(path, &fi) != FR_OK) break;
    }
    if (next > 9999) return false;
    snprintf(name, namelen, "SHOT%04d.BMP", next);
    int rows = 0;
    for (int y = 0; y < FB_HEIGHT; y++) if (out_count[y]) rows++;
    const int W = FB_WIDTH, rowbytes = W * 3;               // 960: already a multiple of 4
    uint8_t h[54] = {'B', 'M'};
    put32(h + 2, 54 + rows * rowbytes); put32(h + 10, 54);
    put32(h + 14, 40); put32(h + 18, W); put32(h + 22, rows);   // bottom-up, as most readers expect
    put16(h + 26, 1); put16(h + 28, 24); put32(h + 34, rows * rowbytes);
    put32(h + 38, 2835); put32(h + 42, 2835);                   // 72 dpi
    FIL f; UINT n;
    if (f_open(&f, path, FA_WRITE | FA_CREATE_NEW) != FR_OK) return false;
    bool ok = f_write(&f, h, 54, &n) == FR_OK && n == 54;
    uint8_t *buf = (uint8_t *)picoc64_scratch;     // one row, 320 * 3 bytes (shared buffer)
    for (int y = FB_HEIGHT - 1; ok && y >= 0; y--) {
        if (!out_count[y]) continue;
        const uint8_t *src = &frame_buffer[out_first[y] * FB_WIDTH * 2];
        for (int x = 0; x < W; x++) {
            uint16_t p = (uint16_t)(src[2 * x] << 8 | src[2 * x + 1]);   // stored byte-swapped
            uint8_t r = (p >> 11) & 31, g = (p >> 5) & 63, b = p & 31;
            buf[3 * x] = (b << 3) | (b >> 2);
            buf[3 * x + 1] = (g << 2) | (g >> 4);
            buf[3 * x + 2] = (r << 3) | (r >> 2);
        }
        ok = f_write(&f, buf, rowbytes, &n) == FR_OK && n == (UINT)rowbytes;
    }
    if (f_close(&f) != FR_OK) ok = false;
    if (!ok) f_unlink(path);
    else next++;
    return ok;
}

// ======================================================================
// F10 menu (runs on core 0 at the end of a frame; the emulation is paused)
// ======================================================================
#define MENU_Y0 40            // top of the C64 picture area on the panel
#define MROWS   20            // 20 text rows of 12 px in the 240 px picture area

static void mtext(int col, int row, const char *t, int fg = WHITE, int bg = BLACK) {
    lcd_set_text_colors(fg, bg);
    lcd_set_cursor(col * 8, MENU_Y0 + row * 12);
    lcd_print_string((char *)t);
}
static void mclear(void) { draw_rect_spi(0, MENU_Y0, 319, MENU_Y0 + 239, BLACK); }

static int menu_wait_key(void) {
    int c;
    while ((c = menu_pop()) < 0) { radio_poll(); sleep_ms(2); }
    return c;
}

static const char *basename_of(const char *p) {
    const char *b = strrchr(p, '/');
    return b ? b + 1 : p;
}

// ---- file browser: files in c64/ and its sub-folders ending with ext
// The browser only runs from the F10 menu, while the frame buffer is idle (the menu draws
// straight to the LCD), so its lists live in the frame buffer instead of their own 11 KB of RAM.
// Next frame, the VIC rewrites every line before the buffer is sent again.
#define MAXFILES 256
#define FNLEN 96                                    // long names no longer cut at 39 characters
#define fnames ((char (*)[FNLEN])frame_buffer)
#define fisdir ((bool *)(frame_buffer + MAXFILES * FNLEN))
#define forder ((int *)(frame_buffer + MAXFILES * FNLEN + MAXFILES))
static int fcount;

static int ent_cmp(const void *a, const void *b) {
    int ia = *(const int *)a, ib = *(const int *)b;
    if (fisdir[ia] != fisdir[ib]) return fisdir[ia] ? -1 : 1;    // folders first
    return strcasecmp(fnames[ia], fnames[ib]);
}

// ext may list several endings: ".D64|.G64|.ZIP"
static bool ends_with_ci(const char *s, const char *ext) {
    size_t n = strlen(s);
    while (*ext) {
        const char *bar = strchr(ext, '|');
        size_t e = bar ? (size_t)(bar - ext) : strlen(ext);
        if (n >= e && strncasecmp(s + n - e, ext, e) == 0) return true;
        if (!bar) break;
        ext = bar + 1;
    }
    return false;
}

static void scan_files(const char *dir, const char *ext) {
    DIR d; FILINFO fi;
    while (fb_dma_busy) tight_loop_contents();           // the lists live in the frame buffer
    fcount = 0;
    if (f_opendir(&d, dir) == FR_OK) {
        while (fcount < MAXFILES && f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
            if (fi.fname[0] == '.') continue;
            bool isdir = fi.fattrib & AM_DIR;
            if (!isdir && !ends_with_ci(fi.fname, ext)) continue;
            strncpy(fnames[fcount], fi.fname, FNLEN - 1); fnames[fcount][FNLEN - 1] = 0;
            fisdir[fcount] = isdir;
            fcount++;
        }
        f_closedir(&d);
    }
    for (int i = 0; i < fcount; i++) forder[i] = i;
    qsort(forder, fcount, sizeof(int), ent_cmp);
}

// Browse c64/ and sub-folders. Returns -1 on Esc, 0..nextras-1 for an extra entry,
// or nextras when a file was chosen (full path in out). curdir is kept per picker.
static void show_message(const char *a, const char *b);
void roms_missing_screen(int missing);
static char browse_zip[160];          // the zip the last chosen file was unzipped from, or ""
static int browse(const char *title, const char *ext, const char **extras, int nextras,
                  char *curdir, char *out, int outlen) {
    browse_zip[0] = 0;
    if (!curdir[0]) strcpy(curdir, ROMSDIR);
    static char zipname[160];                       // inside this .zip, or ""
    zipname[0] = 0;
    char inner[48];                                 // the endings wanted inside a zip (without .ZIP)
    snprintf(inner, sizeof(inner), "%s", ext);
    { char *z = strstr(inner, "|.ZIP"); if (z) *z = 0; }       // callers write .ZIP last, in capitals
    while (true) {
        if (zipname[0]) {
            while (fb_dma_busy) tight_loop_contents();
            int n = zip_list(zipname, inner, fnames, MAXFILES);
            fcount = n < 0 ? 0 : n;
            for (int i = 0; i < fcount; i++) { fisdir[i] = false; forder[i] = i; }
        } else scan_files(curdir, ext);
        bool up = zipname[0] || strcmp(curdir, ROMSDIR) != 0;
        int nup = up ? 1 : 0;
        int total = nextras + nup + fcount, sel = 0, top = 0;
        const int rows = 15;
        bool reload = false;
        while (!reload) {
            mclear();
            mtext(0, 0, title, YELLOW);
            char where[41];
            if (zipname[0]) snprintf(where, sizeof(where), " zip: %.33s", basename_of(zipname));
            else snprintf(where, sizeof(where), " %.38s/", curdir);
            mtext(0, 1, where, GRAY);
            if (total == 0) mtext(1, 3, "(nothing here)", GRAY);
            for (int i = 0; i < rows && top + i < total; i++) {
                int k = top + i;
                char line[41];
                int col = WHITE;
                if (k < nextras) { snprintf(line, sizeof(line), " %-38.38s", extras[k]); col = CYAN; }
                else if (k < nextras + nup) { snprintf(line, sizeof(line), " %-38.38s", "[..] up one folder"); col = YELLOW; }
                else {
                    int e = forder[k - nextras - nup];
                    if (fisdir[e]) { char b[40]; snprintf(b, sizeof(b), "[%.36s]", fnames[e]); snprintf(line, sizeof(line), " %-38.38s", b); col = YELLOW; }
                    else snprintf(line, sizeof(line), " %-38.38s", fnames[e]);
                }
                bool hl = (k == sel);
                mtext(0, 3 + i, line, hl ? BLACK : col, hl ? GREEN : BLACK);
            }
            mtext(0, 19, "Up/Dn Lt/Rt=page Enter=open Esc=back", GRAY);
            lcd_spi_raise_cs();
            int c = menu_wait_key();
            if (c == 0xB1 || c == 0x85) return -1;
            if (c == 0x08 && up) {   // Backspace = up one folder (or out of the zip)
                if (zipname[0]) zipname[0] = 0;
                else { char *sl = strrchr(curdir, '/'); if (sl) *sl = 0; }
                reload = true; continue;
            }
            if (total == 0) continue;
            if (c == 0xB5 && sel > 0) sel--;
            else if (c == 0xB6 && sel < total - 1) sel++;
            else if (c == 0xB4) sel = sel > rows ? sel - rows : 0;
            else if (c == 0xB7) sel = sel + rows < total ? sel + rows : total - 1;
            else if (c == 0x0A || c == 0x0D) {
                if (sel < nextras) return sel;
                if (sel < nextras + nup) {
                    if (zipname[0]) zipname[0] = 0;
                    else { char *sl = strrchr(curdir, '/'); if (sl) *sl = 0; }
                    reload = true; continue;
                }
                int e = forder[sel - nextras - nup];
                if (zipname[0]) {
                    // extract to c64/_zip/ (kept: changes to a disk written there survive)
                    char dst[160];
                    f_mkdir(ROMSDIR "/_zip");
                    snprintf(dst, sizeof(dst), ROMSDIR "/_zip/%s", basename_of(fnames[e]));
                    FILINFO fi;
                    if (f_stat(dst, &fi) != FR_OK) {
                        mclear(); mtext(1, 8, "Unzipping...", YELLOW); lcd_spi_raise_cs();
                        char entry[FNLEN]; strcpy(entry, fnames[e]);
                        int r = zip_extract(zipname, entry, dst, frame_buffer + 65536);
                        if (r) { show_message("Could not unzip", basename_of(entry)); reload = true; continue; }
                    }
                    snprintf(out, outlen, "%s", dst);
                    snprintf(browse_zip, sizeof(browse_zip), "%s", zipname);
                    return nextras;
                }
                if (!fisdir[e] && is_zip(fnames[e])) {
                    snprintf(zipname, sizeof(zipname), "%s/%s", curdir, fnames[e]);
                    reload = true; continue;
                }
                if (fisdir[e]) {
                    if (strlen(curdir) + strlen(fnames[e]) + 2 < 128) { strcat(curdir, "/"); strcat(curdir, fnames[e]); }
                    reload = true; continue;
                }
                snprintf(out, outlen, "%s/%s", curdir, fnames[e]);
                return nextras;
            }
            if (sel < top) top = sel;
            if (sel >= top + rows) top = sel - rows + 1;
        }
    }
}

// No KERNAL/BASIC/character ROM on the card: explain, and wait for a power cycle
void roms_missing_screen(int missing) {
    draw_rect_spi(0, 0, 319, 319, BLACK);
    mtext(0, 0, " PicoC64 " PICOC64_VERSION ": Commodore ROMs needed", YELLOW);
    mtext(1, 2, "Copy these files from VICE or", WHITE);
    mtext(1, 3, "C64 Forever to the SD card folder", WHITE);
    mtext(1, 4, "c64/roms/ and switch on again:", WHITE);
    int r = 6;
    if (missing & ROM_KERNAL)  mtext(2, r++, "kernal-901227-03.bin (8 KB)", RED);
    if (missing & ROM_BASIC)   mtext(2, r++, "basic-901226-01.bin (8 KB)", RED);
    if (missing & ROM_CHARGEN) mtext(2, r++, "chargen-901225-01.bin (4 KB)", RED);
    if (missing & ROM_1541)    mtext(2, r++, "dos1541-325302-01+901229-05.bin", YELLOW);
    r++;
    mtext(1, r++, "(kernal.bin, basic.bin, chargen.bin,", GRAY);
    mtext(1, r++, " 1541.bin also work; 1541 is only", GRAY);
    mtext(1, r++, " needed for the true drive)", GRAY);
    mtext(1, r + 1, "The ROMs are (C) Commodore/Cloanto,", GRAY);
    mtext(1, r + 2, "so PicoC64 cannot include them.", GRAY);
    lcd_spi_raise_cs();
    for (;;) sleep_ms(1000);
}

static void show_message(const char *a, const char *b) {
    mclear();
    mtext(1, 8, a, YELLOW);
    mtext(1, 10, b, WHITE);
    mtext(1, 13, "Press any key", GRAY);
    lcd_spi_raise_cs();
    menu_wait_key();
}

// load a .PRG straight into memory and RUN / SYS it
static bool load_prg_and_run(const char *path) {
    FIL f; UINT n;
    if (f_open(&f, path, FA_READ) != FR_OK) return false;
    uint32_t size = f_size(&f);
    uint8_t hdr[2];
    if (size < 3 || f_read(&f, hdr, 2, &n) != FR_OK) { f_close(&f); return false; }
    uint16_t addr = hdr[0] | (hdr[1] << 8);
    if ((uint32_t)addr + size - 2 > 0x10000) { f_close(&f); return false; }
    f_read(&f, &cpu.RAM[addr], size - 2, &n);
    f_close(&f);
    uint16_t end = addr + size - 2;
    cpu.RAM[0xAE] = end & 0xff; cpu.RAM[0xAF] = end >> 8;
    if (addr == 0x0801) {
        for (int zp = 0x2D; zp <= 0x31; zp += 2) { cpu.RAM[zp] = end & 0xff; cpu.RAM[zp + 1] = end >> 8; }
        c64_TypeKeys("RUN\r", 4);
    } else {
        char cmd[12];
        int k = snprintf(cmd, sizeof(cmd), "SYS%u\r", addr);
        c64_TypeKeys(cmd, k);
    }
    return true;
}

// ---- .T64 tape archives: pick a file inside, load and RUN/SYS it; the T64 stays in the
// "datasette" so the program can load further parts from tape (t64.cpp)
static int t64_choose(const char *path, t64_file *dir, int cnt) {
    int sel = 0, top = 0;
    const int rows = 15;
    while (true) {
        mclear();
        mtext(0, 0, " Tape: pick a file to load", YELLOW);
        char where[41];
        snprintf(where, sizeof(where), " %.38s", basename_of(path));
        mtext(0, 1, where, GRAY);
        for (int i = 0; i < rows && top + i < cnt; i++) {
            int k = top + i;
            char line[41];
            snprintf(line, sizeof(line), " %-16s  $%04X-$%04X", dir[k].name, dir[k].start, (dir[k].start + dir[k].len) & 0xffff);
            bool hl = (k == sel);
            mtext(0, 3 + i, line, hl ? BLACK : WHITE, hl ? GREEN : BLACK);
        }
        mtext(0, 19, "Up/Dn Lt/Rt=page Enter=load Esc=back", GRAY);
        lcd_spi_raise_cs();
        int c = menu_wait_key();
        if (c == 0xB1 || c == 0x85 || c == 0x08) return -1;
        if (c == 0xB5 && sel > 0) sel--;
        else if (c == 0xB6 && sel < cnt - 1) sel++;
        else if (c == 0xB4) sel = sel > rows ? sel - rows : 0;
        else if (c == 0xB7) sel = sel + rows < cnt ? sel + rows : cnt - 1;
        else if (c == 0x0A || c == 0x0D) return sel;
        if (sel < top) top = sel;
        if (sel >= top + rows) top = sel - rows + 1;
    }
}

// pick a file on the tape: its index, or -1 (cancelled or unreadable)
static int t64_pick(const char *path) {
    t64_file *dir = t64_dir;
    int cnt = t64_read_dir(path, dir, T64_MAXFILES);
    if (cnt <= 0) { show_message("Not a readable .T64 tape:", basename_of(path)); return -1; }
    return cnt == 1 ? 0 : t64_choose(path, dir, cnt);
}

// load file i of the tape (t64_pick read the directory) and RUN/SYS it. Returns 1 if loaded.
static int load_t64_index(const char *path, int i) {
    t64_file *dir = t64_dir;
    int end = t64_load(path, dir[i], 0);
    if (end < 0) { show_message("Could not load from the tape:", dir[i].name); return 0; }
    t64_mount(path, i + 1);
    uint16_t addr = dir[i].start;
    cpu.RAM[0xAE] = end & 0xff; cpu.RAM[0xAF] = (end >> 8) & 0xff;
    if (addr == 0x0801) {
        for (int zp = 0x2D; zp <= 0x31; zp += 2) { cpu.RAM[zp] = end & 0xff; cpu.RAM[zp + 1] = (end >> 8) & 0xff; }
        c64_TypeKeys("RUN\r", 4);
    } else {
        char cmd[12];
        int k = snprintf(cmd, sizeof(cmd), "SYS%u\r", addr);
        c64_TypeKeys(cmd, k);
    }
    return 1;
}

static bool ask_yes(const char *a, const char *b) {
    mclear();
    mtext(1, 8, a, YELLOW);
    mtext(1, 10, b, WHITE);
    mtext(1, 13, "Y = yes, any other key = no", GRAY);
    lcd_spi_raise_cs();
    int c = menu_wait_key();
    return c == 'y' || c == 'Y';
}

// Picked file is a VICE snapshot (checked by content, whatever its name)?
// Returns -1 if not, 1 if it was loaded (close the menu), 0 if declined or failed.
static int offer_vsf(const char *path, bool ask) {
    if (!vsf_is_snapshot(path)) return -1;
    if (ask && !ask_yes("This is a VICE snapshot.", "Load it now?")) return 0;
    cart_eject(false);                     // snapshots with a cartridge are refused anyway
    int e = vsf_load(path);
    if (e == VSF_OK) return 1;
    show_message("Snapshot not loaded:", vsf_error(e));
    return 0;
}

static int autostart_run_pending = 0;
bool help_redraw = false;   // frames to wait before typing RUN after LOAD"*",8,1

static void next_blank_name(char *path, int len, char *label) {
    for (int i = 1; i < 1000; i++) {
        snprintf(path, len, ROMSDIR "/DISK%03d.D64", i);
        FILINFO fi;
        if (f_stat(path, &fi) != FR_OK) { snprintf(label, 17, "DISK%03d", i); return; }
    }
}

// ---- CPU speed: changed live; peripherals that derive from the clock are re-timed
extern "C" void pico_fatfs_retime(void);
extern void pwm_audio_retime(void);
static const int cpu_khz[4] = {150000, 200000, 250000, 280000};
static const char *cpu_name[4] = {"150 MHz (default)", "200 MHz", "250 MHz", "280 MHz"};
static int cpu_mode = 0;                 // 150 MHz default
static void set_cpu_speed(int m) {
    if (m < 0 || m > 3) return;
    while (fb_dma_busy) tight_loop_contents();
    clk_pause = true;                                     // keyboard I2C on core 1 waits
    uint64_t t = time_us_64();
    while (!clk_paused && time_us_64() - t < 100000) tight_loop_contents();
    set_sys_clock_khz(cpu_khz[m], true);
    spi_set_baudrate(Pico_LCD_SPI_MOD, LCD_SPI_SPEED);    // LCD
    pico_fatfs_retime();                                  // SD card
    i2c_set_baudrate(I2C_KBD_MOD, I2C_KBD_SPEED);         // keyboard
    pwm_audio_retime();                                   // audio pitch
    radio_retime();                                       // Wi-Fi/Bluetooth chip link
    clk_pause = false;
    cpu_mode = m;
}

static const char *dn_names[3] = {"OFF", "Quiet", "Loud"};

// ---- settings file: c64/PICOC64.CFG
static bool drive_redraw = false, bredraw_pending = false;
// last folder of each file browser (P, 8, 9), kept in the settings file across restarts
static char prgdir[128] = "", d64dir8[128] = "", d64dir9[128] = "";
static uint32_t dir_hash(const char *d) { uint32_t h = 2166136261u; while (*d) h = (h ^ (uint8_t)*d++) * 16777619u; return h; }
static bool ntsc_pref = false;               // N in the menu: NTSC C64 (a .cjm can switch for a game)

// ---- power settings
static const int lcd_levels[5] = {255, 180, 110, 60, 25};
static const char *lcd_names[5] = {"100%", "70%", "45%", "25%", "10%"};
static const int kbd_levels[3] = {0, 40, 160};
static const char *kbd_names[3] = {"off", "dim", "bright"};
static const int dim_secs[4] = {0, 60, 180, 600};
static const char *dim_names[4] = {"never", "1 min", "3 min", "10 min"};
static int lcd_level = 0, kbd_level = 1, dim_mode = 0;
static bool dimmed = false;
static void apply_backlights(void) { lcd_bl_req = lcd_levels[lcd_level]; kbd_bl_req = kbd_levels[kbd_level]; dimmed = false; }
static uint16_t rd_color(const char *d) {
    return strchr(d + 6, 'W') ? RED : (strchr(d + 6, 'R') ? YELLOW : GRAY);
}
// the settings are read and written in the shared work buffer (cjm.h); cfg_load starts
// Bluetooth (which reads config_ftp.conf into that buffer too) only after parsing
static void cfg_save(void) {
    FIL f; UINT n; char *b = picoc64_scratch; const int bsize = sizeof(picoc64_scratch);
    int k = snprintf(b, bsize, "scale=%d\nbt=%d\ncpu=%d\ntruedrive=%d\nlcd=%d\nkbl=%d\ndim=%d\n", scale_mode,
                     bt_enabled ? 1 : 0, cpu_mode, drive1541_enabled() ? 1 : 0, lcd_level, kbd_level, dim_mode);
    if (ntsc_pref) k += snprintf(b + k, bsize - k, "ntsc=1\n");
    if (disknoise_level) k += snprintf(b + k, bsize - k, "drvnoise=%d\n", disknoise_level);
    // mounted disk images, so they come back after a reboot
    for (int dev = 8; dev <= 9; dev++)
        if (vdrive_mounted(dev) && k < (int)bsize - 1)
            k += snprintf(b + k, bsize - k, "d%d%s=%s\n", dev, vdrive_readonly(dev) ? "ro" : "rw", vdrive_path(dev));
    // browser folders (only when not the top folder c64/)
    const char *dk[3] = {"dirp=", "dir8=", "dir9="};
    const char *dv[3] = {prgdir, d64dir8, d64dir9};
    for (int i = 0; i < 3; i++)
        if (dv[i][0] && strcmp(dv[i], ROMSDIR) && k < (int)bsize - 1)
            k += snprintf(b + k, bsize - k, "%s%s\n", dk[i], dv[i]);
    if (k >= (int)bsize) k = bsize - 1;
    if (f_open(&f, ROMSDIR "/PICOC64.CFG", FA_CREATE_ALWAYS | FA_WRITE) == FR_OK) { f_write(&f, b, k, &n); f_close(&f); }
}
static void cfg_load(void) {
    FIL f; UINT n; char *b = picoc64_scratch; const int bsize = sizeof(picoc64_scratch); memset(b, 0, bsize);
    bool migrate = false;
    if (f_open(&f, ROMSDIR "/PICOC64.CFG", FA_READ) != FR_OK) {
        if (f_open(&f, ROMSDIR "/CALC64.CFG", FA_READ) != FR_OK) return;
        migrate = true;                                    // settings from the old Calc64 name
    }
    f_read(&f, b, bsize - 1, &n); f_close(&f);
    const char *p = strstr(b, "scale=");
    if (p) { int m = p[6] - '0'; if (m >= 0 && m < 4) set_scale(m); }
    p = strstr(b, "cpu=");
    if (p) { int m = p[4] - '0'; if (m >= 0 && m < 4 && m != cpu_mode) set_cpu_speed(m); }
    bool start_bt = strstr(b, "bt=1") && PICOC64_BLUETOOTH;
    for (int dev = 8; dev <= 9; dev++) {             // remount the disk images used last time
        char key[8];
        for (int ro = 1; ro >= 0; ro--) {
            snprintf(key, sizeof(key), "d%d%s=", dev, ro ? "ro" : "rw");
            const char *q = strstr(b, key);
            if (!q) continue;
            q += strlen(key);
            char path[160]; int i = 0;
            while (q[i] && q[i] != '\n' && q[i] != '\r' && i < (int)sizeof(path) - 1) { path[i] = q[i]; i++; }
            path[i] = 0;
            if (path[0]) vdrive_mount(dev, path, ro);
        }
    }
    {   // browser folders: used only if still there and inside c64/
        const char *dk[3] = {"dirp=", "dir8=", "dir9="};
        char *dv[3] = {prgdir, d64dir8, d64dir9};
        for (int i = 0; i < 3; i++) {
            const char *q = strstr(b, dk[i]);
            if (!q) continue;
            q += 5;
            char d[128]; int j = 0;
            while (q[j] && q[j] != '\n' && q[j] != '\r' && j < (int)sizeof(d) - 1) { d[j] = q[j]; j++; }
            d[j] = 0;
            FILINFO fi;
            size_t rl = strlen(ROMSDIR);
            if (!strncmp(d, ROMSDIR "/", rl + 1) && !strstr(d, "/..") && f_stat(d, &fi) == FR_OK && (fi.fattrib & AM_DIR))
                strcpy(dv[i], d);
        }
    }
    if (strstr(b, "truedrive=1")) drive1541_enable(true);
    if (strstr(b, "ntsc=1")) { ntsc_pref = true; c64_SetNTSC(true, true); }
    if ((p = strstr(b, "lcd=")) && p[4] >= '0' && p[4] <= '4') lcd_level = p[4] - '0';
    if ((p = strstr(b, "kbl=")) && p[4] >= '0' && p[4] <= '2') kbd_level = p[4] - '0';
    if ((p = strstr(b, "drvnoise=")) && p[9] >= '0' && p[9] <= '2') disknoise_level = p[9] - '0';
    if ((p = strstr(b, "dim=")) && p[4] >= '0' && p[4] <= '3') dim_mode = p[4] - '0';
    apply_backlights();
    if (migrate) { cfg_save(); f_unlink(ROMSDIR "/CALC64.CFG"); }
    if (start_bt) { bt_enabled = true; btpad_start(); }    // last: it reuses the buffer
}

static void show_keys(void) {
    static const char *k[][2] = {
        {"Esc",              "RUN/STOP"},
        {"Brk  (Shift+Esc)", "Shift+RUN/STOP"},
        {"End  (Shift+Del)", "RESTORE"},
        {"Esc + End",        "RUN/STOP+RESTORE"},
        {"Back/Del, Alt+I",  "DEL, INST"},
        {"Home (Shift+Tab)", "CLR/HOME"},
        {"Caps Lock",        "SHIFT LOCK (toggle)"},
        {"Arrows",           "Cursor keys"},
        {"F1 .. F5",         "C64 F1 .. F5"},
        {"Shift+F1 .. F3",   "C64 F6 .. F8"},
        {"F10  (Shift+F5)",  "This menu"},
        {"Ctrl+F10",         "Screenshot to c64/shots"},
        {"F9   (Shift+F4)",  "Firmware menu"},
        {"Ctrl+F9",          "Restart emulator"},
        {"Ctrl / Alt",       "CTRL / C="},
        {"\\ ^ _ ~",          "Pound, up, left arrow, pi"},
    };
    mclear();
    mtext(0, 0, " PicoCalc key   C64 key", YELLOW);
    int n = sizeof(k) / sizeof(k[0]);
    for (int i = 0; i < n; i++) {
        mtext(1, 2 + i, k[i][0], CYAN);
        mtext(18, 2 + i, k[i][1], WHITE);
    }
    mtext(1, 18, "Joystick: arrows, Space/Enter fire", GRAY);
    mtext(0, 19, "Press any key for credits", GRAY);
    lcd_spi_raise_cs();
    int c = menu_wait_key();
    if (c == 0xB1 || c == 0x90 || c == 0x85) return;
    static const char *cr[] = {
        "PicoC64 " PICOC64_VERSION "  (GPL v3 or later)",
        "",
        "MCUME: Jean-Marc Harvengt",
        "PicoCalc port: J. Suker (recursiveescapes),",
        "  Ken (whatskenmaking)",
        "Teensy64 C64 core: Frank Boesing",
        "6502 core: Mike Chambers",
        "reSID: Dag Lem",
        "1541 drive, CIAs: Frodo 4, Christian Bauer",
#if PICOC64_BLUETOOTH
        "BTstack: BlueKitchen GmbH",
#endif
#if PICOC64_RADIO
        "cyw43 driver: George Robotics",
#endif
        "Pico SDK: Raspberry Pi Ltd",
#if PICOC64_WIFI
        "lwIP: A. Dunkels & contributors",
#endif
        "FatFs: ChaN",
        "uf2loader: pelrun",
        "C64/1541 ROMs: Commodore",
        "Full list and licences: PICOC64.md",
    };
    mclear();
    mtext(0, 0, " Credits - thank you!", YELLOW);
    for (unsigned i = 0; i < sizeof(cr) / sizeof(cr[0]); i++) mtext(1, 2 + i, cr[i], i == 0 ? CYAN : WHITE);
    mtext(0, 19, "Press any key", GRAY);
    lcd_spi_raise_cs();
    menu_wait_key();
}

#if PICOC64_WIFI
static void ftp_screen(void) {
    mclear();
    mtext(0, 0, " FTP server", YELLOW);
    mtext(1, 2, "Starting Wi-Fi...", WHITE);
    lcd_spi_raise_cs();
    if (!radio_init()) { show_message("Wi-Fi chip did not start", ""); return; }
    if (ftp_start() < 0) { show_message("FTP not started:", ftp_status()); if (!btpad_started()) radio_off(); return; }
    char last_s[48] = "", last_c[48] = "", last_l[48] = "";
    uint64_t t0 = time_us_64();
    bool listening = false;
    while (true) {
        int r = ftp_poll();
        if (r == 1) listening = true;
        if (r < 0 || (!listening && time_us_64() - t0 > 50000000)) {   // ftp_poll retries for 45 s
            char st[48];
            snprintf(st, sizeof(st), "%s", r < 0 ? ftp_status() : "timed out after 50 s");
            ftp_stop();
            if (!btpad_started()) radio_off();
            // Reminder (GitHub issue #2): without country=, channels 12 and 13 are never scanned
            mclear();
            mtext(1, 3, "Wi-Fi failed:", YELLOW);
            mtext(1, 5, st, WHITE);
            if (ftp_country()[0]) {
                char c[44]; snprintf(c, sizeof(c), "Wi-Fi region: country=%s", ftp_country());
                mtext(1, 8, c, GRAY);
                mtext(1, 9, "Check ssid= and password= in", GRAY);
                mtext(1, 10, "/config_ftp.conf", GRAY);
            } else if (!strstr(st, "password") && !strstr(st, "config") && !strstr(st, "ssid") && !strstr(st, "country")) {
                mtext(1, 8, "No country= in /config_ftp.conf, so", YELLOW);
                mtext(1, 9, "only Wi-Fi channels 1-11 are used.", YELLOW);
                mtext(1, 10, "If your router is on channel 12 or 13", WHITE);
                mtext(1, 11, "add your country, e.g. country=GB", WHITE);
                mtext(1, 12, "(then restart PicoC64: R in the menu)", GRAY);
            }
            mtext(1, 15, "Press any key", GRAY);
            lcd_spi_raise_cs();
            menu_wait_key();
            return;
        }
        if (strcmp(last_s, ftp_status()) || strcmp(last_c, ftp_client()) || strcmp(last_l, ftp_last())) {
            strcpy(last_s, ftp_status()); strcpy(last_c, ftp_client()); strcpy(last_l, ftp_last());
            mclear();
            mtext(0, 0, " FTP server  (emulator paused)", YELLOW);
            mtext(1, 3, last_s, listening ? GREEN : WHITE);
            if (listening) {
                mtext(1, 5, "User/password from /config_ftp.conf", GRAY);
                mtext(1, 6, "Passive mode. Games go in /c64", GRAY);
            }
            mtext(1, 9, last_c, CYAN);
            mtext(1, 11, last_l, WHITE);
            {
                char c[44];
                if (ftp_country()[0]) snprintf(c, sizeof(c), "Wi-Fi region: %s", ftp_country());
                else snprintf(c, sizeof(c), "Wi-Fi region: worldwide (ch 1-11)");
                mtext(1, 17, c, GRAY);
            }
            mtext(0, 19, "Esc = stop FTP and return", GRAY);
            lcd_spi_raise_cs();
        }
        int c = menu_pop();
        if (c == 0xB1 || c == 0x90 || c == 0x85) break;
    }
    ftp_stop();
    if (!btpad_started()) radio_off();                    // Wi-Fi chip fully off again
}

#endif

uint32_t stack_free_bytes(void);
#if PICOC64_BLUETOOTH
#ifdef BTDIAG
// Diagnostic build: a rolling log of Bluetooth events in rows 10-17, drawn at once, and a
// heartbeat with the stack spare in row 18, so a photo after a hang shows where it stopped.
extern void (*btpad_log)(const char *);
static int diag_row = 0;
static void diag_log(const char *t) {
    static uint32_t n = 0;
    char l[44];
    snprintf(l, sizeof(l), "%4lu %-34.34s", (unsigned long)(++n % 10000), t);
    mtext(0, 10 + diag_row, l, CYAN);
    diag_row = (diag_row + 1) % 8;
    mtext(0, 10 + diag_row, "                                        ", BLACK);
    lcd_spi_raise_cs();
}
#endif
static void bt_screen(void) {
    static char last[260]; last[0] = 0;
#ifdef BTDIAG
    btpad_log = diag_log;
    uint32_t beat = 0;
#endif
    while (true) {
#ifdef BTDIAG
        {
            uint32_t t = to_ms_since_boot(get_absolute_time());
            if (t - beat >= 1000) {
                beat = t;
                char h[44];
                snprintf(h, sizeof(h), "alive %5lus  stack spare %4lu  ", (unsigned long)(t / 1000), (unsigned long)stack_free_bytes());
                mtext(0, 18, h, YELLOW);
                lcd_spi_raise_cs();
            }
        }
#endif
        char st[48], l1[48];
        { char t[48]; snprintf(t, sizeof(t), "Status: %s", btpad_status()); snprintf(st, sizeof(st), "%-38.38s", t); }
        { char t[48]; snprintf(t, sizeof(t), "Buttons: %s", btpad_last_buttons()); snprintf(l1, sizeof(l1), "%-38.38s", t); }
        char l2[48]; { char t[48]; snprintf(t, sizeof(t), "Stick: %s", btpad_axes()); snprintf(l2, sizeof(l2), "%-38.38s", t); }
        char l3[48]; snprintf(l3, sizeof(l3), "%-39.39s", btpad_raw());
        static char now[260]; snprintf(now, sizeof(now), "%s|%s|%s|%s|%d", st, l1, l2, l3, bt_enabled);
        // redraw at most 5 times a second: a pad sends reports far faster than the LCD can be
        // repainted, and the radio must keep being polled meanwhile
        static uint32_t last_draw = 0;
        uint32_t tnow = to_ms_since_boot(get_absolute_time());
        if (strcmp(now, last) && (tnow - last_draw > 200 || !last[0])) {
            last_draw = tnow;
            bool full = !last[0] || strchr(last, '|') == nullptr ||
                        strncmp(now, last, strchr(now, '|') - now) != 0 || now[strlen(now) - 1] != last[strlen(last) - 1];
            strcpy(last, now);
            if (full) mclear();
            mtext(0, 0, " Bluetooth gamepad", YELLOW);
            mtext(1, 2, st, btpad_state() == BTP_CONNECTED ? GREEN : WHITE);
            mtext(1, 4, l1, GRAY);
            mtext(1, 5, l2, GRAY);
            mtext(0, 6, l3, GRAY);
            mtext(1, 7, bt_enabled ? "O  Bluetooth on   [ON]" : "O  Bluetooth on   [OFF]");
            mtext(1, 8, "P  Pair a new pad (search 15 s)");
            mtext(1, 9, "X  Forget the paired pad");
#ifndef BTDIAG
            mtext(1, 12, "Pad: D-pad/stick = joystick", GRAY);
            mtext(1, 13, "A/B = fire, X/Y = Space", GRAY);
            mtext(1, 14, "Start = F1, Select = RUN/STOP", GRAY);
            mtext(1, 15, "Port follows the J setting", GRAY);
#endif
            mtext(0, 19, "Esc = back", GRAY);
            { char sf[24]; snprintf(sf, sizeof(sf), "stack spare %4lu", (unsigned long)stack_free_bytes()); mtext(22, 19, sf, GRAY); }
            lcd_spi_raise_cs();
        }
        int c = menu_pop();
        if (c < 0) { radio_poll(); continue; }
        if (c >= 'A' && c <= 'Z') c += 32;
        if (c == 0xB1 || c == 0x90 || c == 0x85) {
#ifdef BTDIAG
            btpad_log = nullptr;
#endif
            btpad_flush(); break;
        }
        if (c == 'o') {
            bt_enabled = !bt_enabled;
            if (bt_enabled) btpad_start(); else btpad_stop();
            cfg_save();
        }
        if (c == 'p') { if (!bt_enabled) { bt_enabled = true; btpad_start(); cfg_save(); } btpad_pair(); }
        if (c == 'x') btpad_forget();
    }
}

// Turn the PicoCalc off: keyboard BIOS 1.4+ register 0x0E (write 0x8E, delay in seconds),
// as in simimod's Shift+O. Settings and pairing data are written to the SD card first.
#endif

static void power_off(void) {
    cfg_save();
    btpad_flush();
    mclear();
    mtext(1, 8, "Turning off...", YELLOW);
    lcd_spi_raise_cs();
    clk_pause = true;                                    // take the keyboard I2C bus from core 1
    uint64_t t = time_us_64();
    while (!clk_paused && time_us_64() - t < 100000) tight_loop_contents();
    uint8_t msg[2] = { 0x8E, 1 };
    i2c_write_timeout_us(I2C_KBD_MOD, I2C_KBD_ADDR, msg, 2, false, 50000);
    sleep_ms(4000);                                      // power goes within the delay
    clk_pause = false;
    mclear();
    mtext(1, 8, "Still on: power-off needs keyboard", RED);
    mtext(1, 9, "BIOS 1.4 or newer. Hold the power", RED);
    mtext(1, 10, "button to switch off instead.", RED);
    mtext(0, 19, "Press any key", GRAY);
    lcd_spi_raise_cs();
    menu_wait_key();
}

static void power_screen(void) {
    while (true) {
        char l[44];
        mclear();
        mtext(0, 0, " Power and battery", YELLOW);
        int pct = battery_pct;
        if (pct >= 0) snprintf(l, sizeof(l), "Battery: %d%% %s", pct, battery_chg ? "(charging)" : "");
        else snprintf(l, sizeof(l), "Battery: (no reading yet)");
        mtext(1, 2, l, battery_chg ? GREEN : WHITE);
        snprintf(l, sizeof(l), "Radio: Bluetooth %s, Wi-Fi off", bt_enabled ? "on" : "off");
        mtext(1, 3, l, GRAY);
        snprintf(l, sizeof(l), "L  Screen brightness  [%s]", lcd_names[lcd_level]);
        mtext(1, 5, l);
        snprintf(l, sizeof(l), "K  Keyboard light     [%s]", kbd_names[kbd_level]);
        mtext(1, 6, l);
        snprintf(l, sizeof(l), "D  Dim when idle      [%s]", dim_names[dim_mode]);
        mtext(1, 7, l);
        snprintf(l, sizeof(l), "U  CPU speed  [%s]", cpu_name[cpu_mode]);
        mtext(1, 8, l);
        mtext(1, 9, "O  Turn the PicoCalc off");
        mtext(1, 10, "Saving tips: lower brightness and CPU", GRAY);
        mtext(1, 11, "speed, Bluetooth off when not in use.", GRAY);
        mtext(1, 12, "Idle dim: any key or pad input wakes.", GRAY);
        mtext(0, 19, "Esc = back", GRAY);
        lcd_spi_raise_cs();
        int c = menu_wait_key();
        if (c >= 'A' && c <= 'Z') c += 32;
        if (c == 0xB1 || c == 0x90 || c == 0x85) return;
        if (c == 'l') { lcd_level = (lcd_level + 1) % 5; apply_backlights(); cfg_save(); }
        if (c == 'k') { kbd_level = (kbd_level + 1) % 3; apply_backlights(); cfg_save(); }
        if (c == 'd') { dim_mode = (dim_mode + 1) % 4; cfg_save(); }
        if (c == 'u') { set_cpu_speed((cpu_mode + 1) % 4); cfg_save(); }
        if (c == 'o') power_off();
    }
}

// returns true if the menu should close (state loaded)
static bool state_screen(bool save) {
    mclear();
    mtext(0, 0, save ? " Save state" : " Load state", YELLOW);
    for (int i = 1; i <= 4; i++) {
        char l[40];
        snprintf(l, sizeof(l), "%d  Slot %d   %s", i, i, state_exists(i) ? "(used)" : "(empty)");
        mtext(1, 2 + i, l, state_exists(i) ? WHITE : GRAY);
    }
    mtext(1, 9, "States are files c64/STATEn.C64S", GRAY);
    if (!save) mtext(1, 11, "S  Load a VICE snapshot (.vsf)");
    mtext(0, 19, "1-4 = choose slot, Esc = back", GRAY);
    lcd_spi_raise_cs();
    while (true) {
        int c = menu_wait_key();
        if (c == 0xB1 || c == 0x90 || c == 0x85) return false;
        if (!save && (c == 's' || c == 'S')) {
            static char vsfdir[128] = "";
            char path[160];
            if (browse(" VICE snapshot", ".VSF|.ZIP", nullptr, 0, vsfdir, path, sizeof(path)) != 0) return false;
            int v = offer_vsf(path, false);
            if (v < 0) show_message("Not a VICE snapshot:", basename_of(path));
            return v == 1;
        }
        if (c < '1' || c > '4') continue;
        int slot = c - '0';
        if (save) {
            show_message(state_save(slot) ? "State saved to slot" : "Save FAILED for slot", slot == 1 ? "1" : slot == 2 ? "2" : slot == 3 ? "3" : "4");
            return false;
        }
        if (!state_exists(slot)) continue;
        if (state_load(slot)) return true;
        show_message("Could not load this state", "(made by an incompatible build?)");
        return false;
    }
}

// ---- THEC64 .cjm next to the game just loaded or mounted (cjm.cpp)
static char overlay_msg[44] = "";                 // shown over the picture for a moment
// true if the .cjm for path asks for the other video standard (PAL/NTSC) than now
static bool cjm_video_differs(const char *path) {
    cjm_load_for(path, browse_zip);
    return cjm.loaded && cjm.video >= 0 && (cjm.video == 1) != vic_ntsc;
}
// load waiting for the C64 to restart after a PAL/NTSC switch (the KERNAL clears RAM)
static char defer_path[160];
static int defer_kind = 0, defer_idx = 0, defer_frames = 0;   // kind: 1 PRG, 2 T64 file
static void cjm_apply(const char *path) {
    cjm_load_for(path, browse_zip);
    if (!cjm.loaded) return;
    if (cjm.video >= 0 && (cjm.video == 1) != vic_ntsc) c64_SetNTSC(cjm.video == 1, true);   // e.g. disk in drive 8
    if (cjm.port && joyMode) joyMode = cjm.port == 1 ? 2 : 1;     // keyboard joystick in that port
    if (cjm.accuratedisk && !cart_mode && d1541_rom_loaded && !drive1541_enabled()) drive1541_enable(true);
    snprintf(overlay_msg, sizeof(overlay_msg), " %s ", cjm_summary());
}

static void run_menu(void) {
    inMenu = true;
    picoCalc_ReleaseAll();
    joyBits = 0; emu_SetPad(0);
    while (fb_dma_busy) tight_loop_contents();
    audio_mute = true;
    mq_tail = mq_head;   // drop stale keys

    static const char *jn[3] = {"KEYBOARD", "PORT 2", "PORT 1"};
    bool done = false;
    while (!done) {
        char l[44];
        mclear();
        mtext(0, 0, " PicoC64 " PICOC64_VERSION " menu", YELLOW);
        mtext(20, 0, "Esc/F5/F10 = back", GRAY);
        int r = 1;                                           // 19 rows: 1 to 19
        if (cart_mode) { snprintf(l, sizeof(l), "P  Load file [cart: %.18s]", cart_name()); mtext(1, r++, l); }
        else mtext(1, r++, "P  Load PRG, T64, cart or snapshot");
        snprintf(l, sizeof(l), "8  Drive 8: %-16.16s %s", vdrive_mounted(8) ? basename_of(vdrive_path(8)) : "(folder c64/)",
                 vdrive_mounted(8) ? (vdrive_readonly(8) ? "RO" : "RW") : "");
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "9  Drive 9: %-16.16s %s", vdrive_mounted(9) ? basename_of(vdrive_path(9)) : "(empty)",
                 vdrive_mounted(9) ? (vdrive_readonly(9) ? "RO" : "RW") : "");
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "W  Drive 8 write protect   [%s]", vdrive_mounted(8) ? (vdrive_readonly(8) ? "ON" : "OFF") : "--");
        mtext(1, r++, l);
        mtext(1, r++, "A  Autostart drive 8 (LOAD\"*\",8,1)");
        snprintf(l, sizeof(l), "D  True drive 8 (fastload) [%s]", drive1541_enabled() ? "ON" : "OFF");
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "I  True drive noise        [%s]", dn_names[disknoise_level]);
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "J  Joystick                [%s]", jn[joyMode]);
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "T  Turbo                   [%s]", turbo ? "ON" : "OFF");
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "S  Screen scale  [%s]", scales[scale_mode].name);
        mtext(1, r++, l);
        snprintf(l, sizeof(l), "N  C64 video     [%s]", vic_ntsc ? "NTSC 60 Hz" : "PAL 50 Hz");
        mtext(1, r++, l);                                    // (CPU speed: U, also under E)
#if PICOC64_BLUETOOTH
        snprintf(l, sizeof(l), "B  Bluetooth pad [%.20s]", bt_enabled ? btpad_status() : "off");
        mtext(1, r++, l);
#endif
#if PICOC64_WIFI
        mtext(1, r++, "F  FTP server (Wi-Fi)");
#endif
        mtext(1, r++, "K  Key reference and credits");
        mtext(1, r++, "C  C64 cold reset");
        mtext(1, r++, "R  Restart emulator");
        mtext(1, r++, "M  Firmware menu (uf2loader)");
        mtext(1, r++, "V / L  Save / load state (4 slots)");
        mtext(1, r++, "E  Power: brightness, battery, dim");
        lcd_spi_raise_cs();

        int c = menu_wait_key();
        if (c >= 'A' && c <= 'Z') c += 32;
        switch (c) {
        case 0xB1: case 0x90: case 0x85: done = true; break;
        case 'p': {
            char path[160];
            uint32_t was = dir_hash(prgdir);
            const char *ex[] = {"<Eject cartridge>"};
            int nx = cart_mode ? 1 : 0;
            int k = browse(" Load PRG, T64, cartridge or snapshot", ".PRG|.T64|.CRT|.VSF|.ZIP", ex, nx, prgdir, path, sizeof(path));
            if (was != dir_hash(prgdir)) cfg_save();             // remember the folder for next time
            if (k == 0 && nx) { cart_eject(true); done = true; }
            else if (k == nx) {
                int v = offer_vsf(path, false);
                if (v == 1) done = true;
                else if (v == 0) {}
                else if (cart_is_crt(path)) {
                    if (cjm_video_differs(path)) c64_SetNTSC(cjm.video == 1, false);   // cart_insert resets
                    int e = cart_insert(path);
                    if (e == CART_OK) { cjm_apply(path); done = true; }
                    else show_message("Cartridge not loaded:", cart_error(e));
                }
                else if (t64_is_t64(path)) {
                    int i = t64_pick(path);
                    if (i >= 0 && cjm_video_differs(path)) {           // switch, load once restarted
                        c64_SetNTSC(cjm.video == 1, true);
                        snprintf(defer_path, sizeof(defer_path), "%s", path);
                        defer_kind = 2; defer_idx = i; defer_frames = 600; done = true;
                    } else if (i >= 0 && load_t64_index(path, i)) { cjm_apply(path); done = true; }
                }
                else if (cjm_video_differs(path)) {
                    c64_SetNTSC(cjm.video == 1, true);
                    snprintf(defer_path, sizeof(defer_path), "%s", path);
                    defer_kind = 1; defer_frames = 600; done = true;
                }
                else if (load_prg_and_run(path)) { cjm_apply(path); done = true; }
                else show_message("Could not load", basename_of(path));
            }
            break;
        }
        case '8': {
            const char *ex[] = {"<Eject: use loose files in c64/>"};
            char path[160];
            uint32_t was = dir_hash(d64dir8);
            int k = browse(" Drive 8 image (read-only)", ".D64|.D81|.G64|.ZIP", ex, 1, d64dir8, path, sizeof(path));
            if (was != dir_hash(d64dir8)) cfg_save();             // remember the folder for next time
            int v = k == 1 ? offer_vsf(path, true) : -1;
            if (v == 1) { done = true; break; }
            if (v == 0) break;
            if (k == 0) vdrive_eject(8);
            else if (k == 1 && !vdrive_mount(8, path, true)) show_message("Could not mount", basename_of(path));
            else if (k == 1) cjm_apply(path);
            else if (k == 1 && vdrive_is_g64(8) && !drive1541_enabled()) {
                drive1541_enable(true);                    // a G64 can only be read by the true drive
                show_message(drive1541_enabled() ? "G64: true drive switched on" : "G64 needs the 1541 ROM:",
                             drive1541_enabled() ? "" : "c64/roms/1541.bin");
            }
            if (k >= 0) cfg_save();
            break;
        }
        case '9': {
            const char *ex[] = {"<New blank image>", "<Eject>"};
            char path[160];
            uint32_t was = dir_hash(d64dir9);
            int k = browse(" Drive 9 image (writable)", ".D64|.D81|.ZIP", ex, 2, d64dir9, path, sizeof(path));
            if (was != dir_hash(d64dir9)) cfg_save();
            int v = k == 2 ? offer_vsf(path, true) : -1;
            if (v == 1) { done = true; break; }
            if (v == 0) break;
            if (k == 0) {
                char label[17];
                next_blank_name(path, sizeof(path), label);
                if (vdrive_create_blank(path, label) && vdrive_mount(9, path, false))
                    show_message("New disk in drive 9:", basename_of(path));
                else show_message("Could not create", basename_of(path));
            } else if (k == 1) vdrive_eject(9);
            else if (k == 2 && !vdrive_mount(9, path, false)) show_message("Could not mount", basename_of(path));
            if (k >= 0) cfg_save();
            break;
        }
        case 'w':
            if (vdrive_mounted(8)) { vdrive_set_readonly(8, !vdrive_readonly(8)); cfg_save(); }
            break;
        case 'a':
            if (!vdrive_mounted(8)) { show_message("No image in drive 8", "Press 8 to choose one"); break; }
            {   // LOAD"*",8,1 abbreviated as L<shift-O> to fit the 10-key buffer
                const char k[] = {'L', (char)0xCF, '"', '*', '"', ',', '8', ',', '1', '\r'};
                c64_TypeKeys(k, 10);
                autostart_run_pending = 25;
            }
            done = true;
            break;
        case 'd':
            if (cart_mode) { show_message("True drive is off while a", "cartridge is in (P to eject)"); break; }
            if (!d1541_rom_loaded) { show_message("True drive needs the 1541 ROM:", "c64/roms/1541.bin"); break; }
            drive1541_enable(!drive1541_enabled()); cfg_save(); break;
        case 'i': disknoise_level = (disknoise_level + 1) % 3; cfg_save(); break;
        case 'k': show_keys(); break;
        case 'e': power_screen(); break;
#if PICOC64_WIFI
        case 'f': ftp_screen(); break;
#endif
#if PICOC64_BLUETOOTH
        case 'b': bt_screen(); break;
#endif
        case 'v': state_screen(true); break;
        case 'l': if (state_screen(false)) done = true; break;
        case 's': set_scale((scale_mode + 1) % 4); cfg_save(); break;
        case 'u': set_cpu_speed((cpu_mode + 1) % 4); cfg_save(); break;
        case 'n':
            if (ask_yes(vic_ntsc ? "Switch to a PAL C64 (50 Hz)?" : "Switch to an NTSC C64 (60 Hz)?",
                        "The C64 restarts (disks stay in)")) {
                c64_SetNTSC(!vic_ntsc, true);
                ntsc_pref = vic_ntsc;
                cfg_save();
                done = true;
            }
            break;
        case 'j': joyMode = (joyMode + 1) % 3; break;
        case 't': turbo = !turbo; break;
        case 'c': c64_ColdReset(); done = true; break;
        case 'r':
            watchdog_hw->scratch[0] = 0;
            watchdog_reboot(0, 0, 10);
            while (true) tight_loop_contents();
        case 'm':
            watchdog_hw->scratch[0] = 0xe98cc638u;
            watchdog_hw->scratch[1] = 1;
            watchdog_reboot(0, 0, 10);
            while (true) tight_loop_contents();
        }
    }
    mclear();
    lcd_spi_raise_cs();
    audio_mute = false;
    menuRequest = false;
    inMenu = false;
}

void emu_DrawVsync(void)
{
    skip += 1;
    skip &= VID_FRAME_SKIP;

    static bool cfg_done = false;
    if (!cfg_done) { cfg_done = true; set_scale(0); cfg_load(); }
    if (scale_clear && !fb_dma_busy) {
        memset(frame_buffer, 0, sizeof(frame_buffer));
        drive_redraw = true;
        draw_rect_spi(0, 0, 319, 319, BLACK);
        lcd_spi_raise_cs();
        scale_clear = false;
        help_redraw = true;
    }
    {   // Bluetooth pad -> joystick bits + a few keys
        int b = btpad_bits();
        // port: the J menu setting; in keyboard mode the pad uses port 2, or a .cjm's port
        bool p1 = (joyMode == 2) || (joyMode == 0 && cjm.port == 1);
        int m = 0;
        if (b & BTP_UP)    m |= p1 ? MASK_JOY1_UP    : MASK_JOY2_UP;
        if (b & BTP_DOWN)  m |= p1 ? MASK_JOY1_DOWN  : MASK_JOY2_DOWN;
        if (b & BTP_LEFT)  m |= p1 ? MASK_JOY1_LEFT  : MASK_JOY2_LEFT;
        if (b & BTP_RIGHT) m |= p1 ? MASK_JOY1_RIGHT : MASK_JOY2_RIGHT;
        if (b & BTP_FIRE)  m |= p1 ? MASK_JOY1_BTN   : MASK_JOY2_BTN;
        // extra buttons: B, X/Y, Start, Select. Without a .cjm: fire, Space, F1, RUN/STOP.
        // With one, the THEC64 positions right fire (6), left triangle (7), A (10) and C (12).
        static const int xbit[4] = {BTP_FIRE2, BTP_SPACE, BTP_F1, BTP_RUNSTOP};
        static const int xpos[4] = {5, 6, 9, 11};
        static const uint16_t xdef[4] = {CJM_JF, CJM_KEY(0x20), CJM_KEY(0x81), CJM_KEY(0xB1)};
        static const int jmask[2][6] = {{0, MASK_JOY2_UP, MASK_JOY2_DOWN, MASK_JOY2_LEFT, MASK_JOY2_RIGHT, MASK_JOY2_BTN},
                                        {0, MASK_JOY1_UP, MASK_JOY1_DOWN, MASK_JOY1_LEFT, MASK_JOY1_RIGHT, MASK_JOY1_BTN}};
        static int lastb = 0;
        static uint16_t held[4];                  // the key each extra button pressed, for its release
        for (int i = 0; i < 4; i++) {
            uint16_t a = cjm.have_map ? cjm.map[xpos[i]] : xdef[i];
            bool on = b & xbit[i];
            if (!CJM_IS_KEY(a)) { if (on && a) m |= jmask[p1][a]; }
            if (on && !(lastb & xbit[i]) && CJM_IS_KEY(a)) { held[i] = a; picoCalc_KeyEvent(a & 0xff, true); }
            if (!on && (lastb & xbit[i]) && held[i]) { picoCalc_KeyEvent(held[i] & 0xff, false); held[i] = 0; }
        }
        if (m != bt_mask) { bt_mask = m; emu_SetPad(joyBits | bt_mask); last_input_ms = to_ms_since_boot(get_absolute_time()); }
        lastb = b;
    }
    {   // dim the screen after a spell with no keys or pad input
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (!last_input_ms) last_input_ms = now;
        if (dim_mode && !dimmed && now - last_input_ms > (uint32_t)dim_secs[dim_mode] * 1000u) {
            lcd_bl_req = lcd_levels[4] < lcd_levels[lcd_level] ? lcd_levels[4] : lcd_levels[lcd_level];
            dimmed = true;
        } else if (dimmed && now - last_input_ms < 1000u) {
            lcd_bl_req = lcd_levels[lcd_level];
            dimmed = false;
        }
    }
    if (shotRequest) {
        shotRequest = false;
        char name[16] = "";
        bool ok = take_screenshot(name, sizeof(name));
        while (fb_dma_busy) tight_loop_contents();
        // shown for a moment over the picture; the next frames draw over it
        char m[40];
        snprintf(m, sizeof(m), ok ? " Saved c64/shots/%s " : " Screenshot failed%s ", ok ? name : "");
        lcd_set_text_colors(BLACK, ok ? GREEN : RED);
        lcd_set_cursor((320 - 8 * (int)strlen(m)) / 2, 152);
        lcd_print_string(m);
        lcd_spi_raise_cs();
        sleep_ms(700);
    }
    if (overlay_msg[0] && !inMenu && !menuRequest) {        // e.g. what a .cjm set
        while (fb_dma_busy) tight_loop_contents();
        lcd_set_text_colors(BLACK, CYAN);
        lcd_set_cursor((320 - 8 * (int)strlen(overlay_msg)) / 2, 152);
        lcd_print_string(overlay_msg);
        lcd_spi_raise_cs();
        overlay_msg[0] = 0;
        sleep_ms(900);
    }
    // the load after a PAL/NTSC switch: once the restarted KERNAL waits for keys at READY
    // ($E5CD-$E5D5; the RAM test takes about 2 s), or after 600 frames at most
    if (defer_frames > 0 && (--defer_frames == 0 || (defer_frames < 570 && cpu.pc >= 0xE5CD && cpu.pc <= 0xE5D5))) {
        defer_frames = 0;
        bool ok = defer_kind == 2 ? load_t64_index(defer_path, defer_idx) : load_prg_and_run(defer_path);
        if (ok) cjm_apply(defer_path);
        defer_kind = 0;
    }
    if (menuRequest && !inMenu) {
        run_menu();
        extern bool help_redraw; help_redraw = true;
        drive_redraw = true;
    }
    if (autostart_run_pending > 0) {
        autostart_run_pending--;
        if (autostart_run_pending == 0) {
            if (c64_AtPrompt()) c64_TypeKeys("RUN\r", 4);
            else autostart_run_pending = 1;   // still loading: try again next frame
        }
    }
    
    // Send frame buffer to LCD during VSync
    {
        static uint32_t frames = 0;
        static uint64_t t0 = 0;
        static char fpsbuf[24] = "";
        static bool pending = false;
        uint64_t now = time_us_64();
        frames++;
        if (t0 == 0) t0 = now;
        if (now - t0 >= 2000000) {
            float fps = frames * 1000000.0f / (float)(now - t0);
            snprintf(fpsbuf, sizeof(fpsbuf), "%3d%%", (int)(fps * (vic_ntsc ? 100.0f / 59.83f : 2.0f) + 0.5f));   // 100% = 50 (NTSC 59.83) fps
            frames = 0; t0 = now; pending = true;
#ifdef AUDIODIAG
            // core 1: share of time refilling audio, share asleep, refills missed so far
            extern void audio_diag(uint32_t *, uint32_t *, uint32_t *);
            uint32_t miss, busy, slept;
            audio_diag(&miss, &busy, &slept);
            extern void digi_diag(int *, int *, int *);
            int dr, dl, dn;
            digi_diag(&dr, &dl, &dn);
            static char adbuf[44];
            snprintf(adbuf, sizeof(adbuf), "SND%lu%% Z%lu%% M%lu R%d%% L%d N%d   ", (unsigned long)(busy / 20000), (unsigned long)(slept / 20000), (unsigned long)miss, dr, dl, dn);
            if (scales[scale_mode].H == 240 && !fb_dma_busy) {
                lcd_set_text_colors(YELLOW, BLACK);
                lcd_set_cursor(0, 308);
                lcd_print_string(adbuf);
                lcd_spi_raise_cs();
            }
#endif
        }
        // Key help in the black bar above the picture (drawn once)
        static bool helpDone = false;
        if (help_redraw) { helpDone = false; help_redraw = false; }
        if (scales[scale_mode].H != 240) helpDone = true;   // no room for the help bar
        if (!helpDone && !fb_dma_busy) {
            draw_rect_spi(0, 0, 319, 39, BLACK);      // clear top bar (boot leftovers)
            draw_rect_spi(0, 280, 319, 319, BLACK);   // clear bottom bar
            lcd_set_text_colors(RGB(160,160,160), BLACK);
            lcd_set_cursor(0, 2);  lcd_print_string((char *)"F10 MENU  ^F10 Shot  F9 Fw  ^F9 Reset");
            lcd_set_cursor(0, 14); lcd_print_string((char *)"Esc RunStop Brk Sh+RunStop End Restore");
            lcd_set_cursor(0, 26); lcd_print_string((char *)"Caps ShiftLock   Sh+F1..F3 = C64 F6..F8");
            lcd_spi_raise_cs();
            helpDone = true;
        }
        // Status line in the black bar below the picture
        static int lastJoy = -1, lastLock = -1, lastTurbo = -1;
        int jm = joyMode, lk = picoCalc_ShiftLock(), tb = turbo;
        if (scales[scale_mode].H != 240) pending = false;  // no status bar when scaled
        else if ((pending || helpDone == false || jm != lastJoy || lk != lastLock || tb != lastTurbo) && !fb_dma_busy) {
            static const char *jn[3] = {"KEYB", "JOY2", "JOY1"};
            char st[48];
            snprintf(st, sizeof(st), "%-4s %s %s %-4s", jn[jm], lk ? "SHL" : "   ", tb ? "TRB" : "   ", fpsbuf);
            lcd_set_text_colors(GREEN, BLACK);
            lcd_set_cursor(0, 296);
            lcd_print_string(st);
            lcd_spi_raise_cs();
            lastJoy = jm; lastLock = lk; lastTurbo = tb;
            pending = false;
        }
    }
    // Drive activity: "D8 T18 R", flashing. True drive: track, R while the motor runs, W after
    // writes. Virtual drive (8 or 9): the track of the last sector read or written and the bytes
    // of the current file so far, held for about half a second after the last access.
    {
        static int dcount = 0, lastw = 0, wflash = 0, vhold = 0;
        static uint32_t lastvseq = 0;
        static char lastd[16] = "";
        int H = scales[scale_mode].H, gap = (320 - H) / 2;
        if (++dcount >= 8 && gap >= 9 && !fb_dma_busy) {
            dcount = 0;
            static bool blink = false;
            blink = !blink;
            char d[16] = "             ";
            int vdev, vtrk; bool vw; uint32_t vbytes;
            uint32_t vseq = vdrive_activity(&vdev, &vtrk, &vw, &vbytes);
            if (vseq != lastvseq) { lastvseq = vseq; vhold = 4; }
            if (vhold > 0) {
                vhold--;
                char kb[8];
                if (vbytes >= 1024 * 1000) snprintf(kb, sizeof(kb), "%luM", (unsigned long)(vbytes >> 20));
                else snprintf(kb, sizeof(kb), "%luK", (unsigned long)((vbytes + 1023) >> 10));
                snprintf(d, sizeof(d), "D%d T%-2d %c %4s", vdev, vtrk, blink ? (vw ? 'W' : 'R') : ' ', kb);
            } else if (drive1541_enabled()) {
                int trk; bool motor; uint32_t w;
                drive1541_status(&trk, &motor, &w);
                if ((int)w != lastw) { lastw = w; wflash = 6; }
                char rw = ' ';
                if (wflash > 0) { wflash--; rw = 'W'; }
                else if (motor) rw = 'R';
                snprintf(d, sizeof(d), "D8 T%-2d %c     ", trk, blink ? rw : ' ');
            }
            if (drive_redraw) bredraw_pending = true;
            if (strcmp(d, lastd) || drive_redraw) {
                drive_redraw = false;
                strcpy(lastd, d);
                lcd_set_text_colors(rd_color(d), BLACK);
                lcd_set_cursor(160, H == 240 ? 296 : 320 - gap + (gap - 8) / 2);
                lcd_print_string(d);
                lcd_spi_raise_cs();
            }
            // battery, right-hand end of the same line
            static char lastb[8] = "";
            char b[8] = "      ";
            int pct = battery_pct;
            if (pct >= 0) { char t[8]; snprintf(t, sizeof(t), "B%d%%%c", pct, battery_chg ? '+' : ' '); snprintf(b, sizeof(b), "%6s", t); }
            if (strcmp(b, lastb) || bredraw_pending) {
                bredraw_pending = false;
                strcpy(lastb, b);
                lcd_set_text_colors(battery_chg ? GREEN : (pct >= 0 && pct < 15 ? RED : GRAY), BLACK);
                lcd_set_cursor(272, H == 240 ? 296 : 320 - gap + (gap - 8) / 2);
                lcd_print_string(b);
                lcd_spi_raise_cs();
            }

        }
    }
    if (skip == 0) {
        fb_dma_send_frame();
    }

    // Pace emulation to real PAL speed: one frame every 20 ms (50 Hz)
    {
        static uint64_t next_frame = 0;
        uint64_t now = time_us_64();
        if (turbo) next_frame = 0;
        if (next_frame == 0 || now > next_frame + 100000) next_frame = now;   // first frame, or >100 ms behind: resync
        next_frame += vic_ntsc ? 16715 : 19950;   // PAL 985248 Hz / (63 * 312) = 50.12 Hz; NTSC 1022727 Hz / (65 * 263) = 59.83 Hz
        // sleep (WFE until a timer alarm) rather than spin: saves battery
        if (!turbo && time_us_64() + 200 < next_frame) sleep_until(from_us_since_boot(next_frame - 100));
        while (!turbo && time_us_64() < next_frame) tight_loop_contents();
    }

    volatile bool vb=vbl; 
#ifdef USE_VGA
//    while (vbl==vb) {};
//    tft.waitSync();            
#else                      
//   while (vbl==vb) {};
#endif  
}

/*
void emu_DrawLine8(unsigned char * VBuf, int width, int height, int line) 
{
    if (skip == 0) {
#ifdef USE_VGA                        
      tft.writeLine(width,height,line, VBuf);      
#endif      
    }
} 

void emu_DrawLine16(unsigned short * VBuf, int width, int height, int line) 
{
    if (skip == 0) {
#ifdef USE_VGA        
        tft.writeLine16(width,height,line, VBuf);
#else
        tft.writeLine(width,height,line, VBuf);
#endif        
    }
}  

void emu_DrawScreen(unsigned char * VBuf, int width, int height, int stride) 
{
    if (skip == 0) {
#ifdef USE_VGA                
        tft.writeScreen(width,height-TFT_VBUFFER_YCROP,stride, VBuf+(TFT_VBUFFER_YCROP/2)*stride, palette8);
#else
        tft.writeScreen(width,height-TFT_VBUFFER_YCROP,stride, VBuf+(TFT_VBUFFER_YCROP/2)*stride, palette16);
#endif
    }
}

int emu_FrameSkip(void)
{
    return skip;
}

void * emu_LineBuffer(int line)
{
    return (void*)tft.getLineBuffer(line);    
}
*/



#ifdef HAS_SND
#include "AudioPlaySystem.h"
AudioPlaySystem mymixer;

void emu_sndInit() {
  tft.begin_audio(256, mymixer.snd_Mixer);
  mymixer.start();    
}

void emu_sndPlaySound(int chan, int volume, int freq)
{
  if (chan < 6) {
    mymixer.sound(chan, freq, volume); 
  }
}

void emu_sndPlayBuzz(int size, int val) {
  mymixer.buzz(size,val); 
}

#endif

