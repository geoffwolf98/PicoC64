#include "disknoise.h"
#include "drive1541.h"
#include "pico.h"
#include "pico/stdlib.h"
#include <stdio.h>

extern "C" {
#include "emuapi.h"
#include "platform_config.h"
}

#ifndef PICOCALC
#include "kbd.h"
#endif

#include "Teensy64.h"
#include "vdrive.h"
#include <string.h>
#include <ctype.h>

#ifdef HAS_SND
#include "reSID.h"
AudioPlaySID playSID;
#endif

using namespace std;


/* IRAM_ATTR */
static void oneRasterLine(void) {
  static unsigned short lc = 1;

  while (true) {

    cpu.lineStartTime = fbmicros(); //get_ccount();
    cpu.lineCycles = cpu.lineCyclesAbs = 0;

    if (!cpu.exactTiming) {
      vic_do();
    } else {
      vic_do_simple();
    }

    if (cpu.vic.rasterLine == 0) cia_tod_tick();   // CIA TOD clocks run from the 50 Hz frame

    //Switch "ExactTiming" Mode off after a while:
    if (!cpu.exactTiming) break;
    if ( (fbmicros() - cpu.exactTimingStartTime)*1000 >= EXACTTIMINGDURATION ) {
      cpu_disableExactTiming();
      break;
    }
  };

}

const uint32_t ascii2scan[] = {
 //0 1 2 3 4 5 6 7 8 9 A B C D E F
   0,0,0,0,0,0,0,0,0,0,0x28,0,0,0x28,0,0, // 0x0A: return
   0x00,0x0,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x29, //31:RUNSTOP
   //sp  !       "     #     $      %      &      '     (        )   *    +    ,    -    .    / 
   0x2c,0x201e,0x201f,0x2020,0x2021,0x2022,0x2023,0x2024,0x2025,0x2026,0x55,0x57,0x36,0x56,0x37,0x54,
   //0  1    2    3    4    5    6    7    8    9    :    ;    <      =    >      ?
   0x27,0x1e,0x1f,0x20,0x21,0x22,0x23,0x24,0x25,0x26,0x33,0x34,0x2036,0x32,0x2037,0x2054,
   //@    A    B    C    D    E    F    G    H    I    J    K    L    M    N    O
   47,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,0x10,0x11,0x12,
   //P  Q    R    S    T    U    V    W    X    Y    Z    [      \     ]     ^    _  
   0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1a,0x1b,0x1c,0x1d,0x2026,0x31,0x2027,0x00,0x00,
    //'    a    b    c    d    e    f    g    h    i    j    k    l    m    n    o
   0,0x04,0x05,0x06,0x07,0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f,0x10,0x11,0x12,
   //p  w    r    s    t    u    v    w    x    y    z    {      |    } ~  DEL  
   0x13,0x14,0x15,0x16,0x17,0x18,0x19,0x1a,0x1b,0x1c,0x1d,0,     0,   0,0x49,0x204f,
    // 129:f1 f2      f3     f4      f5     f6      f7     f8 
   0,  0x3a,  0x3b,   0x3c,  0x3d,   0x3e,  0x3f,   0x40,  0x41,0,0,0,0,0,0,0,  // 128-143
    //           150:right  left    down   up
   0,0,0,0,0,0, 0x4f,      0x204f, 0x51,  0x2051,0,0,0,0,0,0   // 144-159 
};

// we also use USB matrix for the moment
static const uint8_t keymatrixmap[2][256] = {
  //Rows:
  // 0    1     2     3    4     5     6      7     8      9     A     B     C     D     E     F
  { 0x00, 0x00, 0x00, 0x00, 0x02, 0x08, 0x04, 0x04, 0x02, 0x04, 0x08, 0x08, 0x10, 0x10, 0x10, 0x20, //0x00
    0x10, 0x10, 0x10, 0x20, 0x80, 0x04, 0x02, 0x04, 0x08, 0x08, 0x02, 0x04, 0x08, 0x02, 0x80, 0x80, //0x10
    0x02, 0x02, 0x04, 0x04, 0x08, 0x08, 0x10, 0x10, 0x01, 0x80, 0x01, 0x00, 0x80, 0x00, 0x00, 0x20, //0x20
    0x00, 0x00, 0x40, 0x20, 0x40, 0x00, 0x20, 0x20, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, //0x30
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x40, 0x40, 0x00, 0x00, 0x80, 0x01, //0x40
    0x00, 0x01, 0x00, 0x00, 0x40, 0x40, 0x20, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x50
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x60
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x70
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x80
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x90
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xA0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xB0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xC0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xD0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xE0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x80, 0x40, 0x02
  }, //0xF0
  //Columns:
  // 0    1     2     3    4     5     6      7     8      9     A     B     C     D     E     F
  { 0x00, 0x00, 0x00, 0x00, 0x04, 0x10, 0x10, 0x04, 0x40, 0x20, 0x04, 0x20, 0x02, 0x04, 0x20, 0x04, //0x00
    0x10, 0x80, 0x40, 0x02, 0x40, 0x02, 0x20, 0x40, 0x40, 0x80, 0x02, 0x80, 0x02, 0x10, 0x01, 0x08, //0x10
    0x01, 0x08, 0x01, 0x08, 0x01, 0x08, 0x01, 0x08, 0x02, 0x80, 0x01, 0x00, 0x10, 0x00, 0x00, 0x40, //0x20
    0x00, 0x00, 0x20, 0x20, 0x04, 0x00, 0x80, 0x10, 0x00, 0x00, 0x10, 0x00, 0x20, 0x00, 0x40, 0x00, //0x30
    0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x08, 0x40, 0x00, 0x00, 0x02, 0x04, //0x40
    0x00, 0x80, 0x00, 0x00, 0x80, 0x02, 0x08, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x50
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x60
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x70
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x80
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0x90
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xA0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xB0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xC0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xD0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, //0xE0
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x04, 0x10, 0x80
  }
}; //0xF0 


struct {
  union {
    uint32_t kv;
    struct {
      uint8_t ke,   // Modifier Keys - SHIFT, CTRL, ALT... 
              kdummy,
              k,    // First pressed key
              k2;   // Second pressed key
    };
  };
  uint32_t lastkv;
  uint8_t shiftLock;
} kbdData = {0, 0, 0};




static void setKey(uint32_t k, bool pressed) {
  if (pressed) {                    // If the key is pressed
    kbdData.kv = (k << 16);         // Store the key in the high word (upper 16-bits)
    kbdData.ke = kbdData.k2;        // Set the 2nd key pressed as a modifier key
    kbdData.k2 = 0;                 // Clear the 2nd key pressed (k2) 
  }
  else                              // If the key is released
  {
    kbdData.kv = 0;                 // Clear the key value (kv) 
  }
}

static void pushStringToTextEntry(char * text) {
    char c;
    while ((c = *text++)) {
        setKey(ascii2scan[c], true); 
        sleep_ms(20);
        setKey(ascii2scan[c], false); 
        sleep_ms(20);
    }
}


uint8_t cia1PORTA(void) {

  uint8_t v;

  v = ~cpu.cia1.R[0x02] | (cpu.cia1.R[0x00] & cpu.cia1.R[0x02]);
  int keys = emu_GetPad();
#ifndef PICOMPUTER
  /*
  if (oskbActive) keys = 0;
  */
#endif  
  if (!cpu.swapJoysticks) {
    if (keys & MASK_JOY2_BTN) v &= 0xEF;
    if (keys & MASK_JOY2_UP) v &= 0xFE;
    if (keys & MASK_JOY2_DOWN) v &= 0xFD;
    if (keys & MASK_JOY2_RIGHT) v &= 0xF7;
    if (keys & MASK_JOY2_LEFT) v &= 0xFB;
  } else {
    if (keys & MASK_JOY1_BTN) v &= 0xEF;
    if (keys & MASK_JOY1_UP) v &= 0xFE;
    if (keys & MASK_JOY1_DOWN) v &= 0xFD;
    if (keys & MASK_JOY1_RIGHT) v &= 0xF7;
    if (keys & MASK_JOY1_LEFT) v &= 0xFB;
  }	


  if (!kbdData.kv) return v; //Keine Taste gedrückt

  uint8_t filter = ~cpu.cia1.R[0x01] & cpu.cia1.R[0x03];
  
  if (kbdData.k) {
    if ( keymatrixmap[1][kbdData.k] & filter)  v &= ~keymatrixmap[0][kbdData.k];
  }

  if (kbdData.ke) {
    if (kbdData.ke & 0x02) { //Shift-links
      if ( keymatrixmap[1][0xff] & filter) v &= ~keymatrixmap[0][0xff];
    }
    if (kbdData.ke & 0x20) { //Shift-rechts
      if ( keymatrixmap[1][0xfe] & filter) v &= ~keymatrixmap[0][0xfe];
    }
    if (kbdData.ke & 0x11) { //Control
      if ( keymatrixmap[1][0xfd] & filter) v &= ~keymatrixmap[0][0xfd];
    }
    if (kbdData.ke & 0x88) { //Windows (=> Commodore)
      if ( keymatrixmap[1][0xfc] & filter) v &= ~keymatrixmap[0][0xfc];
    }
  }
 
  return v;
}


uint8_t cia1PORTB(void) {

  uint8_t v;

  v = ~cpu.cia1.R[0x03] | (cpu.cia1.R[0x01] & cpu.cia1.R[0x03]);   // PicoC64: was PRA & DDRA
  int keys = emu_GetPad();
#ifndef PICOMPUTER
  /*
  if (oskbActive) keys = 0;
  */
#endif  
  if (!cpu.swapJoysticks) {
    if (keys & MASK_JOY1_BTN) v &= 0xEF;
    if (keys & MASK_JOY1_UP) v &= 0xFE;
    if (keys & MASK_JOY1_DOWN) v &= 0xFD;
    if (keys & MASK_JOY1_RIGHT) v &= 0xF7;
    if (keys & MASK_JOY1_LEFT) v &= 0xFB;
  } else {
    if (keys & MASK_JOY2_BTN) v &= 0xEF;
    if (keys & MASK_JOY2_UP) v &= 0xFE;
    if (keys & MASK_JOY2_DOWN) v &= 0xFD;
    if (keys & MASK_JOY2_RIGHT) v &= 0xF7;
    if (keys & MASK_JOY2_LEFT) v &= 0xFB;
  }

  if (!kbdData.kv) return v; //Keine Taste gedrückt

  uint8_t filter = ~cpu.cia1.R[0x00] & cpu.cia1.R[0x02];

  if (kbdData.k) {
    if ( keymatrixmap[0][kbdData.k] & filter) v &= ~keymatrixmap[1][kbdData.k];
  }

  if (kbdData.ke) {
    if (kbdData.ke & 0x02) { //Shift-links
      if ( keymatrixmap[0][0xff] & filter) v &= ~keymatrixmap[1][0xff];
    }
    if (kbdData.ke & 0x20) { //Shift-rechts
      if ( keymatrixmap[0][0xfe] & filter) v &= ~keymatrixmap[1][0xfe];
    }
    if (kbdData.ke & 0x11) { //Control
      if ( keymatrixmap[0][0xfd] & filter) v &= ~keymatrixmap[1][0xfd];
    }
    if (kbdData.ke & 0x88) { //Windows (=> Commodore)
      if ( keymatrixmap[0][0xfc] & filter) v &= ~keymatrixmap[1][0xfc];
    }
  }

  return v;
}


void c64_Init(void)
{
  kernal_patch_init();
  disableEventResponder();
  resetPLA();
  resetCia1();
  resetCia2();
  resetVic();
  cpu_reset();
#ifdef HAS_SND  
  playSID.begin(SOUNDRATE,500);  
  emu_sndInit();
#endif  
}


void c64_Step(void)
{
	oneRasterLine();
}

void c64_Start(char * filename)
{
}


static uint8_t nbkeys = 0;  // Number of keys to process
static uint8_t kcnt = 0;
static bool toggle = true;

static char * textseq;
static char * textload = "LOAD\"\"\r\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\tRUN\r";
static char textkey[1];

static bool res=false;
static bool firsttime=true;
static int  loadtimeout=100; //100*20ms;

#ifndef PICOMPUTER
/*
#define OSKB_YPOS (240-16)

static char * oskbtext1 = "FFFFFFFF  RD\"$ABCDEFGHIJKLMNOPQRSTUVWXYZ";
static char * oskbtext2 = "12345678  TL  ,.*     0123456789        ";
static int oskbXPos = 10;
static int oskbYPos = 0;

#define OSKB_TEXT RGBVAL16(0, 0, 170)
#define OSKB_BG   RGBVAL16(255, 255, 255)
#define OSKB_HL   RGBVAL16(255, 255, 0)

int emu_oskbActive(void) {
  return (oskbActive?1:0);
}

void emu_DrawVsync(void)
{
    char sel[2]={0,0};
    if (oskbActive) {
      int fbwidth;
      tft.get_frame_buffer_size(&fbwidth,NULL);       
      tft.drawText((fbwidth-320)/2,OSKB_YPOS,oskbtext1,OSKB_TEXT,OSKB_BG,false);
      tft.drawText((fbwidth-320)/2,OSKB_YPOS+8,oskbtext2,OSKB_TEXT,OSKB_BG,false);
      sel[0]=(oskbYPos==0)?oskbtext1[oskbXPos]:oskbtext2[oskbXPos];
      tft.drawText((fbwidth-320)/2+oskbXPos*8,OSKB_YPOS+8*oskbYPos,sel,OSKB_TEXT,OSKB_HL,false);
    }
    //skip += 1;
    //skip &= VID_FRAME_SKIP;
#ifdef USE_VGA
    tft.waitSync(); 
#endif    
}
*/
#endif

//#define DEBUG 1

#ifdef DEBUG
static const char * digits = "0123456789ABCDEF";
static char buf[5] = {0,0,0,0,0};
#endif

static int iusbhk;// USB keyboard key

void picoCalc_Input(int btn) {
    static bool alreadyProcessed = false;
    if ( (btn != 0) && (alreadyProcessed == false) ) { 
      setKey(ascii2scan[btn],true);                 // Get the ASCII code and set the key as pressed
        alreadyProcessed = true;                                  // We've now registered a key press
    }
    else if (btn == 0){                          // No key is pressed
      setKey(ascii2scan[btn],false);                // Release the key
      alreadyProcessed = false;                                 // Reset the key press registered flag
    }         
}

/* PicoCalc keyboard (STM32 i2c firmware) -> C64 matrix code.
   Value format as ascii2scan: low byte = USB-style key, 0x20xx = with shift. */
static uint32_t picocalc2scan(int c) {
  switch (c) {
    case 0x08: return 0x2a;     // Backspace -> INST/DEL
    case 0x09: return 0;        // Tab: unused
    case 0x0A: case 0x0D: return 0x28; // Enter -> RETURN
    case 0xB1: return 0x29;     // Esc -> RUN/STOP
    case 0xB4: return 0x204f;   // Left  -> shift+CRSR RIGHT
    case 0xB5: return 0x2051;   // Up    -> shift+CRSR DOWN
    case 0xB6: return 0x51;     // Down  -> CRSR DOWN
    case 0xB7: return 0x4f;     // Right -> CRSR RIGHT
    case 0xD1: return 0x202a;   // Insert -> INST
    case 0xD2: return 0x4a;     // Home  -> CLR/HOME
    case 0xD4: return 0x2a;     // Del   -> INST/DEL
    case 0xD0: return 0x2029;   // Brk (Shift+Esc) -> Shift+RUN/STOP
    case 0x81: return 0x3a;     // F1
    case 0x82: return 0x203a;   // F2 = shift F1
    case 0x83: return 0x3c;     // F3
    case 0x84: return 0x203c;   // F4
    case 0x85: return 0x3e;     // F5
    case 0x86: return 0x203e;   // F6
    case 0x87: return 0x40;     // F7
    case 0x88: return 0x2040;   // F8
  }
  // PicoC64: characters the shared ascii2scan table (also used for auto-typing) gets wrong or
  // lacks, for the PicoCalc keyboard
  switch (c) {
    case '[': return 0x2033;    // Shift+:   (was Shift+9, a ')')
    case ']': return 0x2034;    // Shift+;   (was Shift+0)
    case 0x5C: return 0x49;      // pound key (PETSCII $5C)
    case '^': return 0x4b;      // up arrow key
    case '_': return 0x4e;      // left arrow key
    case '~': return 0x204b;    // Shift+up arrow = pi (was the pound key, now on backslash)
  }
  if (c >= 'A' && c <= 'Z') return ascii2scan[c] | 0x2000;   // Shift+letter: capital or PETSCII graphic
  if (c > 0 && c < 0x80) return ascii2scan[c];
  return 0;                     // modifiers, caps, F9/F10 and anything unknown
}

static int pcHeld = -1;
static int pcLast = 0;

int picoCalc_LastCode(void) { return pcLast; }

static bool pcShiftLock = false;
int picoCalc_ShiftLock(void) { return pcShiftLock; }

// PicoC64: PicoCalc Ctrl -> C64 CTRL, Alt -> C= key. They combine with the key pressed with
// them (modifier byte of the scan code: 0x01 CTRL, 0x08 C=) and also work on their own.
// Shift (0xA2 left, 0xA3 right) only counts on its own or with Ctrl/Alt (e.g. C=+Shift
// switches the character set): with other keys the PicoCalc already sends the shifted
// character, and adding C64 SHIFT to it would change it again (Shift+: is '[').
static uint32_t pcMods = 0, pcShiftMods = 0;

static void pcModsAlone(void) {
  uint32_t m = pcMods | pcShiftMods;
  if (m) setKey(m, true); else setKey(0, false);
}

void picoCalc_KeyEvent(int code, bool pressed) {
  if (code == 0xA5 || code == 0xA1 || code == 0xA2 || code == 0xA3) {
    uint32_t bit = code == 0xA5 ? 0x0100 : code == 0xA1 ? 0x0800 : code == 0xA2 ? 0x0200 : 0x2000;
    uint32_t &m = (code == 0xA2 || code == 0xA3) ? pcShiftMods : pcMods;
    if (pressed) m |= bit; else m &= ~bit;
    if (pcHeld < 0) pcModsAlone();    // no other key down: the modifiers alone
    return;
  }
  if (code == 0xC1) {                 // Caps Lock -> C64 SHIFT LOCK (toggle)
    if (pressed) pcShiftLock = !pcShiftLock;
    return;
  }
  if (code == 0xD5) {                 // End (Shift+Del) -> RESTORE (NMI)
    if (pressed) cpu.nmiLine = 1;
    return;
  }
  if (pressed) {
    pcLast = code;
    int c = code;
    if ((pcMods & 0x0100) && c >= 1 && c <= 26) c += 'a' - 1;   // Ctrl+letter sent as a control code
    uint32_t sc = picocalc2scan(c);
    if (!sc) return;
    if (pcShiftLock && !(sc & 0xff00)) sc |= 0x2000;
    uint32_t mods = pcMods;
    // PicoC64: Insert is Alt+I on the PicoCalc. The keyboard already turns that into Insert, so
    // Alt must not also count as C= here: C=+Shift+DEL switched the character set and gave DEL.
    if (c == 0xD1) mods &= ~0x0800u;
    setKey(sc | mods, true);
    pcHeld = code;
  } else if (code == pcHeld) {
    pcHeld = -1;
    pcModsAlone();
  }
}

/* Handle input from the keyboard:
  1. If there are keys to process in the text sequence, process them one at a time
  2. If there are no keys to process, check if USER1 is pressed to start the LOAD sequence
  3. If load sequence isn't being run, read the keyboard
*/
void c64_Input(int bClick) {
  if (nbkeys == 0) {
    if (loadtimeout > 0) {
      loadtimeout--; 
    }
    if ( (bClick & MASK_KEY_USER1) && !(emu_GetPad() & MASK_OSKB) ) {     // Only run the load sequence if USER1 is pressed (and OSKB not active)
      if (loadtimeout == 0) {                                             // Make sure we've waited for the load timeout
        if (firsttime) {                                                  // Only do this the first time USER1 is pressed
          firsttime = false;                                              // We've now loaded it once, so don't do it again
          textseq = textload;                                             // Set the text sequence to the LOAD sequence
          nbkeys = strlen(textseq);                                       // Number of keys to process
          kcnt=0;                                                         // Reset key counter
        }
        else {                                                            // If USER1 is pressed again, just swap the joysticks
          cpu.swapJoysticks = !cpu.swapJoysticks;                         // Swap joysticks when USER1 is
        }        
      }
    } 
    else                                       // If USER1 isn't pressed, read the keyboard
    {
      int hk = emu_ReadI2CKeyboard();             // Read the I2C keyboard
      if (iusbhk) hk = iusbhk;
      if ( (hk != 0) && (res == false) ) {        // If a key is pressed and we haven't already registered a key press
#ifdef DEBUG        
        buf[3] = 0;
        buf[0] = digits[(hk>>8)&0xf];
        buf[1] = digits[(hk>>4)&0xf];
        buf[2] = digits[hk&0xf];        
        tft.drawText(0,0,buf,RGBVAL16(0x00,0x00,0x00),RGBVAL16(0xFF,0xFF,0xFF),true);
#endif
        setKey(ascii2scan[hk],true);                 // Get the ASCII code and set the key as pressed
        res = true;                                  // We've now registered a key press
      } 
      else if (hk == 0){                          // No key is pressed
        setKey(ascii2scan[hk],false);                // Release the key
        res = false;                                 // Reset the key press registered flag
      }        
    }
  }
  else {                                            // If there are keys to autoprocess, this will automatically process them      
    char k = textseq[kcnt];                            // Get the next key to process 
    if (k != '\t') setKey(ascii2scan[k],toggle);       // Set or clear the key (if not a tab)
    if (!toggle) {                                     // If we just cleared a key
      kcnt++;                                             // Move to the next key
      nbkeys--;                                           // Decrement # of keys to process
      toggle = true;                                      // Next time we will set the key
    }
    else {                                             // If we just set a key
      toggle = false;                                     // Next time we will clear the key
    }
  }
}

void emu_KeyboardOnDown(int keymodifer, int key) {
  // Down
#ifndef PICOCALC
  if ( (key >= KBD_KEY_F1) && (key <= KBD_KEY_F8) ) iusbhk = (key - KBD_KEY_F1) + 0x85; // 133
  // Specific keys
  //153,151,150,152,0x7F 31 //U L R D DEL ESC
  else if (key == KBD_KEY_UP) iusbhk = 0x99; // 153
  else if (key == KBD_KEY_LEFT) iusbhk = 0x97; // 151
  else if (key == KBD_KEY_DOWN) iusbhk = 0x98; // 152
  else if (key == KBD_KEY_RIGHT) iusbhk = 0x96; // 150
  else if (key == KBD_KEY_BS) iusbhk = 0x7F; // 127
  else if (key == KBD_KEY_ESC) iusbhk = 0x1F; // 31
  else
    iusbhk = toupper(key);
#endif
}

void emu_KeyboardOnUp(int keymodifer, int key) {
  iusbhk = 0;
}

#ifdef HAS_SND      
void  SND_Process( void * stream, int len )
{
    playSID.update(SOUNDRATE, stream, len);
    disknoise_mix((int16_t *)stream, len);
}
#endif  


/* ---- helpers for the PicoCalc menu ---- */
extern void cpu_set_port_default(void);
void picoCalc_ReleaseAll(void) {
  setKey(0, false);
  pcHeld = -1;
}

void c64_ColdReset(void) {
  cpu_set_port_default();    // KERNAL/BASIC/IO visible so the reset vector is read from ROM
  vdrive_reset_bus();
  drive1541_reset();
  cpu_reset();
}

void c64_HardReset(void);
// PicoC64: PAL or NTSC C64 (VIC timing and SID clock), then a hard reset so the KERNAL
// sees the new machine (it tells PAL from NTSC by the number of raster lines, $02A6)
void c64_SetNTSC(bool on, bool reset) {
  vic_set_ntsc(on);
#ifdef HAS_SND
  playSID.setClock(on ? 1022727.0f : 985248.0f);
#endif
  if (reset) c64_HardReset();
}

// PicoC64: as at power on (a cartridge going in or out): RAM, the PLA, CIAs, VIC, SID and the CPU
void c64_HardReset(void) {
  resetPLA();
  resetCia1();
  resetCia2();
  resetVic();
#ifdef HAS_SND
  playSID.reset();
  extern uint8_t sid_shadow[32];
  memset(sid_shadow, 0, sizeof(sid_shadow));
#endif
  vdrive_reset_bus();
  drive1541_reset();
  cpu_reset();
}

// type text into the C64 keyboard buffer (PETSCII, max 10 chars)
void c64_TypeKeys(const char *s, int n) {
  if (n > 10) n = 10;
  for (int i = 0; i < n; i++) cpu.RAM[0x277 + i] = (uint8_t)s[i];
  cpu.RAM[0xC6] = n;
}

bool c64_AtPrompt(void) {
  return cpu.pc >= 0xE5CD && cpu.pc <= 0xE5D6 && cpu.RAM[0xC6] == 0;
}
