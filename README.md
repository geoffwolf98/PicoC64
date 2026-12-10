# PicoC64

A Commodore 64 emulator for the ClockworkPi PicoCalc with a Raspberry Pi Pico 2 W,
started from the PicoCalc port of MCUME's C64 emulator. See [PICOC64.md](PICOC64.md)
for credits and licences.

## Features

- Runs at 50 Hz on the 320x320 screen. Scaling options are x1, x1.2, x1.33 (fill) and x1.5.
- Virtual drives 8 and 9 for .d64 (1541) and .d81 (1581, 800 KB) images. Drive 9 can hold a
  new blank .d64 disk. A .d81 works through the KERNAL (LOAD, SAVE, OPEN, directory); the true
  drive is a 1541, so it cannot read a .d81, which stays on the virtual drive.
- Drive light: while a drive is in use, e.g. "D8 T18 R 34K" shows next to the battery: the
  drive, the track, R or W (flashing) and, on the virtual drives, the bytes of the current
  file so far. It shows below the picture in the x1, x1.2 and x1.5 scales (not in x1.33 fill).
  LOAD, SAVE, SEQ files and block commands are supported.
- True 1541 drive emulation, ported from Frodo, for fastloaders. G64 images work too.
- Cartridges (.crt) from F10 > P: plain 8K, 16K and Ultimax cartridges (type 0), e.g.
  International Soccer, and Simons' BASIC (type 4). F10 > P > Eject cartridge takes it out. While a cartridge is in, the
  true drive is off (its ROM buffer holds the cartridge); the virtual drives still work.
  Bank-switched types (Ocean, Magic Desk, EasyFlash) are not supported yet.
- Screenshots: Ctrl+F10 saves the C64 picture (320x240, unscaled) as a BMP in c64/shots/.
- Tapes (.t64) from F10 > P: with more than one file inside you pick which to load. The tape
  then stays in the "datasette", so a program that loads further parts from tape (LOAD from
  device 1) gets them from the .t64. Loaders that read the tape signal themselves (turbo tape)
  need a real tape recording (.tap), which is not supported.
- You can browse inside .zip files for .d64, .d81, .g64, .prg, .t64, .crt and .vsf.
- VICE snapshots (.vsf) load from F10 > P, F10 > L > S, or the drive browsers. They are
  recognised by content, so a snapshot saved with the wrong name (e.g. .d64) still loads.
  Snapshots from VICE 2.x and 3.x (x64 and x64sc) are supported; not ones with a cartridge.
- F10 menu: disk images, PRG and cartridge loader, joystick port, turbo, screen scale, CPU speed,
  save states, FTP server, Bluetooth gamepads, power settings and a key reference.
- Bluetooth gamepads, Classic and BLE (tested with an Amazon Luna), and stereo SID sound.
- Battery level, screen and keyboard brightness, dim when idle, and power off.

## Setting up the SD card

```
c64/                 games: .prg, .t64, .d64, .d81, .g64, .crt, .zip (sub-folders are fine)
c64/roms/            the Commodore ROMs (see below)
c64/shots/           screenshots (made by PicoC64)
config_ftp.conf      optional, for FTP: ssid=  password=  ftp_user=  ftp_password=
```

**The Commodore ROMs are not included.** They are copyright Commodore, and Cloanto
now claims the rights. Copy them from VICE (its `C64` and `DRIVES` folders) or from
C64 Forever into `c64/roms/`:

| File | Size | Needed for |
|---|---|---|
| `kernal-901227-03.bin` (or `kernal.bin`) | 8 KB | always |
| `basic-901226-01.bin` (or `basic.bin`) | 8 KB | always |
| `chargen-901225-01.bin` (or `chargen.bin`) | 4 KB | always |
| `dos1541-325302-01+901229-05.bin` (or `1541.bin`) | 16 KB | true drive and G64 only |

Launch `PicoC64.uf2` from pelrun's [uf2loader](https://github.com/pelrun/uf2loader).

## Keys

| Key | Action |
|---|---|
| F10 (Shift+F5) | Menu. Esc, F5 or F10 closes it |
| Ctrl+F10 | Screenshot to c64/shots/ (BMP). Turbo is in the F10 menu (T) |
| F9 | Back to the uf2loader menu |
| Ctrl+F9 | Restart the C64 |
| Esc | RUN/STOP |
| End | RESTORE |
| Caps | Shift lock |
| Ctrl | CTRL (Ctrl+key works, e.g. Ctrl+1 to 8 for colours) |
| Alt | C= (Commodore key) |
| Alt+I (Ins) | INST (insert a space) |
| Shift+letter | Capital letter, or the PETSCII graphic in upper case mode |
| \ ^ _ ~ | £, ↑, ←, π |

The full list is in F10 > K.

## Building

You need Pico SDK 2.2.0 or later, cloned with its submodules (BTstack, cyw43, lwIP):

```
git clone -b 2.2.0 --recurse-submodules https://github.com/raspberrypi/pico-sdk.git
```

```
cd MCUME_pico2
mkdir build && cd build
cmake -DPICO_SDK_PATH=/path/to/pico-sdk ..
make -j
```

The build produces `pico64.uf2`.
