# PicoC64

A Commodore 64 emulator for the ClockworkPi PicoCalc with a Raspberry Pi Pico 2 W,
built on MCUME and its C64 core. The PicoC64 sources are in `MCUME_pico2/pico64`
and build as the `pico64` target.

PicoC64 adds the following to the PicoCalc C64 port:
- keyboard, SD card and speed fixes
- virtual drives 8 and 9 for .d64 (1541) and .d81 (1581) images, with a drive light
- a true 1541 drive emulation for fastloaders
- the F10 menu, save states and screen scaling
- VICE snapshots (.vsf), cartridges (.crt), tapes (.t64), THEC64 .cjm files, NTSC mode and screenshots
- CPU speed settings and stereo audio
- an FTP server
- Bluetooth gamepads
- battery and power settings

## Credits

PicoC64 stands on the work of many people. Thank you all.

| Part | Author(s) | Licence | Used for |
|---|---|---|---|
| [MCUME](https://github.com/Jean-MarcHarvengt/MCUME) | Jean-Marc Harvengt | no licence file in the repository; see note 1 | emulator framework, Pico display/audio/SD layers, the `pico64` port |
| PicoCalc port of MCUME ([recursiveescapes/PicoCalc-MCUME](https://github.com/recursiveescapes/PicoCalc-MCUME)) | Johnathon Suker (recursiveescapes), Ken (whatskenmaking) | as MCUME | PicoCalc display, keyboard and build support for the C64 emulator |
| [Teensy64](https://github.com/FrankBoesing/Teensy64) C64 core | Frank Bösing; 6502 core by Mike Chambers | GPL v3 or later | CPU, VIC-II, CIA, PLA and SID glue (`cpu.cpp`, `vic.cpp`, `cia1/2.cpp`, `pla.cpp`, `patches.cpp`, ...) |
| [reSID](http://www.zimmers.net/anonftp/pub/cbm/crossplatform/emulators/resid/) | Dag Lem | GPL v2 or later | SID sound (`reSID/`) |
| reSID adaptation for Teensy | Frank Bösing | GPL v3 or later | `reSID.cpp`, `reSID.h` |
| [Frodo 4](https://github.com/cebix/frodo4) | Christian Bauer | GPL v2 or later | true 1541 drive: 6502, 6522 VIA and GCR code, ROM patches (`drive1541.cpp`, `d1541_emulline.h`, `d1541_via.h`); the cycle-exact 6526 CIA core (`cia1.cpp`, `cia1.h`) and the CPU interrupt timing rules |
| [The MOS 6567/6569 video controller (VIC-II) and its application in the Commodore 64](https://www.zimmers.net/cbmpics/cbm/c64/vic-ii.txt) | Christian Bauer | documentation | reference for the VIC-II timing in `vic.cpp`: sprite DMA, bad lines, and the PAL (6569) and NTSC (6567R8) line layouts |
| THEC64 .cjm format | Retro Games Ltd | documentation | the .cjm file format read by `cjm.cpp` (no code used) |
| [VICE](https://vice-emu.sourceforge.io/) | The VICE Team | GPL v2 or later | reference for the virtual drive's behaviour (status messages, directory format, block commands) in `vdrive.cpp`, the snapshot (.vsf) file and module layouts read by `vsf.cpp`, the cartridge (.crt) file format read by `cart.cpp` and the Simons' BASIC banking in `pla.cpp`, and the handling of wrong end addresses in .t64 files in `t64.cpp` |
| [simimod](https://github.com/geoffwolf98/simimod) | geoffwolf98 | 0BSD | deflate decoder for .zip support (`zipfile.cpp`), made streaming |
| [puff](https://github.com/madler/zlib/tree/develop/contrib/puff) | Mark Adler | zlib licence | the deflate decoder simimod's is altered from |
| [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) | Raspberry Pi Ltd | BSD 3-clause | hardware support |
| [BTstack](https://github.com/bluekitchen/btstack) | BlueKitchen GmbH | BlueKitchen licence (non-commercial), plus Raspberry Pi's licence for use on Pico W / Pico 2 W; see note 2 | Bluetooth Classic and LE HID; `btpad.cpp` follows its `hid_host_demo` and `hog_host_demo` examples |
| [cyw43-driver](https://github.com/georgerobotics/cyw43-driver) | George Robotics Pty Ltd | Raspberry Pi licence: for use only with Raspberry Pi silicon; see note 2 | Wi-Fi/Bluetooth chip driver |
| [lwIP](https://savannah.nongnu.org/projects/lwip/) | Swedish Institute of Computer Science, Adam Dunkels and contributors | BSD | TCP/IP for the FTP server |
| [FatFs](http://elm-chan.org/fsw/ff/) | ChaN | FatFs licence (BSD-style) | SD card file system |
| PicoCalc keyboard I2C protocol | ClockworkPi | see ClockworkPi's PicoCalc repository | keyboard, battery and backlight registers |
| [PicoCalc_FTP](https://github.com/TheKiwil/PicoCalc_FTP) | TheKiwil | see its repository | the `config_ftp.conf` file format (the FTP server code itself is new) |
| [uf2loader](https://github.com/pelrun/uf2loader) | pelrun | see its repository | not included; PicoC64 is built to be launched from it and can return to its menu |
| Commodore 64 and 1541 ROMs | Commodore Business Machines (rights now claimed by Cloanto) | copyrighted, **not included**, see note 3 | KERNAL, BASIC, character set and 1541 DOS: loaded from the SD card (`c64/roms/`) |

The PicoC64 additions are licensed GPL v3 or later, the same as the Teensy64 core they
extend. The new files are `vdrive.*`, `drive1541.*`, `btpad.*`, `ftpserver.*`, `radio.*`,
`savestate.*`, `zipfile.*`, `roms.*` (the SD card ROM loader), `vsf.*` (VICE snapshots), `cart.*`
(cartridges), `t64.*` (tapes), `cjm.*` (THEC64 .cjm files) and `picoc64_features.h` (build options), plus the changes elsewhere (e.g. the cartridge memory map in `pla.cpp` and the
screenshot writer in `pico64.cpp`). The Frodo-derived drive and CIA code is GPL v2 or
later, so it can be used under GPL v3. See `MCUME_pico2/pico64/COPYING`.

## Notes

1. **MCUME licence:** the MCUME repository has no licence file. Its C64 emulator
   is built on the GPL v3 Teensy64 core, so the C64 build as a whole is distributed under
   GPL v3. Jean-Marc Harvengt's README credits the original authors of each emulator.
2. **Bluetooth and Wi-Fi licences:** BTstack and the cyw43 driver are not GPL. They
   are free to use on Raspberry Pi Pico W / Pico 2 W hardware under Raspberry Pi's licences,
   and BTstack is otherwise for non-commercial use only. Binaries that combine them with
   GPL code are shared here for personal, non-commercial use on Pico 2 W hardware, as is
   usual for Pico W hobby projects. They are not for commercial distribution.
3. **ROMs:** the Commodore ROM images are copyrighted, so PicoC64 does not include
   them, in the source or in the release binaries. Users copy them from VICE or
   C64 Forever to `c64/roms/` on the SD card (see README.md).
