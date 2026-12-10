// picoc64_features.h - optional parts of PicoC64, chosen at build time (GitHub issue #4)
//
//   cmake -DPICOC64_WIFI=OFF       leave out Wi-Fi and the FTP server (lwIP)
//   cmake -DPICOC64_BLUETOOTH=OFF  leave out Bluetooth pads (BTstack)
// With both off, the CYW43 radio chip is never started and its driver is not linked.
// The menu entries for a left-out part are hidden; the rest of PicoC64 is unchanged.
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
#ifndef PICOC64_FEATURES_H
#define PICOC64_FEATURES_H
#ifndef PICOC64_WIFI
#define PICOC64_WIFI 1
#endif
#ifndef PICOC64_BLUETOOTH
#define PICOC64_BLUETOOTH 1
#endif
#define PICOC64_RADIO (PICOC64_WIFI || PICOC64_BLUETOOTH)
#endif
