// radio.cpp - one-time CYW43 (Wi-Fi + Bluetooth chip) start-up for PicoC64, polled from core 0
//
// Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
// This program is free software: you can redistribute it and/or modify it under
// the terms of the GNU General Public License as published by the Free Software
// Foundation, either version 3 of the License, or (at your option) any later
// version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
// Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/cyw43_driver.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "radio.h"
#include "btpad.h"
#if PICOC64_WIFI
#include "ftpserver.h"
#endif

static int radio_state = 0;   // 0 off, 1 up, -1 failed

/* The CYW43 talks to the RP2350 through a PIO "SPI" whose sampling point is tuned for a
 * PIO clock of about 62-75 MHz (spi_gap01_sample0). The divider is fixed at build time, so
 * when the CPU clock changes the PIO clock changes with it, and at 150 MHz (37.5 MHz PIO) the
 * Bluetooth reports were misread although the link stayed up. Keep the PIO clock in range by
 * resetting the divider of the CYW43 state machine whenever the system clock changes. */
static uint32_t radio_div(void) {
    uint32_t div = (clock_get_hz(clk_sys) + 74999999u) / 75000000u;   // smallest divider giving <= 75 MHz
    return div < 2 ? 2 : div;
}

void radio_retime(void) {
    cyw43_set_pio_clkdiv_int_frac8(radio_div(), 0);       // used if the chip is started later
    if (radio_state != 1) return;
    uint32_t div = radio_div();
    PIO pios[3] = { pio0, pio1, pio2 };
    for (int p = 0; p < 3; p++) {
        for (uint sm = 0; sm < 4; sm++) {
            if (!pio_sm_is_claimed(pios[p], sm)) continue;
            uint32_t pc = pios[p]->sm[sm].pinctrl;
            uint base = (pc & PIO_SM0_PINCTRL_SIDESET_BASE_BITS) >> PIO_SM0_PINCTRL_SIDESET_BASE_LSB;
            uint cnt = (pc & PIO_SM0_PINCTRL_SIDESET_COUNT_BITS) >> PIO_SM0_PINCTRL_SIDESET_COUNT_LSB;
            if (cnt && base + pio_get_gpio_base(pios[p]) == CYW43_PIN_WL_CLOCK)
                pio_sm_set_clkdiv_int_frac8(pios[p], sm, div, 0);
        }
    }
}

bool radio_init(void) {
    if (radio_state == 0) {
        // Set the link divider for the current CPU clock BEFORE the chip starts: the Wi-Fi firmware
        // is loaded during cyw43_arch_init. With the build-time divider of 4, at 150 MHz that load
        // ran at 37.5 MHz, too slow for the SDK's sampling point, so Wi-Fi never worked at 150 MHz
        // (Bluetooth starts later, after the divider was corrected, so it was fine).
        cyw43_set_pio_clkdiv_int_frac8(radio_div(), 0);
        // Regulatory domain from country= in /config_ftp.conf (GitHub issue #2). Without it,
        // worldwide: channels 1-11 only, legal everywhere, but a router on channel 12 or 13
        // (allowed in the UK and Europe) is not found; the FTP screen then says to set country=.
#if PICOC64_WIFI
        uint32_t country = ftp_country_code();
#else
        uint32_t country = CYW43_COUNTRY_WORLDWIDE;     // Bluetooth only
#endif
        radio_state = (cyw43_arch_init_with_country(country) == 0) ? 1 : -1;
        radio_retime();
    }
    return radio_state == 1;
}
bool radio_up(void) { return radio_state == 1; }
// power the CYW43 down completely (only when Bluetooth was never started: BTstack stays bound to it)
void radio_off(void) {
    if (radio_state != 1) return;
    cyw43_arch_deinit();
    radio_state = 0;
}
void radio_poll(void) { if (radio_state == 1) { cyw43_arch_poll(); btpad_service(); } }
