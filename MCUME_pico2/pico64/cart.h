/*
 * cart.h - cartridges on the expansion port (PicoC64)
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * GNU General Public License v3 or later; see COPYING. Credits: PICOC64.md.
 */
#ifndef PICOC64_CART_H
#define PICOC64_CART_H
#include <stdint.h>

enum { CART_NONE = 0, CART_8K = 1, CART_16K = 2, CART_ULTIMAX = 3 };

extern uint8_t cart_mode;          // pla.cpp
extern uint8_t *cart_lo, *cart_hi; // pla.cpp: ROML, ROMH (8 KB each)
enum { CART_HW_PLAIN = 0, CART_HW_SIMONS = 1 };
extern uint8_t cart_hw;            // pla.cpp: banking hardware on the cartridge
extern uint8_t cart_boot;          // pla.cpp: cart_mode after a reset

enum { CART_OK = 0, CART_ERR_OPEN, CART_ERR_HEADER, CART_ERR_TYPE, CART_ERR_CHIP, CART_ERR_MODE };

bool cart_is_crt(const char *path);   // by content: "C64 CARTRIDGE" header
int cart_insert(const char *path);    // CART_OK: inserted and the C64 reset
void cart_eject(bool reset);          // back to no cartridge (and the 1541 ROM back in)
const char *cart_error(int e);
const char *cart_name(void);          // from the .CRT header, "" when none
int cart_type(void);                  // the .CRT hardware type of the last refused file

void pla_cart_changed(void);          // pla.cpp
void c64_HardReset(void);             // c64.cpp: RAM, chips and CPU, as at power on

#endif
