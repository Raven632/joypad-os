// switch_hd_rumble.h - vibration data a Switch sends to a Pro Controller
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_hd_rumble.c.
//
// Each side of the controller gets 4 bytes: a little-endian 32-bit word whose
// top two bits tell how the rest is packed. A word carries up to three steps, and
// each step changes the strength of a low and a high frequency band. Some
// commands are relative, so every side needs its own state.
//
// The layout was checked against two independent descriptions (MissionControl
// and OpenPuck, no code taken). Reading fixed bytes as the strength, which is
// enough for what SDL sends, gives random pulses for games that use the packed
// forms. The scale is SDL's: its strongest value, code 100, is full strength.

#ifndef SWITCH_HD_RUMBLE_H
#define SWITCH_HD_RUMBLE_H

#include <stdbool.h>
#include <stdint.h>

// Strength of both bands in 1/32 of a factor of two: 0 = maximum, -256 = off.
typedef struct {
    int16_t low;
    int16_t high;
} switch_hd_rumble_t;

void switch_hd_rumble_reset(switch_hd_rumble_t* s);

// Applies one word and returns the motor strength, 0..255. When a word has
// several steps, the strongest one counts, so that short pulses are not lost.
uint8_t switch_hd_rumble_decode(switch_hd_rumble_t* s, const uint8_t data[4]);

#endif // SWITCH_HD_RUMBLE_H
