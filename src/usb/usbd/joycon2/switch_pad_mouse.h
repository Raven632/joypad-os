// switch_pad_mouse.h - move a mouse cursor with a trackpad
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_pad_mouse.c.

#ifndef SWITCH_PAD_MOUSE_H
#define SWITCH_PAD_MOUSE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     touching;
    bool     clicked;
    bool     moving;             // the finger moves on purpose
    bool     in_use;             // see switch_pad_mouse_take()
    uint16_t x, y;               // last position
    uint16_t anchor_x, anchor_y; // where the finger was at checked_us
    uint32_t calm_until_us;      // it still rolls: it has just come down, pressed or let go
    bool     calming;
    uint32_t checked_us;
    uint32_t used_us;
    int32_t  way_x, way_y;       // not taken yet, in units of the pad
} switch_pad_mouse_t;

// Every input event: where the finger is now, 0..65535 per axis, 0 = left / top,
// and whether the pad itself is pressed.
void switch_pad_mouse_touch(switch_pad_mouse_t* p, uint32_t now_us, bool touching, bool clicked,
                            uint16_t x, uint16_t y);

// Once per report: the way since the last call in steps of a mouse, right and down
// positive. Returns true while the pad is in use, also between two swipes: a mouse is
// not lifted that often either.
bool switch_pad_mouse_take(switch_pad_mouse_t* p, uint32_t now_us, int16_t* dx, int16_t* dy);

#endif // SWITCH_PAD_MOUSE_H
