// switch_pad_scroll.h - step through menus with a trackpad
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_pad_scroll.c.
//
// The way of the finger becomes single presses of the D-pad, so every menu
// understands it. A thumb moves in arcs and seldom quite straight, so a touch
// keeps the axis it has begun with until the finger clearly turns off.
// Pressing the pad itself is A.

#ifndef SWITCH_PAD_SCROLL_H
#define SWITCH_PAD_SCROLL_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     touching;
    bool     clicked;
    uint8_t  axis;               // of the steps of this touch: 0 = none yet, 1 = left and right, 2 = up and down
    uint16_t x, y;               // last position
    uint16_t from_x, from_y;     // the next step is measured from here
    uint32_t direction;          // JP_BUTTON_D* of the steps that wait
    uint8_t  waiting;            // how many
    uint32_t pressed;            // JP_BUTTON_D* pressed now, or 0
    uint32_t since_us;           // when that changed
} switch_pad_scroll_t;

// Every input event: where the finger is now, 0..65535 per axis, 0 = left / top.
void switch_pad_scroll_touch(switch_pad_scroll_t* p, bool touching, bool clicked, uint16_t x, uint16_t y);

// Once per report to the host. Returns the buttons (JP_BUTTON_*) with those of the
// pad added. The real D-pad always wins.
uint32_t switch_pad_scroll_apply(switch_pad_scroll_t* p, uint32_t now_us, uint32_t buttons);

#endif // SWITCH_PAD_SCROLL_H
