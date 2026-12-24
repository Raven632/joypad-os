// switch_combo.h - the buttons that switch between Pro Controller and mouse
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_combo.c.
//
// Hold any back button, then press the button the console knows as Capture. The host
// never sees the back buttons, and the press of Capture is kept from it as well.

#ifndef SWITCH_COMBO_H
#define SWITCH_COMBO_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool down;    // Capture
    bool hidden;  // this press of it belongs to the combination
} switch_combo_t;

// The button may still be down from the switch that has led here.
void switch_combo_init(switch_combo_t* c);

// Every input event. Returns true once per combination.
bool switch_combo_update(switch_combo_t* c, uint32_t buttons);

// The buttons for the host
uint32_t switch_combo_filter(const switch_combo_t* c, uint32_t buttons);

#endif // SWITCH_COMBO_H
