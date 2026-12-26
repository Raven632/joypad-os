// switch_back.h - what the four back buttons do
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_back.c.
//
// The host knows no back buttons, so each one repeats an ordinary button, or puts the gyroscope
// straight (switch_center.h). Which one, and what
// is switched off, is chosen on a PC (switch_setup.h) and only read from the settings here.
//
// There is one combination: L4 is held, then the button the console knows as Capture, and both
// for a whole second. That changes the mode. The host sees neither of them. The order matters: a
// DualShock 4 reports a click of its touchpad as Capture and L4 at once, and that is only
// Capture here.

#ifndef SWITCH_BACK_H
#define SWITCH_BACK_H

#include <stdbool.h>
#include <stdint.h>

#define SWITCH_BACK_COUNT 4          // L4, R4, L5, R5
#define SWITCH_BACK_STORED_LEN 3     // in the settings, the lowest bit first:
                                     // 4 x 5 bits: number of the JP_BUTTON bit + 1, 0 = none,
                                     // SWITCH_BACK_CENTER
                                     // 4 bits: SWITCH_OFF_...
#define SWITCH_BACK_CENTER 19        // no button of the console
#define SWITCH_OFF_GYRO   1
#define SWITCH_OFF_RUMBLE 2
#define SWITCH_OFF_MOUSE  4          // the right trackpad

#define SWITCH_BACK_HOLD_MS 1000     // nobody does that by accident

typedef struct {
    uint8_t  job[SWITCH_BACK_COUNT];
    uint8_t  off;
    bool     holding;   // the combination, since since_ms
    uint32_t since_ms;
    uint32_t before;    // buttons at the last update
    uint32_t hidden;    // from the host, each until it is let go
} switch_back_t;

// stored may be NULL. Buttons may still be down from the change that has led here.
void switch_back_init(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN]);

// Other settings while it is in use
void switch_back_load(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN]);

// Every input event, and regularly in between with the same buttons. True once: change the mode.
bool switch_back_update(switch_back_t* b, uint32_t buttons, uint32_t now_ms);

// The controller has gone: what was begun with it does not count.
void switch_back_cancel(switch_back_t* b);

// The buttons for the host, after switch_back_update()
uint32_t switch_back_apply(const switch_back_t* b, uint32_t buttons);

// Whether one with SWITCH_BACK_CENTER is held, after switch_back_update()
bool switch_back_center(const switch_back_t* b, uint32_t buttons);

#endif // SWITCH_BACK_H
