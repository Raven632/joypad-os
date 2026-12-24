// switch_back.h - what the four back buttons do
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_back.c.
//
// The host knows no back buttons, so each one repeats an ordinary button that the player
// chooses on the controller. Everything starts with holding a back button and pressing the
// button the console knows as Capture:
//   let go of Capture    change between Pro Controller and mouse
//   keep holding it      one buzz: the next button pressed is what the back button will do.
//                        Two buzzes confirm it. Pressing the back button itself takes its
//                        job away again (one long buzz). Without a press nothing changes.
// The host sees none of these presses.

#ifndef SWITCH_BACK_H
#define SWITCH_BACK_H

#include <stdbool.h>
#include <stdint.h>

#define SWITCH_BACK_COUNT 4          // L4, R4, L5, R5
#define SWITCH_BACK_STORED_LEN 3     // in the settings
#define SWITCH_BACK_HOLD_MS 1000
#define SWITCH_BACK_CHOOSE_MS 10000  // then the choice is given up

typedef enum { SWITCH_BACK_NOTHING, SWITCH_BACK_SWAP, SWITCH_BACK_CHANGED } switch_back_event_t;
typedef enum { SWITCH_BACK_IDLE, SWITCH_BACK_HOLDING, SWITCH_BACK_CHOOSING } switch_back_state_t;
typedef enum { SWITCH_BACK_SILENT, SWITCH_BACK_BUZZ_ONCE, SWITCH_BACK_BUZZ_TWICE, SWITCH_BACK_BUZZ_LONG } switch_back_buzz_t;

typedef struct {
    uint8_t job[SWITCH_BACK_COUNT];  // number of the JP_BUTTON bit + 1, 0 = none
    switch_back_state_t state;
    uint32_t state_ms;
    uint32_t held;    // the back buttons that began the combination
    uint32_t before;  // buttons at the last update
    uint32_t hidden;  // from the host, each until it is let go
    switch_back_buzz_t buzz;
    uint32_t buzz_ms;
} switch_back_t;

// stored may be NULL. Back buttons may still be down from the change that has led here.
void switch_back_init(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN]);

// Every input event, and regularly in between with the same buttons.
switch_back_event_t switch_back_update(switch_back_t* b, uint32_t buttons, uint32_t now_ms);

// The buttons for the host, after switch_back_update()
uint32_t switch_back_apply(const switch_back_t* b, uint32_t buttons);

// Whether the controller should vibrate now
bool switch_back_buzzing(const switch_back_t* b, uint32_t now_ms);

void switch_back_store(const switch_back_t* b, uint8_t stored[SWITCH_BACK_STORED_LEN]);

#endif // SWITCH_BACK_H
