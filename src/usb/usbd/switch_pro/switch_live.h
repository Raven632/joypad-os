// switch_live.h - what is pressed now, for the page with the settings
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_setup.c.
//
// Two sides: what a person does on the controller, and what the console gets out of it, with
// the back buttons, the trackpads and the combinations already worked in.

#ifndef SWITCH_LIVE_H
#define SWITCH_LIVE_H

#include "core/input_event.h"
#include <string.h>

#define SWITCH_LIVE_TOUCHED 1
#define SWITCH_LIVE_CLICKED 2

typedef struct {
    uint32_t pressed;      // JP_BUTTON_... on the controller
    uint8_t  sticks[4];    // left x, y, right x, y: 128 = center, Y grows downwards
    uint8_t  triggers[2];
    struct { uint8_t state, x, y; } pads[2];  // SWITCH_LIVE_..., 0 = left / top
    int8_t   leaning;      // acceleration to the right side, 64 = 1 g: the left grip is right below
    uint32_t sent;         // JP_BUTTON_... for the console
    uint8_t  sent_sticks[4];
    bool     mouse;        // a finger moves the mouse of the right Joy-Con 2
} switch_live_t;

#define SWITCH_LIVE_LEN 26  // in a report

static inline void switch_live_init(switch_live_t* l)
{
    memset(l, 0, sizeof(*l));
    memset(l->sticks, 128, sizeof(l->sticks));
    memset(l->sent_sticks, 128, sizeof(l->sent_sticks));
}

// Every input event. buttons: as the output mode got them
static inline void switch_live_event(switch_live_t* l, const input_event_t* event, uint32_t buttons)
{
    if (event->type == INPUT_TYPE_NONE) {  // the controller has gone
        switch_live_init(l);
        return;
    }
    l->pressed = buttons;
    memcpy(l->sticks, &event->analog[ANALOG_LX], sizeof(l->sticks));
    memcpy(l->triggers, &event->analog[ANALOG_L2], sizeof(l->triggers));
    for (int i = 0; i < 2; i++) {
        bool on = event->has_touch && event->touch[i].active;
        l->pads[i].state = on ? (uint8_t)(SWITCH_LIVE_TOUCHED | (event->touch[i].clicked ? SWITCH_LIVE_CLICKED : 0)) : 0;
        l->pads[i].x = on ? (uint8_t)(event->touch[i].x >> 8) : 0;
        l->pads[i].y = on ? (uint8_t)(event->touch[i].y >> 8) : 0;
    }
    int32_t leaning = event->has_motion ? (int32_t)event->accel[0] * event->accel_range / 1000 / 512 : 0;
    l->leaning = (int8_t)(leaning > 127 ? 127 : leaning < -127 ? -127 : leaning);
}

static inline void switch_live_put(const switch_live_t* l, uint8_t out[SWITCH_LIVE_LEN])
{
    for (int i = 0; i < 4; i++) {
        out[i] = (uint8_t)(l->pressed >> 8 * i);
        out[4 + i] = (uint8_t)(l->sent >> 8 * i);
        out[8 + i] = l->sticks[i];
        out[12 + i] = l->sent_sticks[i];
    }
    out[16] = l->triggers[0];
    out[17] = l->triggers[1];
    for (int i = 0; i < 2; i++) {
        out[18 + 3 * i] = l->pads[i].state;
        out[19 + 3 * i] = l->pads[i].x;
        out[20 + 3 * i] = l->pads[i].y;
    }
    out[24] = (uint8_t)l->leaning;
    out[25] = l->mouse;
}

#endif // SWITCH_LIVE_H
