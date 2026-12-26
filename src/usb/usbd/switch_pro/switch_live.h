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
#include "switch_pose.h"
#include <string.h>

#define SWITCH_LIVE_TOUCHED 1
#define SWITCH_LIVE_CLICKED 2

typedef struct {
    uint32_t pressed;      // JP_BUTTON_... on the controller
    uint8_t  sticks[4];    // left x, y, right x, y: 128 = center, Y grows downwards
    uint8_t  triggers[2];
    struct { uint8_t state, x, y; } pads[2];  // SWITCH_LIVE_..., 0 = left / top
    switch_pose_t pose;    // how it is held
    uint32_t sent;         // JP_BUTTON_... for the console
    uint8_t  sent_sticks[4];
    bool     mouse;        // a finger moves the mouse of the right Joy-Con 2
} switch_live_t;

#define SWITCH_LIVE_LEN 33  // in a report

static inline void switch_live_init(switch_live_t* l)
{
    memset(l, 0, sizeof(*l));
    memset(l->sticks, 128, sizeof(l->sticks));
    memset(l->sent_sticks, 128, sizeof(l->sent_sticks));
}

// Every input event. buttons: as the output mode got them. sc2: from a Steam Controller, whose
// motion axes are its own; the others use those of a DualShock 4, Y up and Z to the player
static inline void switch_live_event(switch_live_t* l, const input_event_t* event, uint32_t buttons, bool sc2, uint32_t now_us)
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
    if (!event->has_motion) {
        l->pose.known = false;
        return;
    }
    const int16_t *a = event->accel, *g = event->gyro;
    const int16_t accel[3] = { a[0], sc2 ? a[1] : (int16_t)~a[2], sc2 ? a[2] : a[1] };  // ~ is -v without an overflow, off by 1
    const int16_t gyro[3] = { g[0], sc2 ? g[1] : (int16_t)~g[2], sc2 ? g[2] : g[1] };
    switch_pose_add(&l->pose, accel, gyro, event->accel_range, event->gyro_range, now_us);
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
    for (int i = 0; i < 4; i++) {  // the pose as x, y, z, w, 32767 is 1. All zero: not known
        float part = l->pose.known ? l->pose.q[i] * 32767.0f : 0;
        int16_t v = (int16_t)(part > 32767 ? 32767 : part < -32767 ? -32767 : part);
        out[24 + 2 * i] = (uint8_t)v;
        out[25 + 2 * i] = (uint8_t)(v >> 8);
    }
    out[32] = l->mouse;
}

#endif // SWITCH_LIVE_H
