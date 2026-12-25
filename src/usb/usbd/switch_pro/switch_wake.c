// switch_wake.c - when and how to wake a sleeping console (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_wake.h"
#include <string.h>

#define SHORT_PRESS_MS  1000  // a Steam Controller switches off after a longer one
#define RESUME_WAIT_MS  5000  // a PC needs seconds to come back
#define OFF_BUS_MS       250

enum { IDLE, RESUME_SENT, OFF_BUS };

void switch_wake_init(switch_wake_t* w, uint8_t controllers_on)
{
    memset(w, 0, sizeof(*w));
    w->controllers_on = controllers_on;
}

switch_wake_action_t switch_wake_update(switch_wake_t* w, bool host_active, bool home_down,
                                        uint8_t controllers_on, uint32_t now_ms)
{
    bool switched_on = controllers_on != w->controllers_on;
    w->controllers_on = controllers_on;

    bool short_press = false;
    if (home_down && !w->home_down) {
        w->home_since_ms = now_ms;
        w->press_counts = !host_active;
    } else if (!home_down && w->home_down) {
        short_press = w->press_counts && now_ms - w->home_since_ms < SHORT_PRESS_MS;
    }
    w->home_down = home_down;

    // Leaving the bus looks like a reset, so come back whatever the host does.
    if (w->step == OFF_BUS) {
        if (now_ms - w->step_ms < OFF_BUS_MS) return SWITCH_WAKE_NOTHING;
        w->step = IDLE;
        return SWITCH_WAKE_CONNECT;
    }

    if (host_active) {
        w->host_seen = true;
        w->step = IDLE;
        return SWITCH_WAKE_NOTHING;
    }
    if (!w->host_seen) return SWITCH_WAKE_NOTHING;

    if (w->step == RESUME_SENT) {
        if (now_ms - w->step_ms < RESUME_WAIT_MS) return SWITCH_WAKE_NOTHING;
        w->step = OFF_BUS;
        w->step_ms = now_ms;
        return SWITCH_WAKE_DISCONNECT;
    }

    if (!switched_on && !short_press) return SWITCH_WAKE_NOTHING;
    w->step = RESUME_SENT;
    w->step_ms = now_ms;
    return SWITCH_WAKE_RESUME;
}

void switch_wake_home_taken(switch_wake_t* w)
{
    w->press_counts = false;
}

void switch_wake_refused(switch_wake_t* w, uint32_t now_ms)
{
    if (w->step == RESUME_SENT) w->step_ms = now_ms - RESUME_WAIT_MS;
}
