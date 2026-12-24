// switch_pad_mouse.c - move a mouse cursor with a trackpad (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pad_mouse.h"

// The pad is 65536 units wide. Chosen by hand, to be tuned on a console.
#define UNITS_PER_STEP    16   // across the pad: 4096 steps
#define JUMP_DISTANCE  16384   // nobody is that fast: lifted and put down again

// A finger that rests trembles and drifts, in a recording of a real one by up to 750
// units in CHECK_US, while a slow movement makes 3000. See tests/pad_recording.h.
#define CHECK_US      200000
#define START_DISTANCE   900   // farther in that time: it moves
#define STOP_DISTANCE    400   // less in that time: it rests again
// It rolls up to 1900 units while it comes down, and pressing shakes it.
#define CALM_US       150000   // after coming down, pressing and letting go ...
#define CALM_DISTANCE   2500   // ... only a clear movement counts
#define PRESS_DISTANCE  3000   // while pressed: this far is dragging

#define IN_USE_US   10000000

static int32_t size(int32_t v)
{
    return v < 0 ? -v : v;
}

static bool farther(const switch_pad_mouse_t* p, uint16_t x, uint16_t y, int32_t distance)
{
    int32_t dx = x - p->anchor_x, dy = y - p->anchor_y;
    if (size(dx) > distance || size(dy) > distance) return true;
    return dx * dx + dy * dy > distance * distance;
}

static void look_from(switch_pad_mouse_t* p, uint32_t now_us, uint16_t x, uint16_t y)
{
    p->anchor_x = x;
    p->anchor_y = y;
    p->checked_us = now_us;
}

void switch_pad_mouse_touch(switch_pad_mouse_t* p, uint32_t now_us, bool touching, bool clicked,
                            uint16_t x, uint16_t y)
{
    int32_t dx = x - p->x, dy = y - p->y;
    bool landed = touching && (!p->touching || size(dx) > JUMP_DISTANCE || size(dy) > JUMP_DISTANCE);
    bool turned = clicked != p->clicked;
    p->touching = touching;
    p->clicked = clicked;
    p->x = x;
    p->y = y;
    if (touching || clicked) {
        p->in_use = true;
        p->used_us = now_us;
    }
    if (!touching) return;

    // Pressing while the cursor moves is dragging or just quick: the way goes on.
    if (landed || (turned && !p->moving)) {
        p->moving = false;
        look_from(p, now_us, x, y);
        p->calming = true;
        p->calm_until_us = now_us + CALM_US;
        return;
    }
    if (p->calming && (int32_t)(now_us - p->calm_until_us) >= 0) {
        p->calming = false;
        if (!clicked) look_from(p, now_us, x, y);  // forget the rolling
    }
    bool check = now_us - p->checked_us >= CHECK_US;
    if (!p->moving) {
        int32_t distance = clicked ? PRESS_DISTANCE : p->calming ? CALM_DISTANCE : START_DISTANCE;
        if (!farther(p, x, y, distance)) {
            if (check && !clicked) look_from(p, now_us, x, y);
            return;
        }
        p->moving = true;
        p->calming = false;
        look_from(p, now_us, x, y);
        check = false;
    }
    p->way_x += dx;
    p->way_y += dy;
    if (check) {
        if (!farther(p, x, y, STOP_DISTANCE)) p->moving = false;
        look_from(p, now_us, x, y);
    }
}

static int16_t take(int32_t* way)
{
    int32_t steps = *way / UNITS_PER_STEP;  // the rest stays for the next report
    if (steps > INT16_MAX) steps = INT16_MAX;
    if (steps < -INT16_MAX) steps = -INT16_MAX;
    *way -= steps * UNITS_PER_STEP;
    return (int16_t)steps;
}

bool switch_pad_mouse_take(switch_pad_mouse_t* p, uint32_t now_us, int16_t* dx, int16_t* dy)
{
    *dx = take(&p->way_x);
    *dy = take(&p->way_y);
    if (p->in_use && now_us - p->used_us >= IN_USE_US) p->in_use = false;
    return p->in_use;
}
