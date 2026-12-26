// switch_pad_scroll.c - step through menus with a trackpad (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pad_scroll.h"
#include "core/buttons.h"

// Chosen with a real finger (see tests/pad_recording.h). The pad is 65536 units wide.
// A finger that only comes down or rests moves up to 1900.
#define FIRST_STEP     6500
#define SURE_STEP     10000   // when it is not clear at FIRST_STEP which way the finger goes
#define NEXT_STEP     14000   // so a swipe across the pad makes 5 steps, across half of it 2
#define TURN_STEP     18000   // to the other axis in the same touch
#define JUMP_DISTANCE 16384   // nobody is that fast: lifted and put down again

// A menu runs at 60 frames per second and has to see the press and the pause.
#define PRESS_US      32000
#define PAUSE_US      32000
#define MOST_WAITING      3   // not long after the finger has stopped

#define ANY_DIRECTION (JP_BUTTON_DU | JP_BUTTON_DD | JP_BUTTON_DL | JP_BUTTON_DR)
#define CLICK_BUTTON  JP_BUTTON_B2  // A on a Switch

enum { NO_AXIS, HORIZONTAL, VERTICAL };

static int32_t size(int32_t v)
{
    return v < 0 ? -v : v;
}

static void add_step(switch_pad_scroll_t* p, uint32_t direction)
{
    if (p->direction != direction) p->waiting = 0;  // turned round: forget the old way
    p->direction = direction;
    if (p->waiting < MOST_WAITING) p->waiting++;
}

// How long the step is that the finger has made, 0 = none yet. Chooses the axis.
static int32_t step_made(switch_pad_scroll_t* p, int32_t dx, int32_t dy)
{
    if (p->axis == NO_AXIS) {
        int32_t most = dx > dy ? dx : dy, least = dx > dy ? dy : dx;
        bool clear = 2 * most >= 3 * least;
        if (most < (clear ? FIRST_STEP : SURE_STEP)) return 0;
        p->axis = dx >= dy ? HORIZONTAL : VERTICAL;
        return FIRST_STEP;
    }
    int32_t along = p->axis == HORIZONTAL ? dx : dy, across = p->axis == HORIZONTAL ? dy : dx;
    if (along >= NEXT_STEP) return NEXT_STEP;
    if (across < TURN_STEP || across < 2 * along) return 0;
    p->axis = p->axis == HORIZONTAL ? VERTICAL : HORIZONTAL;
    return TURN_STEP;
}

void switch_pad_scroll_touch(switch_pad_scroll_t* p, bool touching, bool clicked, uint16_t x, uint16_t y)
{
    bool landed = touching && (!p->touching || size(x - p->x) > JUMP_DISTANCE || size(y - p->y) > JUMP_DISTANCE);
    bool pressing = clicked || p->clicked;  // the finger rolls while it presses and lets go
    p->touching = touching;
    p->clicked = clicked;
    p->x = x;
    p->y = y;
    if (landed) p->waiting = 0;  // a new touch stops what is still running
    if (!touching || landed || pressing) {
        p->axis = NO_AXIS;
        p->from_x = x;
        p->from_y = y;
        return;
    }

    int32_t dx = x - p->from_x, dy = y - p->from_y;
    int32_t step = step_made(p, size(dx), size(dy));
    if (!step) return;
    if (p->axis == HORIZONTAL) {
        add_step(p, dx > 0 ? JP_BUTTON_DR : JP_BUTTON_DL);
        p->from_x = (uint16_t)(p->from_x + (dx > 0 ? step : -step));
        p->from_y = y;
    } else {
        add_step(p, dy > 0 ? JP_BUTTON_DD : JP_BUTTON_DU);
        p->from_x = x;
        p->from_y = (uint16_t)(p->from_y + (dy > 0 ? step : -step));
    }
}

uint32_t switch_pad_scroll_apply(switch_pad_scroll_t* p, uint32_t now_us, uint32_t buttons)
{
    if (p->clicked) buttons |= CLICK_BUTTON;
    if (p->clicked || (buttons & ANY_DIRECTION)) {
        p->waiting = 0;
        p->pressed = 0;
        p->since_us = now_us;
        return buttons;
    }

    uint32_t passed = now_us - p->since_us;
    if (p->pressed && passed >= PRESS_US) {
        p->pressed = 0;
        p->since_us = now_us;
    } else if (!p->pressed && p->waiting && passed >= PAUSE_US) {
        p->waiting--;
        p->pressed = p->direction;
        p->since_us = now_us;
    }
    return buttons | p->pressed;
}
