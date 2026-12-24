// switch_pad_scroll.c - step through menus with a trackpad (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pad_scroll.h"
#include "core/buttons.h"

// Chosen by hand, to be tuned on a console. The pad is 65536 units wide. A finger
// that only comes down or rests moves up to 1900 (see tests/pad_recording.h).
#define FIRST_STEP     5000
#define NEXT_STEP      8000   // so a swipe across the pad makes 8 steps
#define JUMP_DISTANCE 16384   // nobody is that fast: lifted and put down again

// A menu runs at 60 frames per second and has to see the press and the pause.
#define PRESS_US      32000
#define PAUSE_US      32000
#define MOST_WAITING      8   // half a second

#define ANY_DIRECTION (JP_BUTTON_DU | JP_BUTTON_DD | JP_BUTTON_DL | JP_BUTTON_DR)
#define CLICK_BUTTON  JP_BUTTON_B2  // A on a Switch

static int32_t size(int32_t v)
{
    return v < 0 ? -v : v;
}

static void add_step(switch_pad_scroll_t* p, uint32_t direction)
{
    if (p->direction != direction) p->waiting = 0;  // turned round: forget the old way
    p->direction = direction;
    if (p->waiting < MOST_WAITING) p->waiting++;
    p->stepped = true;
}

void switch_pad_scroll_touch(switch_pad_scroll_t* p, bool touching, bool clicked, uint16_t x, uint16_t y)
{
    int32_t dx = x - p->from_x, dy = y - p->from_y;
    bool landed = touching && (!p->touching || size(dx) > JUMP_DISTANCE || size(dy) > JUMP_DISTANCE);
    bool pressing = clicked || p->clicked;  // the finger rolls while it presses and lets go
    p->touching = touching;
    p->clicked = clicked;
    if (landed) p->waiting = 0;  // a new touch stops what is still running
    if (!touching || landed || pressing) {
        p->stepped = false;
        p->from_x = x;
        p->from_y = y;
        return;
    }

    int32_t step = p->stepped ? NEXT_STEP : FIRST_STEP;
    if (size(dx) < step && size(dy) < step) return;
    if (size(dx) >= size(dy)) {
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
