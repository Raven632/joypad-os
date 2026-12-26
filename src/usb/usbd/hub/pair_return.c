// pair_return.c - when the console has given the pair up: how to get back (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "pair_return.h"
#include <string.h>

#define CMD_POWER     0x06
#define SUB_SHUT_DOWN 0x02

#define AWAKE_MS   100   // without a frame the bus sleeps, or there is no host
#define ASKED_MS   500   // a console asks every 4 ms
#define LOST_MS    1500  // and it sets a new controller up faster than this
#define OFF_BUS_MS 250
#define AGAIN_MS   5000  // time for the console to set everything up

void pair_return_init(pair_return_t* r)
{
    memset(r, 0, sizeof(*r));
}

void pair_return_command(pair_return_t* r, uint8_t command, uint8_t sub)
{
    r->console = true;
    r->shut_down = command == CMD_POWER && sub == SUB_SHUT_DOWN;
}

static bool in_use(pair_return_t* r, const pair_return_now_t* now, uint32_t now_ms)
{
    bool used = false;
    for (int half = 0; half < PAIR_HALVES; half++) {
        if (now->tokens[half] != r->tokens[half]) r->asked_ms[half] = now_ms;
        r->tokens[half] = now->tokens[half];
        used |= now->ready[half] && now_ms - r->asked_ms[half] < ASKED_MS;
    }
    return used;
}

pair_return_action_t pair_return_update(pair_return_t* r, const pair_return_now_t* now, uint32_t now_ms)
{
    bool pressed = (now->buttons & ~r->buttons) != 0;
    r->buttons = now->buttons;
    if (now->frame != r->frame) r->frame_ms = now_ms;
    r->frame = now->frame;
    bool awake = now_ms - r->frame_ms < AWAKE_MS, used = in_use(r, now, now_ms);

    if (r->away) {
        r->used_ms = now_ms;
        if (now_ms - r->left_ms < OFF_BUS_MS) return PAIR_RETURN_NOTHING;
        r->away = false;
        return PAIR_RETURN_COME_BACK;
    }
    if (used || !awake || !r->console) r->used_ms = now_ms;
    r->lost = now_ms - r->used_ms >= LOST_MS;
    if (!r->lost || !pressed || r->shut_down) return PAIR_RETURN_NOTHING;
    if (r->left_before && now_ms - r->left_ms < AGAIN_MS) return PAIR_RETURN_NOTHING;
    r->lost = false;
    r->away = r->left_before = true;
    r->left_ms = now_ms;
    return PAIR_RETURN_LEAVE;
}
