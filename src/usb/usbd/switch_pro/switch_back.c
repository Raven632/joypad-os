// switch_back.c - what the four back buttons do (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_back.h"
#include "core/buttons.h"
#include <string.h>

#define CAPTURE JP_BUTTON_A2
#define JOB_COUNT 18  // JP_BUTTON_B1 to JP_BUTTON_A2: all that the console has
#define JOB_MASK ((1u << JOB_COUNT) - 1)
#define JOB_BITS 5
#define OFF_SHIFT (SWITCH_BACK_COUNT * JOB_BITS)  // four bits are left there, the last one is always 0
#define OFF_MASK (SWITCH_OFF_GYRO | SWITCH_OFF_RUMBLE | SWITCH_OFF_MOUSE)
#define BUZZ_MAX_MS 700

static const uint32_t back[SWITCH_BACK_COUNT] = { JP_BUTTON_L4, JP_BUTTON_R4, JP_BUTTON_L5, JP_BUTTON_R5 };
#define BACK_MASK (JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5)

void switch_back_init(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN])
{
    memset(b, 0, sizeof(*b));
    b->hidden = b->before = BACK_MASK | CAPTURE;
    if (!stored) return;
    uint32_t packed = stored[0] | (uint32_t)stored[1] << 8 | (uint32_t)stored[2] << 16;
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        uint8_t job = (packed >> (i * JOB_BITS)) & ((1u << JOB_BITS) - 1);
        if (job <= JOB_COUNT) b->job[i] = job;
    }
    uint32_t off = packed >> OFF_SHIFT;
    if (off <= OFF_MASK) b->off = (uint8_t)off;
}

void switch_back_store(const switch_back_t* b, uint8_t stored[SWITCH_BACK_STORED_LEN])
{
    uint32_t packed = (uint32_t)b->off << OFF_SHIFT;
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) packed |= (uint32_t)b->job[i] << (i * JOB_BITS);
    for (int i = 0; i < SWITCH_BACK_STORED_LEN; i++) stored[i] = (uint8_t)(packed >> (8 * i));
}

static void enter(switch_back_t* b, switch_back_state_t state, uint32_t now_ms)
{
    b->state = state;
    b->state_ms = now_ms;
}

static void start_buzz(switch_back_t* b, switch_back_buzz_t buzz, uint32_t now_ms)
{
    b->buzz = buzz;
    b->buzz_ms = now_ms;
}

static switch_back_event_t choose(switch_back_t* b, uint32_t pressed, uint32_t now_ms)
{
    uint8_t job = 0;
    if (pressed & JOB_MASK) {
        while (!(pressed & (1u << job))) job++;
        job++;
    } else if (!(pressed & b->held)) {
        return SWITCH_BACK_NOTHING;
    }
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        if (b->held == back[i]) b->job[i] = job;
    }
    start_buzz(b, job ? SWITCH_BACK_BUZZ_TWICE : SWITCH_BACK_BUZZ_LONG, now_ms);
    return SWITCH_BACK_CHANGED;
}

switch_back_event_t switch_back_update(switch_back_t* b, uint32_t buttons, uint32_t now_ms)
{
    uint32_t pressed = buttons & ~b->before;
    uint32_t held = buttons & b->before & BACK_MASK;
    uint32_t since = now_ms - b->state_ms;
    switch_back_event_t event = SWITCH_BACK_NOTHING;
    b->before = buttons;
    b->hidden &= buttons;
    if (now_ms - b->buzz_ms >= BUZZ_MAX_MS) b->buzz = SWITCH_BACK_SILENT;

    switch (b->state) {
        case SWITCH_BACK_IDLE:
            if (!(pressed & CAPTURE) || !held) break;
            b->held = held;
            b->hidden |= held | CAPTURE;
            enter(b, SWITCH_BACK_HOLDING, now_ms);
            break;
        case SWITCH_BACK_HOLDING:
            if (!(buttons & CAPTURE)) {
                if (since < SWITCH_BACK_HOLD_MS) event = SWITCH_BACK_SWAP;
                enter(b, SWITCH_BACK_IDLE, now_ms);
            } else if (since >= SWITCH_BACK_HOLD_MS && !(b->held & (b->held - 1))) {  // only one
                start_buzz(b, SWITCH_BACK_BUZZ_ONCE, now_ms);
                enter(b, SWITCH_BACK_CHOOSING, now_ms);
            }
            break;
        case SWITCH_BACK_CHOOSING:
            event = choose(b, pressed, now_ms);
            if (event == SWITCH_BACK_NOTHING && since < SWITCH_BACK_CHOOSE_MS) break;
            b->hidden = buttons;
            enter(b, SWITCH_BACK_IDLE, now_ms);
            break;
    }
    return event;
}

void switch_back_cancel(switch_back_t* b)
{
    b->state = SWITCH_BACK_IDLE;
}

bool switch_back_toggle(switch_back_t* b, uint32_t now_ms)
{
    static const uint8_t what[SWITCH_BACK_COUNT] = { 0, SWITCH_OFF_GYRO, SWITCH_OFF_RUMBLE, SWITCH_OFF_MOUSE };
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        if (b->held != back[i] || !what[i]) continue;
        b->off ^= what[i];
        start_buzz(b, b->off & what[i] ? SWITCH_BACK_BUZZ_ONCE : SWITCH_BACK_BUZZ_TWICE, now_ms);
        return true;
    }
    return false;
}

bool switch_back_is_mode(const switch_back_t* b)
{
    return b->held == JP_BUTTON_L4;
}

uint32_t switch_back_apply(const switch_back_t* b, uint32_t buttons)
{
    if (b->state == SWITCH_BACK_CHOOSING) return 0;
    buttons &= ~b->hidden;
    uint32_t out = buttons & ~(uint32_t)BACK_MASK;
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        if ((buttons & back[i]) && b->job[i]) out |= 1u << (b->job[i] - 1);
    }
    return out;
}

bool switch_back_buzzing(const switch_back_t* b, uint32_t now_ms)
{
    uint32_t since = now_ms - b->buzz_ms;
    switch (b->buzz) {
        case SWITCH_BACK_BUZZ_ONCE:  return since < 150;
        case SWITCH_BACK_BUZZ_TWICE: return since < 120 || (since >= 280 && since < 400);
        case SWITCH_BACK_BUZZ_LONG:  return since < BUZZ_MAX_MS;
        default:                     return false;
    }
}
