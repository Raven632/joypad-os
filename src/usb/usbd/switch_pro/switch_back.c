// switch_back.c - what the four back buttons do (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_back.h"
#include "core/buttons.h"
#include <string.h>

#define CAPTURE JP_BUTTON_A2
#define COMBINATION (JP_BUTTON_L4 | CAPTURE)
#define JOB_COUNT 18  // JP_BUTTON_B1 to JP_BUTTON_A2: all that the console has
#define JOB_BITS 5
#define OFF_SHIFT (SWITCH_BACK_COUNT * JOB_BITS)
#define OFF_MASK (SWITCH_OFF_GYRO | SWITCH_OFF_RUMBLE | SWITCH_OFF_MOUSE)

static const uint32_t back[SWITCH_BACK_COUNT] = { JP_BUTTON_L4, JP_BUTTON_R4, JP_BUTTON_L5, JP_BUTTON_R5 };
#define BACK_MASK (JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5)

void switch_back_load(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN])
{
    uint32_t packed = stored[0] | (uint32_t)stored[1] << 8 | (uint32_t)stored[2] << 16;
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        uint8_t job = (packed >> (i * JOB_BITS)) & ((1u << JOB_BITS) - 1);
        b->job[i] = job <= JOB_COUNT || job == SWITCH_BACK_CENTER ? job : 0;
    }
    uint32_t off = packed >> OFF_SHIFT;
    b->off = off <= OFF_MASK ? (uint8_t)off : 0;
}

void switch_back_init(switch_back_t* b, const uint8_t stored[SWITCH_BACK_STORED_LEN])
{
    memset(b, 0, sizeof(*b));
    b->hidden = b->before = BACK_MASK | CAPTURE;
    if (stored) switch_back_load(b, stored);
}

bool switch_back_update(switch_back_t* b, uint32_t buttons, uint32_t now_ms)
{
    bool both = (buttons & COMBINATION) == COMBINATION;
    bool begins = both && (b->before & COMBINATION) == JP_BUTTON_L4;
    b->before = buttons;
    b->hidden &= buttons;
    if (begins) {
        b->holding = true;
        b->since_ms = now_ms;
        b->hidden |= COMBINATION;
    }
    if (!b->holding || (both && now_ms - b->since_ms < SWITCH_BACK_HOLD_MS)) return false;
    b->holding = false;
    return both;
}

void switch_back_cancel(switch_back_t* b)
{
    b->holding = false;
}

uint32_t switch_back_apply(const switch_back_t* b, uint32_t buttons)
{
    buttons &= ~b->hidden;
    uint32_t out = buttons & ~(uint32_t)BACK_MASK;
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        if ((buttons & back[i]) && b->job[i] && b->job[i] <= JOB_COUNT) out |= 1u << (b->job[i] - 1);
    }
    return out;
}

bool switch_back_center(const switch_back_t* b, uint32_t buttons)
{
    for (int i = 0; i < SWITCH_BACK_COUNT; i++) {
        if ((buttons & ~b->hidden & back[i]) && b->job[i] == SWITCH_BACK_CENTER) return true;
    }
    return false;
}
