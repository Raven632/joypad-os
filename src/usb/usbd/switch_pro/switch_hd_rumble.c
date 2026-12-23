// switch_hd_rumble.c - see the header
// SPDX-License-Identifier: Apache-2.0

#include "switch_hd_rumble.h"

#define STEPS_PER_OCTAVE 32
#define RUMBLE_OFF (-8 * STEPS_PER_OCTAVE)

// Codes above 100 can damage the motors of a real controller. SDL never exceeds
// it, so 100 is full strength here and anything above is limited to it.
#define FULL_STRENGTH_CODE 100

// 65535 * 2^(-i/32)
static const uint16_t attenuation[STEPS_PER_OCTAVE] = {
    65535, 64131, 62757, 61412, 60096, 58808, 57548, 56315,
    55108, 53927, 52772, 51641, 50534, 49452, 48392, 47355,
    46340, 45347, 44376, 43425, 42494, 41584, 40693, 39821,
    38967, 38132, 37315, 36516, 35733, 34968, 34218, 33485,
};

// 7-bit value: the strength itself, with finer steps towards the maximum.
static int16_t absolute_strength(uint32_t bits)
{
    int code = (int)(bits & 0x7F);
    if (code == 0) return RUMBLE_OFF;
    if (code < 16) return (int16_t)(8 * code - 248);
    if (code < 32) return (int16_t)(2 * code - 158);
    return (int16_t)(code - 127);
}

// 5-bit command: a preset or a small step from the current strength. The other
// commands only change the frequency, which the motors cannot follow.
static int16_t apply_command(int16_t strength, uint32_t bits)
{
    int command = (int)(bits & 0x1F);
    int result = strength;

    if (command == 0) return RUMBLE_OFF;
    if (command <= 11) return (int16_t)(-16 * (command - 1));
    if (command >= 17 && command <= 19) result += 4;
    else if (command >= 20 && command <= 22) result += 1;
    else if (command >= 26 && command <= 28) result -= 1;
    else if (command >= 29) result -= 4;

    if (result > 0) result = 0;
    if (result < RUMBLE_OFF) result = RUMBLE_OFF;
    return (int16_t)result;
}

static int16_t stronger(int16_t a, int16_t b)
{
    return a > b ? a : b;
}

static uint8_t motor_strength(int16_t strength)
{
    if (strength <= RUMBLE_OFF + 2) return 0;

    int below_full = (FULL_STRENGTH_CODE - 127) - strength;
    if (below_full <= 0) return 255;
    uint32_t value = (uint32_t)attenuation[below_full % STEPS_PER_OCTAVE] >> (below_full / STEPS_PER_OCTAVE);
    return (uint8_t)((value * 255 + 32767) / 65535);
}

void switch_hd_rumble_reset(switch_hd_rumble_t* s)
{
    s->low = RUMBLE_OFF;
    s->high = RUMBLE_OFF;
}

uint8_t switch_hd_rumble_decode(switch_hd_rumble_t* s, const uint8_t data[4])
{
    uint32_t word = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
                    ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
    int16_t strongest = RUMBLE_OFF;
    unsigned type = word >> 30;

    // Steps made of two 5-bit commands follow each other from the top bits down:
    // the low band at "shift", the high band 5 bits below it.
    int shift = 25;
    unsigned steps = type;

    if (type == 0) {
        strongest = stronger(s->low, s->high);  // nothing new: hold
    } else if (type == 1 && (word & 0xFFFFF) != 0) {
        if ((word & 0x3) == 0) {
            // Absolute strength and frequency of both bands
            s->low = absolute_strength(word >> 23);
            s->high = absolute_strength(word >> 9);
            steps = 0;
        } else {
            // One absolute value, then two steps
            bool is_frequency = (word & 0x4) != 0;
            if (!is_frequency) {
                if (word & 0x1) s->high = absolute_strength(word >> 23);
                else s->low = absolute_strength(word >> 23);
            }
            shift = 18;
            steps = 2;
        }
        strongest = stronger(s->low, s->high);
    } else if (type == 2 && (word & 0x3FF) != 0) {
        // One band absolute and the other by command, then one step
        if (word & 0x1) {
            s->high = absolute_strength(word >> 23);
            s->low = apply_command(s->low, word >> 18);
        } else {
            s->low = absolute_strength(word >> 23);
            s->high = apply_command(s->high, word >> 18);
        }
        strongest = stronger(s->low, s->high);
        shift = 13;
        steps = 1;
    }

    for (; steps > 0; steps--, shift -= 10) {
        s->low = apply_command(s->low, word >> shift);
        s->high = apply_command(s->high, word >> (shift - 5));
        strongest = stronger(strongest, stronger(s->low, s->high));
    }
    return motor_strength(strongest);
}
