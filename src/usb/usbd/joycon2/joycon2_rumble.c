// joycon2_rumble.c - vibration a host sends to a Joy-Con 2 (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "joycon2_rumble.h"

#define STRONGEST 453      // SDL's limit of 29000, without the lowest 6 bits
#define SILENCE   2        // hosts leave this much between two effects
#define REPEAT_US 1000000  // hosts repeat a vibration all the time. If they stop, so do we.

void joycon2_rumble_report(joycon2_rumble_t* r, const uint8_t* data, uint16_t len, uint32_t now_us)
{
    if (len < 7 || data[0] != JOYCON2_RUMBLE_REPORT) return;
    const uint8_t* tones = &data[2];  // after the ID and the counter
    unsigned high = tones[1] >> 2 | (tones[2] & 0x0Fu) << 6;
    unsigned low = tones[3] >> 6 | (unsigned)tones[4] << 2;
    unsigned strength = high > low ? high : low;
    if (strength <= SILENCE) strength = 0;
    if (strength > STRONGEST) strength = STRONGEST;
    r->strength = (uint8_t)((strength * 255 + STRONGEST - 1) / STRONGEST);
    r->report_us = now_us;
}

void joycon2_rumble_sample(joycon2_rumble_t* r, uint8_t sample)
{
    r->sample = sample;
    r->started = false;
    r->searched = sample == JOYCON2_SAMPLE_FIND;
}

bool joycon2_rumble_searched(joycon2_rumble_t* r)
{
    bool searched = r->searched;
    r->searched = false;
    return searched;
}

// A Joy-Con 2 plays sounds with its motor. Here only the rhythm is left of them.
static uint8_t sample_now(joycon2_rumble_t* r, uint32_t now_us)
{
    static const struct { uint8_t strength, beats; uint16_t on_ms, off_ms; } samples[] = {
        [1] = { 140, 1, 1000, 0 },   // low buzz
        [2] = { 180, 2, 300, 120 },  // "find this controller": buzz, then beeps
        [3] = { 110, 2, 60, 60 },    // connected: two soft clicks
        [4] = { 110, 2, 120, 80 },   // two beeps
        [5] = { 200, 2, 60, 60 },    // like 3, stronger
        [6] = { 110, 1, 80, 0 },     // short beeps
        [7] = { 110, 1, 80, 0 },
    };
    if (r->sample == 0 || r->sample >= sizeof(samples) / sizeof(samples[0])) return 0;
    if (!r->started) {
        r->started = true;
        r->sample_us = now_us;
    }
    uint32_t ms = (now_us - r->sample_us) / 1000;
    uint32_t beat = (uint32_t)samples[r->sample].on_ms + samples[r->sample].off_ms;
    if (ms >= beat * samples[r->sample].beats) {
        r->sample = 0;
        return 0;
    }
    return ms % beat < samples[r->sample].on_ms ? samples[r->sample].strength : 0;
}

uint8_t joycon2_rumble_now(joycon2_rumble_t* r, uint32_t now_us)
{
    if (r->strength && now_us - r->report_us > REPEAT_US) r->strength = 0;
    uint8_t sample = sample_now(r, now_us);
    return sample > r->strength ? sample : r->strength;
}
