// sc2_tune.c - see the header
// SPDX-License-Identifier: Apache-2.0

#include "sc2_tune.h"
#include <string.h>

#define LEFT  3
#define RIGHT 4
#define GAIN  (-6)
#define BEGIN_MS 300
#define LATE_MS  150  // a note that could not be sent for so long is left out with the rest

typedef struct {
    uint16_t at_ms;
    uint8_t  motor;
    uint16_t hz, ms;
} note_t;

static const note_t pair_notes[] = {
    { 0, LEFT, 392, 100 }, { 160, RIGHT, 523, 160 },
};
static const note_t pro_notes[] = {
    { 0, LEFT, 523, 80 },   { 0, RIGHT, 523, 80 },
    { 130, LEFT, 659, 80 }, { 130, RIGHT, 659, 80 },
    { 260, LEFT, 784, 160 }, { 260, RIGHT, 784, 160 },
};
static const struct {
    const note_t* notes;
    uint8_t count;
} tunes[SC2_TUNES] = {
    [SC2_TUNE_PAIR] = { pair_notes, sizeof(pair_notes) / sizeof(pair_notes[0]) },
    [SC2_TUNE_PRO] = { pro_notes, sizeof(pro_notes) / sizeof(pro_notes[0]) },
};

static sc2_tune_id_t chosen;

void sc2_tune_choose(sc2_tune_id_t id) { chosen = id; }
sc2_tune_id_t sc2_tune_chosen(void) { return chosen; }

void sc2_tone_payload(uint8_t motor, int8_t gain, uint16_t hz, uint16_t ms, uint8_t p[SC2_TONE_PAYLOAD_LEN])
{
    memset(p, 0, SC2_TONE_PAYLOAD_LEN);  // the last three stay 0: no LFO
    p[0] = motor;
    p[1] = (uint8_t)gain;
    p[2] = (uint8_t)hz;
    p[3] = (uint8_t)(hz >> 8);
    p[4] = (uint8_t)ms;
    p[5] = (uint8_t)(ms >> 8);
}

void sc2_tune_start(sc2_tune_t* t, sc2_tune_id_t id, uint32_t now_ms)
{
    t->id = id < SC2_TUNES ? id : SC2_TUNE_NONE;
    t->next = 0;
    t->start_ms = now_ms + BEGIN_MS;
}

bool sc2_tune_playing(const sc2_tune_t* t, uint32_t now_ms)
{
    if (t->id == SC2_TUNE_NONE) return false;
    int32_t at = (int32_t)(now_ms - t->start_ms);  // negative before the first note
    const note_t* last = &tunes[t->id].notes[tunes[t->id].count - 1];
    return at >= 0 && at < last->at_ms + last->ms;
}

bool sc2_tune_due(sc2_tune_t* t, uint32_t now_ms, uint8_t payload[SC2_TONE_PAYLOAD_LEN])
{
    if (t->id == SC2_TUNE_NONE) return false;
    int32_t at = (int32_t)(now_ms - t->start_ms);
    if (t->next < tunes[t->id].count) {
        const note_t* n = &tunes[t->id].notes[t->next];
        if (at < n->at_ms) return false;
        if (at - n->at_ms < LATE_MS) {
            sc2_tone_payload(n->motor, GAIN, n->hz, n->ms, payload);
            return true;
        }
    } else if (sc2_tune_playing(t, now_ms)) {
        return false;
    }
    t->id = SC2_TUNE_NONE;
    return false;
}

void sc2_tune_sent(sc2_tune_t* t)
{
    t->next++;
}

#ifdef CONFIG_JOYCON2_PAIR_DIARY
// A PC plays single tones with requests for strings. Hosts may ask for the same one twice, so
// a request sets a value and does not count: 0xD8 + n chooses a field, 0xF0 + n fills it.
enum { MOTOR, QUIETER_2DB, HZ_256, HZ_16, HZ_1, LENGTH_100MS, FIELDS };
#define AGAIN_MS 100
static uint8_t fields[FIELDS], field;
static bool probe_waits;
static uint32_t probe_ms;

void sc2_tune_probe(uint8_t index, uint32_t now_ms)
{
    if (index >= 0xD8 && index < 0xD8 + FIELDS) field = index - 0xD8;
    if (index >= 0xF0) fields[field] = index - 0xF0;
    if (index == 0xEB && now_ms - probe_ms >= AGAIN_MS) {
        probe_waits = true;
        probe_ms = now_ms;
    }
}

bool sc2_tune_probe_due(uint8_t payload[SC2_TONE_PAYLOAD_LEN])
{
    if (!probe_waits) return false;
    uint16_t hz = (uint16_t)(fields[HZ_256] << 8 | fields[HZ_16] << 4 | fields[HZ_1]);
    if (fields[LENGTH_100MS]) sc2_tone_payload(fields[MOTOR], (int8_t)(-2 * fields[QUIETER_2DB]), hz, (uint16_t)(100 * fields[LENGTH_100MS]), payload);
    else sc2_tone_payload(fields[MOTOR], -128, 0, 0x8000, payload);  // how SteamHapticsSinger ends a note
    return true;
}

void sc2_tune_probe_sent(void)
{
    probe_waits = false;
}
#endif
