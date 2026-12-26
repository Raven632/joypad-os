// sc2_tune.c - see the header
// SPDX-License-Identifier: Apache-2.0

#include "sc2_tune.h"
#include <string.h>
#ifdef CONFIG_JOYCON2_PAIR_DIARY
#include <stdio.h>
#endif

#define L 3
#define R 4
#define LONGEST_MS 600  // of all notes
#define REST_MS 60      // vibration stops by itself after 50 ms
#define LATE_MS 150  // a note that could not be sent for so long is left out with the rest

typedef struct {
    uint16_t at_ms;
    uint8_t  motor;
    uint16_t hz, ms;
} note_t;
#define BOTH(at, hz, ms) { at, L, hz, ms }, { at, R, hz, ms }

enum { A3 = 220, C4 = 262, E3 = 165, EB4 = 311, E4 = 330, G4 = 392, A4 = 440, B4 = 494, C5 = 523, D5 = 587, E5 = 659, G5 = 784, C6 = 1047 };

static const note_t two_notes[] = { { 0, L, G4, 100 }, { 160, R, C5, 160 } };
static const note_t three_notes[] = { BOTH(0, C5, 80), BOTH(130, E5, 80), BOTH(260, G5, 160) };
static const note_t rocket[] = {
    { 0, L, C4, 100 }, { 110, R, E4, 100 }, { 220, L, G4, 100 }, { 330, R, C5, 100 }, { 440, L, E5, 100 }, { 550, R, G5, 100 },
    BOTH(680, C6, 300),
};
static const note_t korobeiniki[] = {
    { 0, L, E5, 240 }, { 0, R, E3, 240 }, { 300, R, B4, 120 }, { 450, L, C5, 120 }, { 600, R, D5, 240 }, { 600, L, E3, 240 },
    { 900, L, C5, 120 }, { 1050, R, B4, 120 }, { 1200, L, A3, 320 }, { 1200, R, A4, 320 },
};
static const note_t king[] = {
    { 0, L, A4, 130 }, { 160, R, B4, 130 }, { 320, L, C5, 130 }, { 480, R, D5, 130 }, { 640, L, E5, 130 }, { 800, R, C5, 130 },
    BOTH(960, E5, 300),
};
static const note_t cavalry[] = {
    { 0, L, G4, 90 }, { 130, R, G4, 90 }, BOTH(260, G4, 180), { 520, L, G4, 90 }, { 650, R, G4, 90 }, BOTH(780, C5, 180),
    BOTH(1040, D5, 180), BOTH(1300, E5, 300),
};
static const note_t robot[] = {
    { 0, L, 200, 90 }, { 110, R, 900, 70 }, { 200, L, 300, 90 }, { 310, R, 700, 70 }, { 400, L, 450, 90 }, { 510, R, 1000, 70 },
    BOTH(620, 1200, 60), BOTH(720, 1200, 60),
};
static const note_t heart[] = { BOTH(0, 90, 110), BOTH(160, 70, 130), BOTH(700, 90, 110), BOTH(860, 70, 130) };
static const note_t fate[] = { BOTH(0, G4, 110), BOTH(150, G4, 110), BOTH(300, G4, 110), BOTH(450, EB4, 600) };
static const note_t good_night[] = {
    { 0, R, G5, 140 }, { 170, L, E5, 140 }, { 340, R, C5, 140 }, BOTH(510, G4, 400),
};
static const note_t battery[] = { BOTH(0, E5, 100), BOTH(130, A4, 160), BOTH(400, E5, 100), BOTH(530, A4, 160) };
// For the search: easy to hear and still pleasant. Above 1000 Hz the motors squeak
static const note_t doorbell[] = { BOTH(0, E5, 260), BOTH(300, C5, 400), BOTH(850, E5, 260), BOTH(1150, C5, 450) };
static const note_t cuckoo[] = { BOTH(0, G5, 150), BOTH(200, E5, 320), BOTH(700, G5, 150), BOTH(900, E5, 380) };
static const note_t chimes[] = {
    { 0, L, G4, 260 }, { 150, R, C5, 260 }, { 300, L, E5, 260 }, { 450, R, G5, 400 },
    { 900, L, E5, 260 }, { 1050, R, G5, 260 }, { 1200, L, C5, 400 }, { 1350, R, E5, 300 },
};

#define TUNE(notes) { notes, sizeof(notes) / sizeof(notes[0]) }
static const struct {
    const note_t* notes;
    uint8_t count;
} tunes[SC2_TUNES] = {
    [SC2_TUNE_TWO_NOTES] = TUNE(two_notes),     [SC2_TUNE_THREE_NOTES] = TUNE(three_notes),
    [SC2_TUNE_ROCKET] = TUNE(rocket),           [SC2_TUNE_KOROBEINIKI] = TUNE(korobeiniki),
    [SC2_TUNE_KING] = TUNE(king),               [SC2_TUNE_CAVALRY] = TUNE(cavalry),
    [SC2_TUNE_ROBOT] = TUNE(robot),             [SC2_TUNE_HEART] = TUNE(heart),
    [SC2_TUNE_FATE] = TUNE(fate),               [SC2_TUNE_GOOD_NIGHT] = TUNE(good_night),
    [SC2_TUNE_BATTERY] = TUNE(battery),         [SC2_TUNE_DOORBELL] = TUNE(doorbell),
    [SC2_TUNE_CUCKOO] = TUNE(cuckoo),           [SC2_TUNE_CHIMES] = TUNE(chimes),
};

// ============================================================================
// THE CHOICE
// ============================================================================

// Saved in half bytes: the tunes and the strength. 0 = not chosen
#define SAVED_NONE 15
static const uint8_t at_first[SC2_CHOICES] = {
    [SC2_WITH_PAIR] = SC2_TUNE_TWO_NOTES, [SC2_WITH_PRO] = SC2_TUNE_THREE_NOTES, [SC2_WITH_SEARCH] = SC2_TUNE_DOORBELL,
};
static const int8_t gains[] = { -6, -12, 0 };

static uint8_t choice[SC2_CHOICES];
static sc2_choice_t mode;
static bool silent = true;  // until a mode has said what it is

void sc2_tunes_load(const uint8_t saved[SC2_TUNES_SAVED])
{
    for (int i = 0; i < SC2_CHOICES; i++) choice[i] = saved[i / 2] >> (i % 2 * 4) & 15;
}

void sc2_tunes_mode(sc2_choice_t now, bool is_silent)
{
    mode = now;
    silent = is_silent;
}

static sc2_tune_id_t tune_for(sc2_choice_t which)
{
    uint8_t id = choice[which];
    if (id == SAVED_NONE) return SC2_TUNE_NONE;
    return (sc2_tune_id_t)(id == 0 || id >= SC2_TUNES ? at_first[which] : id);
}

sc2_tune_id_t sc2_tune_welcome(void) { return silent ? SC2_TUNE_NONE : tune_for(mode); }
sc2_tune_id_t sc2_tune_goodbye(void) { return silent ? SC2_TUNE_NONE : tune_for(SC2_WITH_GOODBYE); }
sc2_tune_id_t sc2_tune_search(void) { return tune_for(SC2_WITH_SEARCH); }
bool sc2_tune_silent(void) { return silent; }

#define CALL_MS 3000
static sc2_tune_id_t called;
static int8_t call_gain;
static uint32_t call_ms;

void sc2_tune_call(sc2_tune_id_t id, int8_t gain, uint32_t now_ms)
{
    called = id < SC2_TUNES ? id : SC2_TUNE_NONE;
    call_gain = gain;
    call_ms = now_ms;
}

bool sc2_tune_called(sc2_tune_id_t* id, int8_t* gain, uint32_t now_ms)
{
    *id = called;
    *gain = call_gain;
    called = SC2_TUNE_NONE;
    return *id != SC2_TUNE_NONE && now_ms - call_ms < CALL_MS;
}

int8_t sc2_tune_gain_of(uint8_t loudness)
{
    return gains[loudness < sizeof(gains) ? loudness : 0];
}

int8_t sc2_tune_gain(void) { return sc2_tune_gain_of(choice[SC2_LOUDNESS]); }

// ============================================================================
// PLAYING
// ============================================================================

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

uint32_t sc2_tune_length(sc2_tune_id_t id)
{
    if (id == SC2_TUNE_NONE || id >= SC2_TUNES) return 0;
    const note_t* last = &tunes[id].notes[tunes[id].count - 1];
    return (uint32_t)last->at_ms + last->ms;
}

void sc2_tune_start(sc2_tune_t* t, sc2_tune_id_t id, int8_t gain, uint32_t start_ms)
{
    t->id = id < SC2_TUNES ? id : SC2_TUNE_NONE;
    t->next = 0;
    t->gain = gain;
    t->start_ms = start_ms;
}

bool sc2_tune_playing(const sc2_tune_t* t, uint32_t now_ms)
{
    int32_t at = (int32_t)(now_ms - t->start_ms);  // negative before the first note
    return t->id != SC2_TUNE_NONE && at >= -REST_MS && at < (int32_t)sc2_tune_length((sc2_tune_id_t)t->id);
}

uint32_t sc2_tune_rest(const sc2_tune_t* t, uint32_t now_ms)
{
    return sc2_tune_playing(t, now_ms) ? LONGEST_MS + REST_MS : REST_MS;
}

bool sc2_tune_due(sc2_tune_t* t, uint32_t now_ms, uint8_t payload[SC2_TONE_PAYLOAD_LEN])
{
    if (t->id == SC2_TUNE_NONE) return false;
    int32_t at = (int32_t)(now_ms - t->start_ms);
    if (t->next < tunes[t->id].count) {
        const note_t* n = &tunes[t->id].notes[t->next];
        if (at < n->at_ms) return false;
        if (at - n->at_ms < LATE_MS) {
            sc2_tone_payload(n->motor, t->gain, n->hz, n->ms, payload);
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
// ============================================================================
// A PC ASKS, with requests for strings
// ============================================================================
// Hosts may ask for the same string twice, so a request sets a value and does not count:
// 0xD8 + n chooses a field, 0xF0 + n fills it. Then 0xEB plays a tone, 0xEC a tune, 0xED
// takes the choice, and 0xDE pretends a level of the battery. 0xEF tells the choice, 0xE8 the
// battery. (0xEE belongs to Windows.)
enum { MOTOR, QUIETER_2DB, HZ_256, HZ_16, HZ_1, LENGTH_100MS, FIELDS };
enum { TUNE_ID, TUNE_LOUD };
#define AGAIN_MS 100
static uint8_t fields[FIELDS], field, wanted;
static uint32_t wanted_ms;

void sc2_tune_probe(uint8_t index, uint32_t now_ms)
{
    if (index >= 0xD8 && index < 0xD8 + FIELDS) field = index - 0xD8;
    if (index >= 0xF0) fields[field] = index - 0xF0;
    if (((index >= 0xEB && index <= 0xED) || index == 0xDE) && now_ms - wanted_ms >= AGAIN_MS) {
        wanted = index;
        wanted_ms = now_ms;
    }
}

bool sc2_tune_probe_due(uint8_t payload[SC2_TONE_PAYLOAD_LEN])
{
    if (wanted != 0xEB) return false;
    uint16_t hz = (uint16_t)(fields[HZ_256] << 8 | fields[HZ_16] << 4 | fields[HZ_1]);
    if (fields[LENGTH_100MS]) sc2_tone_payload(fields[MOTOR], (int8_t)(-2 * fields[QUIETER_2DB]), hz, (uint16_t)(100 * fields[LENGTH_100MS]), payload);
    else sc2_tone_payload(fields[MOTOR], -128, 0, 0x8000, payload);  // how SteamHapticsSinger ends a note
    return true;
}

void sc2_tune_probe_sent(void)
{
    wanted = 0;
}

bool sc2_tune_probe_tune(sc2_tune_id_t* id, int8_t* gain)
{
    if (wanted != 0xEC) return false;
    wanted = 0;
    *id = (sc2_tune_id_t)fields[TUNE_ID];
    *gain = sc2_tune_gain_of(fields[TUNE_LOUD]);
    return true;
}

bool sc2_tunes_chosen(uint8_t saved[SC2_TUNES_SAVED])
{
    if (wanted != 0xED) return false;
    wanted = 0;
    if (!memcmp(choice, fields, sizeof(choice))) return false;
    memcpy(choice, fields, sizeof(choice));
    memset(saved, 0, SC2_TUNES_SAVED);
    for (int i = 0; i < SC2_CHOICES; i++) saved[i / 2] |= (uint8_t)(choice[i] << (i % 2 * 4));
    return true;
}

bool sc2_tune_probe_battery(uint8_t* level)
{
    if (wanted != 0xDE) return false;
    wanted = 0;
    *level = (uint8_t)(fields[0] << 4 | fields[1]);
    return true;
}

const char* sc2_tunes_text(void)
{
    static char text[20];
    int at = snprintf(text, sizeof(text), "tunes ");
    for (int i = 0; i < SC2_CHOICES; i++) at += snprintf(&text[at], sizeof(text) - (size_t)at, "%x", choice[i] & 15);
    return text;
}
#endif
