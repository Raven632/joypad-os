// sc2_tune.h - short tunes on the motors of a Steam Controller 2 (2026)
// SPDX-License-Identifier: Apache-2.0
//
// The controller plays a tone of a given pitch by itself (HAPTIC_LFO_TONE, output report
// 0x83, MsgHapticLfoTone in SDL's controller_structs.h). SDL does not tell the numbers of the
// motors: 3 and 4 are from SteamHapticsSinger (BSD-3-Clause, no code taken). According to its
// notes the controller restarted when notes on the motors followed each other without a rest,
// so every note here ends by itself before the next one begins.
//
// Tested on a PC: tests/test_sc2_tune.c.

#ifndef SC2_TUNE_H
#define SC2_TUNE_H

#include <stdbool.h>
#include <stdint.h>

#define SC2_TONE_REPORT_ID   0x83
#define SC2_TONE_PAYLOAD_LEN 9  // without the ID

// The numbers are saved: only add new ones, up to 14
typedef enum {
    SC2_TUNE_NONE,
    SC2_TUNE_TWO_NOTES,    // the left hand, then the right one
    SC2_TUNE_THREE_NOTES,  // rising in both hands
    SC2_TUNE_ROCKET,
    SC2_TUNE_KOROBEINIKI,  // folk song
    SC2_TUNE_KING,         // Grieg, In the Hall of the Mountain King
    SC2_TUNE_CAVALRY,      // Rossini, William Tell
    SC2_TUNE_ROBOT,
    SC2_TUNE_HEART,        // to be felt more than heard
    SC2_TUNE_FATE,         // Beethoven, Fifth Symphony
    SC2_TUNE_GOOD_NIGHT,
    SC2_TUNE_BATTERY,      // the signal of a low battery, see sc2_battery.h
    SC2_TUNE_DOORBELL,
    SC2_TUNE_CUCKOO,
    SC2_TUNE_CHIMES,
    SC2_TUNES,
} sc2_tune_id_t;

typedef struct {
    uint8_t  id, next;  // the next note
    int8_t   gain;
    uint32_t start_ms;
} sc2_tune_t;

// ---- What is played when. Each mode has its own tune, to be told apart by ear.

// The search is the console's: somebody looks for the controller.

typedef enum { SC2_WITH_PAIR, SC2_WITH_PRO, SC2_WITH_GOODBYE, SC2_LOUDNESS, SC2_WITH_SEARCH, SC2_CHOICES } sc2_choice_t;

#define SC2_TUNES_SAVED 3  // bytes, all zero: nothing chosen yet
void sc2_tunes_load(const uint8_t saved[SC2_TUNES_SAVED]);

// The mode says what it is, all the time, and whether vibration is switched off
void sc2_tunes_mode(sc2_choice_t mode, bool silent);
sc2_tune_id_t sc2_tune_welcome(void);
sc2_tune_id_t sc2_tune_goodbye(void);
bool sc2_tune_silent(void);

sc2_tune_id_t sc2_tune_search(void);
int8_t sc2_tune_gain(void);  // dB
int8_t sc2_tune_gain_of(uint8_t loudness);

// Somebody looks for the controller or wants to hear a tune. The driver takes the call, also
// when vibration is switched off: it has been asked for. After a few seconds nobody waits for it.
void sc2_tune_call(sc2_tune_id_t id, int8_t gain, uint32_t now_ms);
bool sc2_tune_called(sc2_tune_id_t* id, int8_t* gain, uint32_t now_ms);

// ---- Playing

void sc2_tune_start(sc2_tune_t* t, sc2_tune_id_t id, int8_t gain, uint32_t start_ms);
uint32_t sc2_tune_length(sc2_tune_id_t id);  // ms, 0 without a tune
// How long another tune has to wait, also after the end. A note that has begun ends by itself
uint32_t sc2_tune_rest(const sc2_tune_t* t, uint32_t now_ms);

// Whether the motors belong to the tune: vibration waits for so long, and a moment before
bool sc2_tune_playing(const sc2_tune_t* t, uint32_t now_ms);

// Whether a note has to be sent now. When it is out, call sc2_tune_sent().
bool sc2_tune_due(sc2_tune_t* t, uint32_t now_ms, uint8_t payload[SC2_TONE_PAYLOAD_LEN]);
void sc2_tune_sent(sc2_tune_t* t);

// gain in dB, 0 is the ordinary strength
void sc2_tone_payload(uint8_t motor, int8_t gain, uint16_t hz, uint16_t ms, uint8_t p[SC2_TONE_PAYLOAD_LEN]);

#ifdef CONFIG_JOYCON2_PAIR_DIARY
// ---- A PC plays tones and tunes and chooses them (tools are not a part of Joypad OS)
void sc2_tune_probe(uint8_t index, uint32_t now_ms);
bool sc2_tune_probe_due(uint8_t payload[SC2_TONE_PAYLOAD_LEN]);  // a single tone
void sc2_tune_probe_sent(void);
bool sc2_tune_probe_tune(sc2_tune_id_t* id, int8_t* gain);       // a tune, once
bool sc2_tunes_chosen(uint8_t saved[SC2_TUNES_SAVED]);           // to be saved, once
bool sc2_tune_probe_battery(uint8_t* level);                     // as if the battery had this level, once
const char* sc2_tunes_text(void);                                // the choice at this moment
#endif

#endif // SC2_TUNE_H
