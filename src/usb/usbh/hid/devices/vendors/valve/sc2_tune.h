// sc2_tune.h - short tunes on the motors of a Steam Controller 2 (2026)
// SPDX-License-Identifier: Apache-2.0
//
// The controller plays a tone of a given pitch by itself (HAPTIC_LFO_TONE, output report
// 0x83, MsgHapticLfoTone in SDL's controller_structs.h). SDL does not tell the numbers of the
// motors: 3 and 4 are from SteamHapticsSinger (BSD-3-Clause, no code taken). According to its
// notes the controller restarted when notes on the motors followed each other without a rest,
// so every note here ends by itself before the next one begins.
//
// Pure logic except for the choice, tested on a PC: tests/test_sc2_tune.c.

#ifndef SC2_TUNE_H
#define SC2_TUNE_H

#include <stdbool.h>
#include <stdint.h>

#define SC2_TONE_REPORT_ID   0x83
#define SC2_TONE_PAYLOAD_LEN 9  // without the ID

// Which tune a controller plays when it comes. Each mode has its own, to be told apart by ear.
typedef enum {
    SC2_TUNE_NONE,
    SC2_TUNE_PAIR,  // the left hand, then the right one: two Joy-Con
    SC2_TUNE_PRO,   // three rising notes in both hands: one controller
    SC2_TUNES,
} sc2_tune_id_t;

typedef struct {
    uint8_t  id, next;  // the next note
    uint32_t start_ms;
} sc2_tune_t;

void sc2_tune_choose(sc2_tune_id_t id);
sc2_tune_id_t sc2_tune_chosen(void);

// Begins a little later: a controller that has just come still gets its settings.
void sc2_tune_start(sc2_tune_t* t, sc2_tune_id_t id, uint32_t now_ms);

// Whether the motors belong to the tune. Vibration waits for so long.
bool sc2_tune_playing(const sc2_tune_t* t, uint32_t now_ms);

// Whether a note has to be sent now. When it is out, call sc2_tune_sent().
bool sc2_tune_due(sc2_tune_t* t, uint32_t now_ms, uint8_t payload[SC2_TONE_PAYLOAD_LEN]);
void sc2_tune_sent(sc2_tune_t* t);

// gain in dB, 0 is the ordinary strength
void sc2_tone_payload(uint8_t motor, int8_t gain, uint16_t hz, uint16_t ms, uint8_t p[SC2_TONE_PAYLOAD_LEN]);

#ifdef CONFIG_JOYCON2_PAIR_DIARY
void sc2_tune_probe(uint8_t index, uint32_t now_ms);  // single tones, asked by a PC
bool sc2_tune_probe_due(uint8_t payload[SC2_TONE_PAYLOAD_LEN]);
void sc2_tune_probe_sent(void);
#endif

#endif // SC2_TUNE_H
