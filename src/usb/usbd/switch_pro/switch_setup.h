// switch_setup.h - settings from a page in a browser
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_setup.c.
//
// At a PC the board takes its settings through the reports it has anyway, so no driver and no
// program is needed: a page can write and read them (WebHID). Both modes take an output report 1.
// Consoles use it as well, but there the first byte is always 0x50 to 0x5F for a Joy-Con 2 and at
// most 0x0F for a Pro Controller. Nothing is ever sent that has not been asked for, so a console
// sees no difference.
//
//   to the board, report 1      A2 'S' 'C' '2', command, data, then zeros
//     1 ask                     nothing
//     2 save                    the back buttons (3 bytes, switch_back.h), the tunes (3 bytes, sc2_tune.h)
//     3 play                    number of a tune, loudness
//     4 center                  nothing: the gyroscope straight, switch_center_ask()
//   from the board, report 5 of a Joy-Con 2, 0x81 of a Pro Controller
//                               A2 'S' 'C' '2', the command, version of all this = 1, what the
//                               firmware has (bits: SWITCH_SETUP_HAS_...), back buttons, tunes,
//                               battery: state and level of sc2_battery.h, 0 = no controller,
//                               what is pressed now (33 bytes, switch_live_put()). Who wants to see
//                               it live asks again and again

#ifndef SWITCH_SETUP_H
#define SWITCH_SETUP_H

#include "switch_back.h"
#include "switch_live.h"
#include <string.h>

#define SWITCH_SETUP_REPORT_IN  1
#define SWITCH_SETUP_REPORT_OUT 5
#define SWITCH_SETUP_REPORT_OUT_PRO 0x81
#define SWITCH_SETUP_LEN        64  // with the ID
#define SWITCH_SETUP_VERSION    1
#define SWITCH_SETUP_TUNES_LEN  3

#define SWITCH_SETUP_HAS_TUNES  1
#define SWITCH_SETUP_HAS_PRO    2   // the other mode
#define SWITCH_SETUP_HAS_LIVE   4   // what is pressed now

typedef enum { SWITCH_SETUP_NONE, SWITCH_SETUP_ASK, SWITCH_SETUP_SAVE, SWITCH_SETUP_PLAY, SWITCH_SETUP_CENTER } switch_setup_command_t;

typedef struct {
    uint8_t has;
    uint8_t back[SWITCH_BACK_STORED_LEN];
    uint8_t tunes[SWITCH_SETUP_TUNES_LEN];
    uint8_t battery_state, battery_level;
    switch_live_t live;
} switch_setup_t;

static const uint8_t switch_setup_sign[4] = { 0xA2, 'S', 'C', '2' };

// A report with its ID in front. SWITCH_SETUP_NONE: it is not for the settings.
static inline switch_setup_command_t switch_setup_command(const uint8_t* report, uint16_t len, const uint8_t** data)
{
    if (len != SWITCH_SETUP_LEN || report[0] != SWITCH_SETUP_REPORT_IN) return SWITCH_SETUP_NONE;
    if (memcmp(&report[1], switch_setup_sign, sizeof(switch_setup_sign))) return SWITCH_SETUP_NONE;
    if (report[5] < SWITCH_SETUP_ASK || report[5] > SWITCH_SETUP_CENTER) return SWITCH_SETUP_NONE;
    *data = &report[6];
    return (switch_setup_command_t)report[5];
}

// id: SWITCH_SETUP_REPORT_OUT or ..._PRO
static inline void switch_setup_answer(const switch_setup_t* s, switch_setup_command_t command, uint8_t id,
                                       uint8_t report[SWITCH_SETUP_LEN])
{
    memset(report, 0, SWITCH_SETUP_LEN);
    report[0] = id;
    memcpy(&report[1], switch_setup_sign, sizeof(switch_setup_sign));
    report[5] = (uint8_t)command;
    report[6] = SWITCH_SETUP_VERSION;
    report[7] = s->has;
    memcpy(&report[8], s->back, sizeof(s->back));
    memcpy(&report[11], s->tunes, sizeof(s->tunes));
    report[14] = s->battery_state;
    report[15] = s->battery_level;
    switch_live_put(&s->live, &report[16]);
}

#endif // SWITCH_SETUP_H
