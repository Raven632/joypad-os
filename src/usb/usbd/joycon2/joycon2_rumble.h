// joycon2_rumble.h - vibration a host sends to a Joy-Con 2
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_joycon2_rumble.c.
//
// There are two ways. While a game vibrates, output reports come one after another. Each
// has a counter and 5 bytes: a frequency and a strength of 10 bits for a high and for a
// low tone. For the menus there are ready samples, started by number with a command.
//
// The layout is the one SDL writes (SDL_hidapi_switch2.c, zlib), and so is the scale: its
// strongest value is full strength. More bytes follow in the report, but their meaning is
// not published, so they are left alone. Samples: ndeadly/switch2_controller_research.

#ifndef JOYCON2_RUMBLE_H
#define JOYCON2_RUMBLE_H

#include <stdbool.h>
#include <stdint.h>

#define JOYCON2_RUMBLE_REPORT 0x01
#define JOYCON2_SAMPLE_FIND   2     // "Search for Controllers" on the console

typedef struct {
    uint8_t  strength;   // of the last report
    uint32_t report_us;
    uint8_t  sample;     // 0 = none
    bool     started;    // the sample
    bool     searched;
    uint32_t sample_us;
} joycon2_rumble_t;

// An output report, with its ID in front
void joycon2_rumble_report(joycon2_rumble_t* r, const uint8_t* data, uint16_t len, uint32_t now_us);

// Play a sample from now on, 0 = stop
void joycon2_rumble_sample(joycon2_rumble_t* r, uint8_t sample);

// Whether somebody looks for this controller, once for each time the console says so
bool joycon2_rumble_searched(joycon2_rumble_t* r);

// The strength at this moment, 0..255
uint8_t joycon2_rumble_now(joycon2_rumble_t* r, uint32_t now_us);

#endif // JOYCON2_RUMBLE_H
