// joycon2_proto.h - Joy-Con 2 over USB: the right one with its mouse, or both halves of a pair
// SPDX-License-Identifier: Apache-2.0 AND MIT
//
// Pure logic, tested on a PC: tests/test_joycon2.c.
//
// A Joy-Con 2 has a HID interface for its state and a bulk interface for commands.
// Replies and factory data follow GP2040-CE (src/drivers/switch2pro, MIT, Copyright (c)
// 2021 Jason Skuby and contributors), which a Switch 2 accepts as a Joy-Con 2 over USB.
// Mouse, motion data and the replies to command 0x13 follow libjoycon2 (MIT, Copyright
// (c) 2026 Braden Mund), whose author moved a cursor with them over Bluetooth. Names of
// commands and fields: github.com/ndeadly/switch2_controller_research.

#ifndef JOYCON2_PROTO_H
#define JOYCON2_PROTO_H

#include "joycon2_motion.h"
#include "joycon2_rumble.h"
#include <stdbool.h>
#include <stdint.h>

#define JOYCON2_REPORT_ID      0x08  // right
#define JOYCON2_REPORT_ID_LEFT 0x07
#define JOYCON2_REPORT_LEN   63   // without the report ID
#define JOYCON2_COMMAND_LEN  64
#define JOYCON2_REPLY_MAX    96

// What the host can switch on and off
#define JOYCON2_FEATURE_MOTION 0x04
#define JOYCON2_FEATURE_MOUSE  0x10

typedef struct {
    uint32_t buttons;       // JP_BUTTON_*
    uint8_t  x, y;          // the stick of this half: 0 = left / up, 128 = centre
    bool     on_surface;    // the mouse lies on a table
    int16_t  dx, dy;        // its way since the last report, right and down positive
} joycon2_input_t;

typedef struct {
    bool     left;
    bool     upright;       // one of a pair. A single one is held sideways.
    uint8_t  address[6];    // Bluetooth, as printed. Never on air: the host only stores it.
    uint8_t  link_key[16];
    bool     reports_on;
    bool     host_chose;    // the host has set the features. Before that all are on, for a PC.
    uint8_t  feature_mask;
    uint8_t  features;

    uint8_t  counter;
    bool     started;       // the first report has been sent
    bool     settled;       // long enough ago, the mouse may touch the table
    uint32_t started_us;
    uint32_t motion_us;
    uint32_t motion_rest_us;
    uint16_t motion_ticks;
    joycon2_motion_t motion;  // one of a pair only: whoever has the sensors adds samples here
    joycon2_rumble_t rumble;
} joycon2_t;

// A single right Joy-Con 2
void joycon2_init(joycon2_t* s, const uint8_t address[6]);

// One half of a pair
void joycon2_init_half(joycon2_t* s, const uint8_t address[6], bool left);

// The host has (re)connected
void joycon2_connect(joycon2_t* s);

// A command from the bulk interface. Returns the length of the reply, 0 = none.
uint16_t joycon2_command(joycon2_t* s, const uint8_t* data, uint16_t len, uint8_t reply[JOYCON2_REPLY_MAX]);

// A report from the host: vibration. The strength is in joycon2_rumble_now().
void joycon2_output(joycon2_t* s, const uint8_t* data, uint16_t len, uint32_t now_us);

// Vendor control requests to the device. Returns the length, 0 = unknown request.
#define JOYCON2_REQUEST_DEVICE_INFO  0x02
#define JOYCON2_REQUEST_FACTORY_DATA 0x03
#define JOYCON2_REQUEST_SET_MAX_LEN  0x04  // host to device, nothing to do
uint16_t joycon2_request(const joycon2_t* s, uint8_t request, uint8_t out[64]);

void joycon2_report(joycon2_t* s, const joycon2_input_t* in, uint32_t now_us, uint8_t out[JOYCON2_REPORT_LEN]);

// The host itself has asked for the mouse
bool joycon2_mouse_wanted(const joycon2_t* s);

// AES-128, one block. Pairing needs it.
void joycon2_aes128(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);

#endif // JOYCON2_PROTO_H
