// switch_pro_proto.h - Switch Pro Controller (057E:2009) protocol over USB
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic: no TinyUSB, no clocks, no hardware. The USB layer feeds in what
// the host sent and asks for the next report to send. Tested on a PC, see
// tests/test_switch_pro.c.
//
// Sources for the protocol facts:
//  - SDL src/joystick/hidapi/SDL_hidapi_switch.c (zlib): report layouts, USB
//    commands, calibration format, battery byte.
//  - GP2040-CE src/drivers/switchpro (MIT): what a console accepts over USB,
//    replies to the subcommands SDL never sends.
//  - Joypad OS src/bt/switch_bt (Apache-2.0): stick parameters, subcommand names.

#ifndef SWITCH_PRO_PROTO_H
#define SWITCH_PRO_PROTO_H

#include <stdbool.h>
#include <stdint.h>
#include "switch_hd_rumble.h"
#include "switch_motion.h"

#define SWITCH_PRO_REPORT_LEN 64

// Host -> controller
#define SWITCH_PRO_OUT_SUBCOMMAND 0x01  // rumble + subcommand
#define SWITCH_PRO_OUT_RUMBLE     0x10  // rumble only
#define SWITCH_PRO_OUT_USB        0x80  // USB command

// Controller -> host
#define SWITCH_PRO_IN_SUBCOMMAND_REPLY 0x21
#define SWITCH_PRO_IN_FULL_STATE       0x30
#define SWITCH_PRO_IN_USB_REPLY        0x81

// Calibration we report to the host: 12-bit stick center and travel.
#define SWITCH_PRO_STICK_CENTER 0x800
#define SWITCH_PRO_STICK_TRAVEL 0x6A4

// Replies waiting to be sent. Hosts wait for each reply, so this rarely grows
// past one or two.
#define SWITCH_PRO_REPLY_SLOTS 8

// What the controller is doing now.
typedef struct {
    uint32_t buttons;         // JP_BUTTON_* bits
    uint8_t  lx, ly, rx, ry;  // 0..255, 128 = center, Y grows downwards
    uint8_t  battery;         // percent, 0 = unknown
    bool     charging;
} switch_pro_input_t;

typedef struct {
    uint8_t ack;
    uint8_t subcommand;
    uint8_t len;
    uint8_t data[SWITCH_PRO_REPORT_LEN - 15];
} switch_pro_reply_t;

typedef struct {
    uint8_t mac[6];          // as printed: mac[0] is the first byte of 7C:BB:8A:..
    bool    streaming;       // host asked for the 0x30 state reports
    uint8_t motion_mode;     // SWITCH_MOTION_*, set by the host
    bool    vibration_enabled;
    uint8_t player_leds;     // raw mask from subcommand 0x30
    uint8_t timer;           // report counter, byte 1 of 0x21 and 0x30

    switch_hd_rumble_t rumble[2];  // left, right
    uint8_t rumble_strength[2];    // what the motors should do now, 0..255
    uint8_t rumble_count;          // changes with every vibration report

    switch_motion_t motion;        // the USB layer adds samples to it

    switch_pro_reply_t replies[SWITCH_PRO_REPLY_SLOTS];
    uint8_t reply_head;
    uint8_t reply_count;
} switch_pro_t;

// Neutral input: nothing pressed, sticks centered.
extern const switch_pro_input_t switch_pro_neutral;

void switch_pro_init(switch_pro_t* s, const uint8_t mac[6]);

// Start of a USB session (after enumeration). Forgets what the previous host
// asked for and queues the identity report.
void switch_pro_connect(switch_pro_t* s);

// One report from the host. report_id is 0 for the interrupt OUT endpoint (the
// id is then data[0]) and non-zero for a control SET_REPORT with the id split off.
void switch_pro_handle_output(switch_pro_t* s, uint8_t report_id,
                              const uint8_t* data, uint16_t len);

// Silence both motors, for a host that has stopped sending.
void switch_pro_stop_rumble(switch_pro_t* s);

// Next report to send. Waiting replies go first, then the state report once the
// host asked for it. Returns false when there is nothing to send.
bool switch_pro_next_report(switch_pro_t* s, const switch_pro_input_t* in,
                            uint8_t out[SWITCH_PRO_REPORT_LEN]);

// Emulated controller flash: factory calibration and colors, 0xFF elsewhere.
uint8_t switch_pro_flash_byte(uint32_t address);

// 8-bit stick axis -> 12-bit value inside the reported calibration.
uint16_t switch_pro_stick_12bit(uint8_t value);

// Address in Nintendo's range, different for every board.
void switch_pro_mac_from_serial(const char* serial_hex, uint8_t mac[6]);

#endif // SWITCH_PRO_PROTO_H
