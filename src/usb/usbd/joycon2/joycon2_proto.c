// joycon2_proto.c - right Joy-Con 2 over USB (see the header)
// SPDX-License-Identifier: Apache-2.0 AND MIT

#include "joycon2_proto.h"
#include "core/buttons.h"
#include <string.h>

#define PRODUCT_ID 0x66, 0x20
#define TYPE_RIGHT 0x01

// Every command: number, direction, transport, subcommand, 0, length, 0, 0, data
#define HEADER_LEN        8
#define DIRECTION_REQUEST 0x91
#define DIRECTION_REPLY   0x01
#define TRANSPORT_USB     0x00
#define ACK               0xF8

enum {
    CMD_NFC         = 0x01,
    CMD_FLASH       = 0x02,
    CMD_INIT        = 0x03,
    CMD_07          = 0x07,
    CMD_CHARGE_GRIP = 0x08,
    CMD_PLAYER_LEDS = 0x09,
    CMD_VIBRATION   = 0x0A,
    CMD_BATTERY     = 0x0B,
    CMD_FEATURES    = 0x0C,
    CMD_UPDATE      = 0x0D,  // new firmware for the controller: never answered, so it fails at once
    CMD_VERSION     = 0x10,
    CMD_11          = 0x11,
    CMD_JOYCON      = 0x13,  // only for a Joy-Con 2: without a reply the console stops its setup
    CMD_PAIRING     = 0x15,
    CMD_16          = 0x16,
    CMD_18          = 0x18,
};

#define ALL_FEATURES 0x37

// ============================================================================
// FLASH
// ============================================================================

#define FACTORY_ADDRESS     0x13000
#define FACTORY_SERIAL      8   // the last digits
#define FACTORY_SERIAL_LEN  6

static const uint8_t factory_data[] = {
    0x01, 0x00,
    'H', 'E', 'J', '1', '0', '0', '0', '0', '3', '1', '4', '3', '7', '2', 0x00, 0x00,
    0x7E, 0x05, PRODUCT_ID,
    0x01, 0x08, 0x02,
    0x32, 0x32, 0x32,  // body
    0xAA, 0xAA, 0xAA,  // buttons
    0xFF, 0x8C, 0x5F,  // highlight
    0x32, 0x32, 0x32,  // grip
};

// Calibration of a right Joy-Con 2
static const uint8_t flash_13040[] = {
    0x57, 0x96, 0xcc, 0x41, 0x73, 0x1c, 0x39, 0x3c, 0xe5, 0x44, 0x04, 0xbb, 0xb7, 0x2a, 0x65, 0x3b,
};
static const uint8_t flash_13060[] = { 0x5a, 0x09, 0x00, 0x00 };
static const uint8_t flash_13080[] = {
    0x02, 0xac, 0xca, 0xaa, 0x53, 0x35, 0x55, 0x93, 0x30, 0x09, 0x93, 0x30, 0x09, 0xd2, 0x20, 0x0d,
    0xd2, 0x20, 0x0d, 0xcc, 0xac, 0xd9, 0xcc, 0xac, 0xd9, 0xd4, 0x42, 0x2d, 0xd4, 0x42, 0x2d, 0x8f,
    0xf4, 0x48, 0x8f, 0xf4, 0x48, 0x0f, 0xff, 0xff, 0x0b, 0xc8, 0x7c, 0x8b, 0x54, 0x4d, 0xb2, 0x24,
    0x49,
};
static const uint8_t flash_13100[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1a, 0x25, 0x1d, 0x41,
    0x42, 0x71, 0x2d, 0xbd, 0xf5, 0x31, 0x3d, 0x3e,
};
static const uint8_t flash_13140[] = { 0x00, 0xd7, 0xa3, 0xbc, 0x41, 0xd7, 0xa3, 0xbc, 0x41 };

// The stick calibration inside flash_13080, at 0x28: centre, way up, way down
#define STICK_X_CENTER 0x80B
#define STICK_Y_CENTER 0x7CC
#define STICK_X_ABOVE  0x48B
#define STICK_Y_ABOVE  0x4D5
#define STICK_X_BELOW  0x4B2
#define STICK_Y_BELOW  0x492

static void make_factory_data(const joycon2_t* s, uint8_t out[sizeof(factory_data)])
{
    memcpy(out, factory_data, sizeof(factory_data));
    for (int i = 0; i < FACTORY_SERIAL_LEN; i++) {
        uint8_t nibble = (s->address[3 + i / 2] >> (i % 2 ? 0 : 4)) & 0x0F;
        out[2 + FACTORY_SERIAL + i] = (uint8_t)('0' + nibble % 10);
    }
}

static void overlay(uint8_t* out, uint32_t address, uint8_t len, uint32_t at, const uint8_t* block, uint8_t block_len)
{
    for (uint8_t i = 0; i < len; i++) {
        uint32_t offset = address + i - at;
        if (offset < block_len) out[i] = block[offset];
    }
}

static void read_flash(const joycon2_t* s, uint32_t address, uint8_t* out, uint8_t len)
{
    uint8_t factory[sizeof(factory_data)];
    make_factory_data(s, factory);
    memset(out, 0xFF, len);
    overlay(out, address, len, FACTORY_ADDRESS, factory, sizeof(factory));
    overlay(out, address, len, 0x13040, flash_13040, sizeof(flash_13040));
    overlay(out, address, len, 0x13060, flash_13060, sizeof(flash_13060));
    overlay(out, address, len, 0x13080, flash_13080, sizeof(flash_13080));
    overlay(out, address, len, 0x13100, flash_13100, sizeof(flash_13100));
    overlay(out, address, len, 0x13140, flash_13140, sizeof(flash_13140));
}

// ============================================================================
// PAIRING
// ============================================================================

static const uint8_t sbox[256] = {
    0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5, 0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
    0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0, 0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
    0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc, 0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
    0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a, 0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
    0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0, 0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
    0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b, 0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
    0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85, 0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
    0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5, 0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
    0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17, 0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
    0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88, 0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
    0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c, 0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
    0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9, 0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
    0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6, 0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
    0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e, 0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
    0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94, 0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
    0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68, 0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
};

void joycon2_aes128(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t k[16], s[16], round = 0x01;
    memcpy(k, key, 16);
    for (int i = 0; i < 16; i++) s[i] = in[i] ^ k[i];
    for (int r = 1; r <= 10; r++) {
        uint8_t t[16];
        for (int i = 0; i < 16; i++) t[i] = sbox[s[(i * 5) % 16]];  // bytes and rows
        if (r < 10) {
            for (int c = 0; c < 16; c += 4) {
                uint8_t all = t[c] ^ t[c + 1] ^ t[c + 2] ^ t[c + 3], first = t[c];
                for (int i = 0; i < 4; i++) {
                    uint8_t pair = t[c + i] ^ (i == 3 ? first : t[c + i + 1]);
                    s[c + i] = (uint8_t)(t[c + i] ^ all ^ (uint8_t)((pair << 1) ^ (pair & 0x80 ? 0x1B : 0)));
                }
            }
        } else {
            memcpy(s, t, 16);
        }
        k[0] ^= sbox[k[13]] ^ round;
        k[1] ^= sbox[k[14]];
        k[2] ^= sbox[k[15]];
        k[3] ^= sbox[k[12]];
        for (int i = 4; i < 16; i++) k[i] ^= k[i - 4];
        round = (uint8_t)((round << 1) ^ (round & 0x80 ? 0x1B : 0));
        for (int i = 0; i < 16; i++) s[i] ^= k[i];
    }
    memcpy(out, s, 16);
}

// The controller's half of the link key, the same in every controller
static const uint8_t key_half[16] = {
    0x5C, 0xF6, 0xEE, 0x79, 0x2C, 0xDF, 0x05, 0xE1, 0xBA, 0x2B, 0x63, 0x25, 0xC4, 0x1A, 0x5F, 0x10,
};

// Numbers travel with their last byte first
static void reverse(uint8_t* out, const uint8_t* in, int len)
{
    for (int i = 0; i < len; i++) out[i] = in[len - 1 - i];
}

// Returns the length of the data
static uint16_t pairing(joycon2_t* s, uint8_t sub, const uint8_t* arg, uint8_t* data)
{
    data[0] = 0x01;
    switch (sub) {
        case 0x01:  // addresses
            data[1] = 0x04;
            data[2] = 0x01;
            reverse(&data[3], s->address, 6);
            return 9;
        case 0x04:  // halves of the key
            for (int i = 0; i < 16; i++) s->link_key[i] = arg[16 - i] ^ key_half[15 - i];
            memcpy(&data[1], key_half, 16);
            return 17;
        case 0x02: {  // prove that we have it
            uint8_t challenge[16];
            reverse(challenge, &arg[1], 16);
            joycon2_aes128(s->link_key, challenge, &data[1]);
            return 17;
        }
        case 0x03:
            return 1;
        default:
            return 0;
    }
}

// ============================================================================
// COMMANDS
// ============================================================================

#define REPLY(...) do { \
    static const uint8_t bytes[] = { __VA_ARGS__ }; \
    memcpy(data, bytes, sizeof(bytes)); \
    return sizeof(bytes); \
} while (0)

static uint16_t features(joycon2_t* s, uint8_t sub, const uint8_t* arg, uint8_t* data)
{
    uint8_t flags = arg[0];
    switch (sub) {
        case 0x01:  // what can each of them do
            if (flags & 0x01) data[4] = 0x07;
            if (flags & 0x02) data[5] = 0x07;
            if (flags & 0x04) data[6] = 0x03;
            if (flags & 0x80) data[7] = 0x03;
            if (flags & 0x10) data[8] = 0x03;
            if (flags & 0x20) data[9] = 0x03;
            return 12;
        case 0x02:  // only these may be switched on
            if (!s->host_chose) s->features = 0;
            s->host_chose = true;
            s->feature_mask = flags;
            s->features &= flags;
            if ((flags & 0x03) == 0x03) s->reports_on = true;
            return 4;
        case 0x03:
            s->host_chose = true;
            s->feature_mask = 0;
            s->features = 0;
            s->reports_on = false;
            return 4;
        case 0x04:
            if (s->host_chose) s->features |= flags & s->feature_mask;
            return 4;
        case 0x05:
            if (s->host_chose) s->features &= (uint8_t)~flags;
            return 4;
        case 0x06:  // settings of a feature
            data[4] = arg[4] ? arg[4] : 0x02;
            data[9] = arg[8] == 0x8A ? 0x76 : 0x50;
            return 40;
        default:
            return 0;
    }
}

// Fills data (zeroed before) and returns its length
static uint16_t answer(joycon2_t* s, uint8_t command, uint8_t sub, const uint8_t* arg, uint8_t* data)
{
    switch (command) {
        case CMD_NFC:
            if (sub == 0x0C) REPLY(0x61, 0x12, 0x50, 0x10);
            if (sub == 0x05) {
                static const uint8_t state[] = { 0x09, 0x00, 0x00, 0x00, 0x01, 0x01, 0x02, 0x00, 0x07 };
                memcpy(data, state, sizeof(state));
                return 61;
            }
            return 0;
        case CMD_FLASH:
            if (sub == 0x01 || sub == 0x04) {
                // The first of the two carries no length: always a block of 0x40
                uint8_t len = sub == 0x01 ? 0x40 : arg[0] > 0x50 ? 0x50 : arg[0];
                uint32_t address = arg[4] | (uint32_t)arg[5] << 8 | (uint32_t)arg[6] << 16 | (uint32_t)arg[7] << 24;
                data[0] = len;
                memcpy(&data[4], &arg[4], 4);
                read_flash(s, address, &data[8], len);
                return (uint16_t)(8 + len);
            }
            if (sub == 0x02) {  // write: accepted and forgotten
                memcpy(data, arg, 8);
                return 8;
            }
            if (sub == 0x03) return 4;
            if (sub == 0x05) {
                memcpy(&data[4], &arg[4], 4);
                return 8;
            }
            return 0;
        case CMD_INIT:
            if (sub == 0x07) reverse(s->link_key, &arg[6], 16);
            if (sub == 0x0D) {
                s->reports_on = true;
                REPLY(0x01, 0x00, 0x00, 0x00);
            }
            if (sub == 0x0F) REPLY(0x05, 0x00, 0x00, 0x00);
            return 0;
        case CMD_07:
            return sub == 0x01 ? 1 : 0;
        case CMD_CHARGE_GRIP:
            if (sub == 0x01 || sub == 0x03) {
                static const uint8_t grip[] = {
                    0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
                    'H', 'E', 'J', '7', '1', '0', '0', '1', '1', '2', '1', '2', '4', '7', 0x00, 0x00,
                    0x7E, 0x05, PRODUCT_ID, 0x01, 0x06, 0x01,
                };
                uint16_t len = sub == 0x01 ? 36 : 68;
                memset(data, 0xFF, len);
                memcpy(data, grip, sizeof(grip));
                return len;
            }
            return 0;
        case CMD_VIBRATION:
            data[0] = arg[0];
            return sub == 0x02 ? 4 : 0;
        case CMD_BATTERY:
            if (sub == 0x03) REPLY(0xA5, 0x0E, 0x00, 0x00);
            if (sub == 0x04) REPLY(0x34, 0x00, 0x83, 0x00);
            if (sub == 0x06) REPLY(0x11, 0x00, 0x00, 0x00);
            return 0;
        case CMD_FEATURES:
            return features(s, sub, arg, data);
        case CMD_VERSION:
            if (sub == 0x01) REPLY(0x02, 0x01, 0x04, TYPE_RIGHT, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x02, 0x03, 0x00);
            return 0;
        case CMD_11:
            if (sub == 0x01) REPLY(0x01, 0x00, 0x00, 0x00);
            if (sub == 0x03) REPLY(0x01, 0x20, 0x03, 0x00, 0x00, 0x0a, 0xe8, 0x1c, 0x3b, 0x79, 0x7d, 0x8b, 0x3a, 0x0a, 0xe8,
                                   0x9c, 0x42, 0x58, 0xa0, 0x0b, 0x42, 0x0a, 0xe8, 0x9c, 0x41, 0x58, 0xa0, 0x0b, 0x41);
            return 0;
        case CMD_JOYCON:
            if (sub == 0x01) REPLY(0x01, 0x00, 0x00, 0x00);
            if (sub == 0x02) REPLY(0x01, 0x00, 0x00, 0x00, 0xC3, 0x09, 0xC3, 0x09);
            if (sub == 0x03) REPLY(0x01, 0x00, 0x00, 0x00, 0x6A, 0x6A, 0x00, 0x00);
            return 0;
        case CMD_PAIRING:
            return pairing(s, sub, arg, data);
        case CMD_16:
            if (sub == 0x01) REPLY(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x7C, 0x06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            return 0;
        case CMD_18:
            if (sub == 0x01) REPLY(0x00, 0x00, 0x40, 0xF0, 0x00, 0x00, 0x60, 0x00);
            data[0] = arg[0];
            return sub == 0x03 ? 1 : 0;
        default:  // CMD_PLAYER_LEDS and all others: received, nothing to say
            return 0;
    }
}

uint16_t joycon2_command(joycon2_t* s, const uint8_t* data, uint16_t len, uint8_t reply[JOYCON2_REPLY_MAX])
{
    if (len < 4 || data[1] != DIRECTION_REQUEST || data[2] != TRANSPORT_USB || data[0] == CMD_UPDATE) return 0;
    uint8_t request[JOYCON2_COMMAND_LEN] = { 0 };
    memcpy(request, data, len < sizeof(request) ? len : sizeof(request));

    memset(reply, 0, JOYCON2_REPLY_MAX);
    uint16_t answer_len = answer(s, request[0], request[3], &request[HEADER_LEN], &reply[HEADER_LEN]);
    memset(reply, 0, HEADER_LEN);
    reply[0] = request[0];
    reply[1] = DIRECTION_REPLY;
    reply[2] = TRANSPORT_USB;
    reply[3] = request[3];
    reply[5] = ACK;
    return (uint16_t)(HEADER_LEN + answer_len);
}

uint16_t joycon2_request(const joycon2_t* s, uint8_t request, uint8_t out[64])
{
    if (request == JOYCON2_REQUEST_DEVICE_INFO) {
        static const uint8_t info[10] = { 0x02, 0x01, 0x04, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x02, 0x03 };
        memcpy(out, info, sizeof(info));
        reverse(&out[sizeof(info)], s->address, 6);
        return sizeof(info) + 6;
    }
    if (request == JOYCON2_REQUEST_FACTORY_DATA) {
        memset(out, 0xFF, 64);
        make_factory_data(s, out);
        return 64;
    }
    return 0;
}

// ============================================================================
// REPORT
// ============================================================================

#define STATUS_WIRED    0x25  // power from outside, battery 9 of 9
#define ALWAYS_4        0x07
#define ALWAYS_8        0x38
#define ON_SURFACE      0x16
#define LIFTED          0xFF
#define LIFTED_US       3000000  // after connecting the mouse is in the air first

#define REPORT_MOUSE    9
#define REPORT_SURFACE  13
#define REPORT_MOTION   15    // length, then the data

// The data are packed in a way nobody has published, so these are two samples from a real
// Joy-Con 2: one held still, one lying on the table as a mouse. The console leaves mouse
// mode when they show a turn, so the second one stays as long as the mouse is on the table.
#define MOTION_TICK_US  1250
#define MOTION_MOST     36
#define MOTION_FORMAT   0x0C
static const uint8_t motion_still[26] = {
    0x00, 0x22, 0x61, 0xFE, 0x01, 0x10, 0xD2, 0x1B, 0x01, 0x55, 0x74, 0x80, 0x68,
    0x2B, 0x77, 0x06, 0x70, 0x8F, 0xA0, 0xF3, 0x60, 0xEF, 0x3F, 0x08, 0xE0, 0x03,
};
static const uint8_t motion_on_table[26] = {
    0x03, 0x14, 0x99, 0xA1, 0x00, 0x82, 0xF3, 0xD2, 0x01, 0xE5, 0x22, 0x6F, 0x10,
    0xB8, 0xBE, 0x0F, 0x8E, 0xC8, 0x99, 0xFE, 0x9C, 0xF8, 0x56, 0xFF, 0x00, 0x04,
};

static uint16_t stick(uint8_t v, uint16_t center, uint16_t above, uint16_t below)
{
    int32_t offset = v - 128;
    return (uint16_t)(center + (offset > 0 ? offset * above / 127 : offset * below / 128));
}

// The host takes a single Joy-Con for one that is held sideways, with SL and SR on top.
// So its left side is up: the buttons and the stick are turned to match the positions.
static void sideways(const joycon2_input_t* in, uint8_t* out)
{
    static const struct { uint32_t from; uint8_t byte, bit; } map[] = {
        { JP_BUTTON_B1, 0, 0x02 },  // bottom: A
        { JP_BUTTON_B2, 0, 0x08 },  // right:  X
        { JP_BUTTON_B3, 0, 0x01 },  // left:   B
        { JP_BUTTON_B4, 0, 0x04 },  // top:    Y
        { JP_BUTTON_L2, 0, 0x10 },  // R, the left button of the mouse
        { JP_BUTTON_R2, 0, 0x20 },  // ZR, its right button
        { JP_BUTTON_S2, 0, 0x40 },  // plus
        { JP_BUTTON_L3, 0, 0x80 },
        { JP_BUTTON_R3, 0, 0x80 },
        { JP_BUTTON_A1, 1, 0x01 },  // home
        { JP_BUTTON_R1, 1, 0x40 },  // SR
        { JP_BUTTON_L1, 1, 0x80 },  // SL
    };
    for (unsigned i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
        if (in->buttons & map[i].from) out[2 + map[i].byte] |= map[i].bit;
    }

    // No D-pad on this half: it pushes the stick
    uint8_t x = in->x, y = in->y;
    if (in->buttons & JP_BUTTON_DL) x = 0;
    if (in->buttons & JP_BUTTON_DR) x = 255;
    if (in->buttons & JP_BUTTON_DU) y = 0;
    if (in->buttons & JP_BUTTON_DD) y = 255;
    uint16_t turned_x = stick(y, STICK_X_CENTER, STICK_X_ABOVE, STICK_X_BELOW);
    uint16_t turned_y = stick(x, STICK_Y_CENTER, STICK_Y_ABOVE, STICK_Y_BELOW);
    out[5] = (uint8_t)turned_x;
    out[6] = (uint8_t)((turned_x >> 8) | (turned_y << 4));
    out[7] = (uint8_t)(turned_y >> 4);
}

static void motion(joycon2_t* s, bool on_surface, uint32_t now_us, uint8_t* out)
{
    uint32_t passed = now_us - s->motion_us + s->motion_rest_us;
    uint32_t ticks = passed / MOTION_TICK_US;
    s->motion_rest_us = passed % MOTION_TICK_US;
    if (ticks < 1) ticks = 1;
    if (ticks > MOTION_MOST) ticks = MOTION_MOST;
    s->motion_us = now_us;
    s->motion_ticks = (uint16_t)((s->motion_ticks + ticks) & 0x0FFF);

    out[0] = 4 + sizeof(motion_still);
    out[1] = (uint8_t)s->motion_ticks;
    out[2] = (uint8_t)((s->motion_ticks >> 8) | (ticks << 4));
    out[3] = (uint8_t)(ticks >> 4);
    out[4] = MOTION_FORMAT;
    memcpy(&out[5], on_surface ? motion_on_table : motion_still, sizeof(motion_still));
}

void joycon2_report(joycon2_t* s, const joycon2_input_t* in, uint32_t now_us, uint8_t out[JOYCON2_REPORT_LEN])
{
    bool first = !s->started;
    if (first) {
        s->started = true;
        s->started_us = now_us;
        s->motion_us = now_us;
    }
    if (now_us - s->started_us >= LIFTED_US) s->settled = true;

    memset(out, 0, JOYCON2_REPORT_LEN);
    out[0] = s->counter++;
    out[1] = STATUS_WIRED;
    sideways(in, out);
    out[4] = ALWAYS_4;
    out[8] = ALWAYS_8;

    bool on_surface = in->on_surface && s->settled && (s->features & JOYCON2_FEATURE_MOUSE);
    out[REPORT_SURFACE] = on_surface ? ON_SURFACE : LIFTED;
    if (on_surface) {
        out[REPORT_MOUSE + 0] = (uint8_t)in->dx;
        out[REPORT_MOUSE + 1] = (uint8_t)((uint16_t)in->dx >> 8);
        out[REPORT_MOUSE + 2] = (uint8_t)in->dy;
        out[REPORT_MOUSE + 3] = (uint8_t)((uint16_t)in->dy >> 8);
    }
    if (!first && (s->features & JOYCON2_FEATURE_MOTION)) motion(s, on_surface, now_us, &out[REPORT_MOTION]);
}

// ============================================================================
// STATE
// ============================================================================

void joycon2_connect(joycon2_t* s)
{
    uint8_t address[6];
    memcpy(address, s->address, sizeof(address));
    memset(s, 0, sizeof(*s));
    memcpy(s->address, address, sizeof(address));
    s->reports_on = true;
    s->feature_mask = ALL_FEATURES;
    s->features = ALL_FEATURES;
}

void joycon2_init(joycon2_t* s, const uint8_t address[6])
{
    memcpy(s->address, address, 6);
    joycon2_connect(s);
}

bool joycon2_mouse_wanted(const joycon2_t* s)
{
    return s->host_chose && (s->features & JOYCON2_FEATURE_MOUSE);
}
