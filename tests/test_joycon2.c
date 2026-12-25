// test_joycon2.c - PC tests for src/usb/usbd/joycon2/joycon2_proto.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "joycon2_proto.h"
#include "core/buttons.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

static const uint8_t address[6] = { 0x7C, 0xBB, 0x8A, 0x12, 0x34, 0x56 };
static joycon2_t joycon;
static uint8_t reply[JOYCON2_REPLY_MAX];
static uint16_t reply_len;

// A list of bytes and its length
#define BYTES(...) (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ })

// Sends a command and checks the header of the reply
static void send(uint8_t command, uint8_t sub, const uint8_t* arg, uint8_t len)
{
    uint8_t request[JOYCON2_COMMAND_LEN] = { command, 0x91, 0x00, sub, 0x00, len };
    if (len) memcpy(&request[8], arg, len);
    memset(reply, 0xEE, sizeof(reply));
    reply_len = joycon2_command(&joycon, request, (uint16_t)(8 + len), reply);
    CHECK(reply_len >= 8);
    CHECK(!memcmp(reply, ((uint8_t[]){ command, 0x01, 0x00, sub, 0x00, 0xF8, 0x00, 0x00 }), 8));
}

static bool data_is(const uint8_t* expected, uint16_t len)
{
    return reply_len == 8 + len && !memcmp(&reply[8], expected, len);
}

static void test_aes(void)
{
    // FIPS-197, appendix C.1 and appendix B
    static const struct { uint8_t key[16], in[16], out[16]; } examples[] = {
        { { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f },
          { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff },
          { 0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a } },
        { { 0x2b, 0x7e, 0x15, 0x16, 0x28, 0xae, 0xd2, 0xa6, 0xab, 0xf7, 0x15, 0x88, 0x09, 0xcf, 0x4f, 0x3c },
          { 0x32, 0x43, 0xf6, 0xa8, 0x88, 0x5a, 0x30, 0x8d, 0x31, 0x31, 0x98, 0xa2, 0xe0, 0x37, 0x07, 0x34 },
          { 0x39, 0x25, 0x84, 0x1d, 0x02, 0xdc, 0x09, 0xfb, 0xdc, 0x11, 0x85, 0x97, 0x19, 0x6a, 0x0b, 0x32 } },
    };
    for (int i = 0; i < 2; i++) {
        uint8_t out[16];
        joycon2_aes128(examples[i].key, examples[i].in, out);
        CHECK(!memcmp(out, examples[i].out, 16));
    }
}

static void test_identity(void)
{
    // Factory data: product 2066, right, colours
    send(0x02, 0x01, BYTES(0, 0, 0, 0, 0x00, 0x30, 0x01, 0x00));
    CHECK(reply_len == 8 + 8 + 0x40);
    CHECK(reply[8] == 0x40 && reply[12] == 0x00 && reply[13] == 0x30 && reply[14] == 0x01);
    const uint8_t* flash = &reply[16];
    CHECK(!memcmp(&flash[2], "HEJ10000", 8));
    for (int i = 10; i < 16; i++) CHECK(flash[i] >= '0' && flash[i] <= '9');
    CHECK(!memcmp(&flash[0x12], ((uint8_t[]){ 0x7E, 0x05, 0x66, 0x20, 0x01, 0x08, 0x02, 0x32, 0x32, 0x32 }), 10));
    for (int i = 0x25; i < 0x40; i++) CHECK(flash[i] == 0xFF);

    // The same data outside of the commands
    uint8_t out[64];
    CHECK(joycon2_request(&joycon, JOYCON2_REQUEST_FACTORY_DATA, out) == 64);
    CHECK(!memcmp(out, flash, 64));
    CHECK(joycon2_request(&joycon, JOYCON2_REQUEST_DEVICE_INFO, out) == 16);
    CHECK(!memcmp(&out[10], ((uint8_t[]){ 0x56, 0x34, 0x12, 0x8A, 0xBB, 0x7C }), 6));
    CHECK(joycon2_request(&joycon, 0x01, out) == 0);

    // Stick calibration, nothing written by the user, reads across blocks and over the end
    send(0x02, 0x04, BYTES(0x09, 0x7E, 0, 0, 0xA8, 0x30, 0x01, 0x00));
    CHECK(!memcmp(&reply[16], ((uint8_t[]){ 0x0B, 0xC8, 0x7C, 0x8B, 0x54, 0x4D, 0xB2, 0x24, 0x49 }), 9));
    send(0x02, 0x04, BYTES(0x40, 0x7E, 0, 0, 0x40, 0xC0, 0x1F, 0x00));
    for (int i = 0; i < 0x40; i++) CHECK(reply[16 + i] == 0xFF);
    send(0x02, 0x04, BYTES(0xFF, 0x7E, 0, 0, 0x30, 0x30, 0x01, 0x00));
    CHECK(reply_len == JOYCON2_REPLY_MAX && reply[8] == 0x50);
    CHECK(reply[16 + 15] == 0xFF && reply[16 + 16] == 0x57 && reply[16 + 32] == 0xFF);
    send(0x02, 0x04, BYTES(0x40, 0x7E, 0, 0, 0xF0, 0xFF, 0xFF, 0xFF));
    for (int i = 0; i < 0x40; i++) CHECK(reply[16 + i] == 0xFF);

    send(0x10, 0x01, NULL, 0);
    CHECK(data_is(BYTES(0x02, 0x01, 0x04, 0x01, 0x0C, 0, 0, 0, 0, 0x02, 0x03, 0)));
    send(0x13, 0x01, NULL, 0);
    CHECK(data_is(BYTES(0x01, 0, 0, 0)));
    send(0x08, 0x03, NULL, 0);
    CHECK(reply_len == 8 + 68 && reply[8 + 24] == 0x66 && reply[8 + 25] == 0x20 && reply[8 + 67] == 0xFF);
    send(0x09, 0x07, BYTES(0x01, 0, 0, 0, 0, 0, 0, 0));
    CHECK(reply_len == 8);
}

static void test_commands_not_for_us(void)
{
    uint8_t update[16] = { 0x0D, 0x91, 0x00, 0x01 };  // new firmware
    CHECK(joycon2_command(&joycon, update, 16, reply) == 0);
    uint8_t answer[16] = { 0x03, 0x01, 0x00, 0x0D };
    CHECK(joycon2_command(&joycon, answer, 16, reply) == 0);
    uint8_t radio[16] = { 0x03, 0x91, 0x01, 0x0D };
    CHECK(joycon2_command(&joycon, radio, 16, reply) == 0);
    uint8_t cut[3] = { 0x03, 0x91, 0x00 };
    CHECK(joycon2_command(&joycon, cut, 3, reply) == 0);

    // All others get some reply that fits, whatever they carry
    for (int command = 0; command < 256; command++) {
        if (command == 0x0D) continue;
        for (int sub = 0; sub < 256; sub++) {
            uint8_t request[JOYCON2_COMMAND_LEN];
            memset(request, command ^ sub, sizeof(request));
            request[0] = (uint8_t)command;
            request[1] = 0x91;
            request[2] = 0x00;
            request[3] = (uint8_t)sub;
            uint16_t len = joycon2_command(&joycon, request, 4 + (command * 7 + sub) % 61, reply);
            CHECK(len >= 8 && len <= JOYCON2_REPLY_MAX);
        }
    }
    joycon2_connect(&joycon);
}

// The host's side of the pairing, written from the description in
// ndeadly/switch2_controller_research, all numbers with their last byte first
static void test_pairing(void)
{
    uint8_t host_half[16], challenge[16], message[17] = { 0 };
    for (int i = 0; i < 16; i++) {
        host_half[i] = (uint8_t)(i * 37 + 5);
        challenge[i] = (uint8_t)(200 - i * 11);
    }
    send(0x15, 0x01, BYTES(0x00, 0x02, 1, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6));
    CHECK(data_is(BYTES(0x01, 0x04, 0x01, 0x56, 0x34, 0x12, 0x8A, 0xBB, 0x7C)));

    memcpy(&message[1], host_half, 16);
    send(0x15, 0x04, message, 17);
    CHECK(reply_len == 8 + 17 && reply[8] == 0x01);
    uint8_t key[16];
    for (int i = 0; i < 16; i++) key[15 - i] = host_half[i] ^ reply[9 + i];

    memcpy(&message[1], challenge, 16);
    send(0x15, 0x02, message, 17);
    uint8_t turned[16], expected[16];
    for (int i = 0; i < 16; i++) turned[i] = challenge[15 - i];
    joycon2_aes128(key, turned, expected);
    CHECK(reply_len == 8 + 17 && reply[8] == 0x01 && !memcmp(&reply[9], expected, 16));

    send(0x15, 0x03, BYTES(0x00));
    CHECK(data_is(BYTES(0x01)));
}

static joycon2_input_t input;
static uint32_t now;
static uint8_t out[JOYCON2_REPORT_LEN];

static void report(void)
{
    now += 4000;
    memset(out, 0xEE, sizeof(out));
    joycon2_report(&joycon, &input, now, out);
}

static void start(void)
{
    joycon2_connect(&joycon);
    input = (joycon2_input_t){ .x = 128, .y = 128 };
    now += 1000000;
}

static uint16_t raw_x(void) { return (uint16_t)(out[5] | (out[6] & 0x0F) << 8); }
static uint16_t raw_y(void) { return (uint16_t)(out[6] >> 4 | out[7] << 4); }

static void test_report(void)
{
    start();
    report();
    CHECK(out[0] == 0 && out[1] == 0x25 && out[2] == 0 && out[3] == 0 && out[4] == 0x07 && out[8] == 0x38);
    CHECK(raw_x() == 0x80B && raw_y() == 0x7CC);
    for (int i = 9; i < 13; i++) CHECK(out[i] == 0);
    CHECK(out[13] == 0xFF && out[14] == 0 && out[15] == 0);  // no motion in the first one
    report();
    CHECK(out[0] == 1 && out[15] == 30);

    static const struct { uint32_t button; uint8_t first, second; } map[] = {
        { JP_BUTTON_B1, 0x02, 0 }, { JP_BUTTON_B2, 0x08, 0 }, { JP_BUTTON_B3, 0x01, 0 }, { JP_BUTTON_B4, 0x04, 0 },
        { JP_BUTTON_L2, 0x10, 0 }, { JP_BUTTON_R2, 0x20, 0 }, { JP_BUTTON_S2, 0x40, 0 }, { JP_BUTTON_L3, 0x80, 0 },
        { JP_BUTTON_R3, 0x80, 0 }, { JP_BUTTON_L1, 0, 0x80 }, { JP_BUTTON_R1, 0, 0x40 }, { JP_BUTTON_A1, 0, 0x01 },
        { JP_BUTTON_S1, 0, 0 },    { JP_BUTTON_A2, 0, 0 },
    };
    for (unsigned i = 0; i < sizeof(map) / sizeof(map[0]); i++) {
        input.buttons = map[i].button;
        report();
        CHECK(out[2] == map[i].first && out[3] == map[i].second);
    }

    // Held sideways: up = its left, right = its up. The ends are those of the calibration.
    static const struct { uint32_t button; uint8_t x, y; uint16_t raw_x, raw_y; } sticks[] = {
        { JP_BUTTON_DU, 128, 0, 0x80B - 0x4B2, 0x7CC }, { JP_BUTTON_DD, 128, 255, 0x80B + 0x48B, 0x7CC },
        { JP_BUTTON_DL, 0, 128, 0x80B, 0x7CC - 0x492 }, { JP_BUTTON_DR, 255, 128, 0x80B, 0x7CC + 0x4D5 },
    };
    for (int i = 0; i < 4; i++) {
        input = (joycon2_input_t){ .x = sticks[i].x, .y = sticks[i].y };
        report();
        CHECK(raw_x() == sticks[i].raw_x && raw_y() == sticks[i].raw_y);
        input = (joycon2_input_t){ .x = 128, .y = 128, .buttons = sticks[i].button };
        report();
        CHECK(raw_x() == sticks[i].raw_x && raw_y() == sticks[i].raw_y);
    }
}

static void test_features(void)
{
    // For a PC all is on at once, but the host has not asked for the mouse
    start();
    CHECK(joycon.reports_on && !joycon2_mouse_wanted(&joycon));
    for (int i = 0; i < 800; i++) report();
    input.on_surface = true;
    input.dx = 5;
    report();
    CHECK(out[13] == 0x16 && out[9] == 5 && out[15] == 30);

    // What they can do, by libjoycon2 and ndeadly
    send(0x0C, 0x01, BYTES(0xFF, 0, 0, 0));
    CHECK(data_is(BYTES(0, 0, 0, 0, 7, 7, 3, 3, 3, 3, 0, 0)));

    // The mask switches everything off until it is switched on
    send(0x0C, 0x02, BYTES(0x37, 0, 0, 0));
    CHECK(data_is(BYTES(0, 0, 0, 0)) && joycon.reports_on && !joycon2_mouse_wanted(&joycon));
    report();
    CHECK(out[13] == 0xFF && out[9] == 0 && out[15] == 0);
    send(0x0C, 0x04, BYTES(0x07, 0, 0, 0));
    report();
    CHECK(out[13] == 0xFF && out[9] == 0 && out[15] == 30);
    send(0x0C, 0x04, BYTES(0x10, 0, 0, 0));
    CHECK(joycon2_mouse_wanted(&joycon));
    report();
    CHECK(out[13] == 0x16 && out[9] == 5 && out[15] == 30);
    send(0x0C, 0x05, BYTES(0x10, 0, 0, 0));
    CHECK(!joycon2_mouse_wanted(&joycon));
    report();
    CHECK(out[13] == 0xFF && out[15] == 30);

    // Not in the mask: stays off
    send(0x0C, 0x02, BYTES(0x07, 0, 0, 0));
    send(0x0C, 0x04, BYTES(0x37, 0, 0, 0));
    CHECK(!joycon2_mouse_wanted(&joycon));
    send(0x0C, 0x03, BYTES(0, 0, 0, 0));
    CHECK(!joycon.reports_on);
    send(0x03, 0x0D, BYTES(1, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF));
    CHECK(data_is(BYTES(1, 0, 0, 0)) && joycon.reports_on);

    send(0x0C, 0x06, BYTES(0x10, 0, 0, 0, 0x03, 0, 0, 0, 0x8A));
    CHECK(reply_len == 48 && reply[12] == 0x03 && reply[16] == 0 && reply[17] == 0x76);
    send(0x0C, 0x06, BYTES(0x10, 0, 0, 0, 0, 0, 0, 0, 0));
    CHECK(reply_len == 48 && reply[12] == 0x02 && reply[17] == 0x50);

    // A new connection starts from the beginning
    joycon2_connect(&joycon);
    CHECK(joycon.reports_on && !joycon.host_chose && !memcmp(joycon.address, address, 6));
}

static void test_mouse(void)
{
    start();
    input.on_surface = true;
    input.dx = 300;
    input.dy = -2;
    report();
    uint32_t began = now;
    while (now - began < 2996000) {
        CHECK(out[13] == 0xFF && out[9] == 0 && out[10] == 0 && out[11] == 0 && out[12] == 0);
        report();
    }
    report();
    CHECK(out[13] == 0x16);
    CHECK(out[9] == 0x2C && out[10] == 0x01 && out[11] == 0xFE && out[12] == 0xFF);
    input.on_surface = false;
    report();
    CHECK(out[13] == 0xFF && out[9] == 0 && out[10] == 0 && out[11] == 0 && out[12] == 0);

    // The clock turns over after 71 minutes, the mouse must not leave the table then
    input.on_surface = true;
    for (int i = 0; i < 5000; i++) {
        now += 996000;
        report();
        CHECK(out[13] == 0x16);
    }
}

static void test_motion(void)
{
    start();
    report();
    // Uneven intervals: the clock inside of the data has to keep up with ours
    uint32_t began = now, seed = 3, sum = 0;
    uint16_t before = 0;
    for (int i = 0; i < 5000; i++) {
        seed = seed * 1103515245u + 12345u;
        now += 1000 + (seed >> 16) % 9000 - 4000 * ((seed >> 16) % 9000 > 4000);
        joycon2_report(&joycon, &input, now, out);
        uint16_t stamp = (uint16_t)(out[16] | (out[17] & 0x0F) << 8);
        uint16_t ticks = (uint16_t)(out[17] >> 4 | out[18] << 4);
        CHECK(out[15] == 30 && out[19] == 0x0C && ticks >= 1 && ticks <= 36);
        CHECK(stamp == ((before + ticks) & 0x0FFF));
        before = stamp;
        sum += ticks;
    }
    int32_t error = (int32_t)(sum * 1250 - (now - began));
    CHECK(error > -1250 && error < 5000 * 250);  // a report within a tick counts as one
    for (int i = 46; i < JOYCON2_REPORT_LEN; i++) CHECK(out[i] == 0);

    start();
    report();
    began = now;
    sum = 0;
    for (int i = 0; i < 10000; i++) {
        report();
        sum += (uint32_t)(out[17] >> 4 | out[18] << 4);
    }
    error = (int32_t)(sum * 1250 - (now - began));
    CHECK(error > -1250 && error <= 0);

    // On the table the data stand still
    uint8_t first[26];
    input.on_surface = true;
    report();
    memcpy(first, &out[20], 26);
    for (int i = 0; i < 100; i++) {
        input.dx = (int16_t)i;
        report();
        CHECK(!memcmp(first, &out[20], 26));
    }
    input.on_surface = false;
    report();
    CHECK(memcmp(first, &out[20], 26) != 0);
}

// Both halves of a pair: every button and stick where it is printed
static void test_pair(void)
{
    static joycon2_t half[2];
    static const uint8_t left_address[6] = { 0x7C, 0xBB, 0x8A, 0x12, 0x34, 0x5E };
    joycon2_init_half(&half[0], address, false);
    joycon2_init_half(&half[1], left_address, true);
    CHECK(!half[0].left && half[0].upright && half[1].left && half[1].upright);
    joycon2_connect(&half[1]);
    CHECK(half[1].left && half[1].upright && !memcmp(half[1].address, left_address, 6));

    uint8_t out[64];
    CHECK(joycon2_request(&half[1], JOYCON2_REQUEST_FACTORY_DATA, out) == 64);
    CHECK(out[0x14] == 0x67 && out[0x15] == 0x20);
    CHECK(joycon2_request(&half[0], JOYCON2_REQUEST_FACTORY_DATA, out) == 64);
    CHECK(out[0x14] == 0x66 && out[0x15] == 0x20);
    CHECK(joycon2_request(&half[1], JOYCON2_REQUEST_DEVICE_INFO, out) == 16 && out[10] == 0x5E);

    // Kind of controller: 0 = left, 1 = right
    uint8_t version[8] = { 0x10, 0x91, 0x00, 0x01, 0, 0, 0, 0 }, answers[2][JOYCON2_REPLY_MAX];
    for (int i = 0; i < 2; i++) CHECK(joycon2_command(&half[i], version, 8, answers[i]) == 20);
    CHECK(answers[1][11] == 0 && answers[0][11] == 1);
    answers[0][11] = 0;
    CHECK(!memcmp(answers[0], answers[1], 20));

    // Bytes 2 and 3 from docs/hid_reports.md of switch2_controller_research
    static const struct { uint32_t button; uint8_t right[2], left[2]; } buttons[] = {
        { JP_BUTTON_B1, { 0x01, 0 }, { 0, 0 } }, { JP_BUTTON_B2, { 0x02, 0 }, { 0, 0 } },
        { JP_BUTTON_B3, { 0x04, 0 }, { 0, 0 } }, { JP_BUTTON_B4, { 0x08, 0 }, { 0, 0 } },
        { JP_BUTTON_R1, { 0x10, 0 }, { 0, 0 } }, { JP_BUTTON_R2, { 0x20, 0 }, { 0, 0 } },
        { JP_BUTTON_S2, { 0x40, 0 }, { 0, 0 } }, { JP_BUTTON_R3, { 0x80, 0 }, { 0, 0 } },
        { JP_BUTTON_A1, { 0, 0x01 }, { 0, 0 } }, { JP_BUTTON_A2, { 0, 0 }, { 0, 0x01 } },
        { JP_BUTTON_DD, { 0, 0 }, { 0x01, 0 } }, { JP_BUTTON_DR, { 0, 0 }, { 0x02, 0 } },
        { JP_BUTTON_DL, { 0, 0 }, { 0x04, 0 } }, { JP_BUTTON_DU, { 0, 0 }, { 0x08, 0 } },
        { JP_BUTTON_L1, { 0, 0 }, { 0x10, 0 } }, { JP_BUTTON_L2, { 0, 0 }, { 0x20, 0 } },
        { JP_BUTTON_S1, { 0, 0 }, { 0x40, 0 } }, { JP_BUTTON_L3, { 0, 0 }, { 0x80, 0 } },
    };
    uint8_t rest[2][3], report[JOYCON2_REPORT_LEN];
    joycon2_input_t in = { .x = 128, .y = 128 };
    for (int i = 0; i < 2; i++) {
        joycon2_report(&half[i], &in, 0, report);
        CHECK(!report[2] && !report[3]);
        memcpy(rest[i], &report[5], 3);
    }
    for (unsigned k = 0; k < sizeof(buttons) / sizeof(buttons[0]); k++) {
        in.buttons = buttons[k].button;
        for (int i = 0; i < 2; i++) {
            joycon2_report(&half[i], &in, 4000, report);
            CHECK(!memcmp(&report[2], i ? buttons[k].left : buttons[k].right, 2));
            CHECK(!memcmp(&report[5], rest[i], 3));  // the D-pad has its own buttons here
        }
    }
    in.buttons = 0;

    // Right and up are the greater values. Each axis moves alone and always the same way.
    for (int i = 0; i < 2; i++) {
        int before_x = -1, before_y = 4096;
        for (int v = 0; v < 256; v++) {
            in.x = (uint8_t)v;
            in.y = 128;
            joycon2_report(&half[i], &in, 8000, report);
            int x = report[5] | (report[6] & 15) << 8, y = report[6] >> 4 | report[7] << 4;
            CHECK(x > before_x && y == (rest[i][1] >> 4 | rest[i][2] << 4));
            before_x = x;
            in.x = 128;
            in.y = (uint8_t)v;
            joycon2_report(&half[i], &in, 8000, report);
            x = report[5] | (report[6] & 15) << 8, y = report[6] >> 4 | report[7] << 4;
            CHECK((v < 2 ? y <= before_y : y < before_y) && x == (rest[i][0] | (rest[i][1] & 15) << 8));
            before_y = y;
        }
    }
    in.y = 128;

    // Both have a mouse. The motion data of the left one are one byte earlier.
    static const uint8_t arg[4] = { 0x37 };
    for (int i = 0; i < 2; i++) {
        for (uint8_t sub = 2; sub <= 4; sub += 2) {
            uint8_t request[12] = { 0x0C, 0x91, 0, sub, 0, 4, 0, 0 };
            memcpy(&request[8], arg, 4);
            joycon2_command(&half[i], request, 12, reply);
        }
        in.on_surface = true;
        in.dx = 5;
        in.dy = -3;
        joycon2_report(&half[i], &in, 9000, report);
        joycon2_report(&half[i], &in, 5000000, report);
        joycon2_report(&half[i], &in, 5004000, report);
        CHECK(report[i ? 14 : 15] == 30 && report[13] == 0x16);
        CHECK(report[9] == 5 && report[10] == 0 && report[11] == 0xFD && report[12] == 0xFF);
    }

    // The motion data are live here. On the table they stand still, see test_joycon2_motion.c.
    static const int16_t flat[3] = { 0, 8192, 0 }, turn[3] = { 0, 500, 0 };
    uint32_t t = 5004000;
    for (int i = 0; i < 2; i++) {
        uint8_t last[JOYCON2_REPORT_LEN];
        int moved[2] = { 0, 0 };
        for (int k = 0; k < 200; k++) {
            in.on_surface = k < 100;
            memcpy(last, report, sizeof(last));
            joycon2_motion_add(&half[i].motion, flat, turn, 4000, 2000);
            joycon2_report(&half[i], &in, t += 4000, report);
            const int at = i ? 19 : 20;
            if (k % 100) moved[k / 100] += memcmp(&last[at], &report[at], JOYCON2_MOTION_LEN) != 0;
            CHECK(report[at - 1] == 0x0C && report[at - 5] == 30 && report[at + JOYCON2_MOTION_LEN] == 0);
        }
        CHECK(moved[0] == 0 && moved[1] == 99);
        CHECK(half[i].motion.rotation[2] > 0);
        joycon2_connect(&half[i]);
        CHECK(half[i].motion.rotation[2] == 0 && half[i].motion.rotation[3] == 1);
    }

    // They are free of the errors a real gyroscope has, so there is nothing to correct
    for (int i = 0; i < 2; i++) {
        uint8_t request[16] = { 0x02, 0x91, 0, 0x04, 0, 8, 0, 0, 0x40, 0x7E, 0, 0, 0x40, 0x30, 0x01, 0 };
        CHECK(joycon2_command(&half[i], request, 16, reply) >= 8 + 8 + 16);
        CHECK(reply[16 + 2] == (i ? 0xD4 : 0xCC) && reply[16 + 3] == 0x41);  // temperature
        for (int k = 4; k < 16; k++) CHECK(reply[16 + k] == 0);
    }

    // Vibration, every half its own
    uint8_t rumble[64] = { 0x01, 0x51, 0x87, 0xFD, 0x2F, 0x11, 0x00 };
    joycon2_output(&half[1], rumble, sizeof(rumble), 1000);
    CHECK(joycon2_rumble_now(&half[1].rumble, 1000) == 255 && joycon2_rumble_now(&half[0].rumble, 1000) == 0);
    uint8_t play[12] = { 0x0A, 0x91, 0, 0x02, 0, 4, 0, 0, 0x03 };
    CHECK(joycon2_command(&half[0], play, 12, reply) == 12 && reply[8] == 3);
    CHECK(joycon2_rumble_now(&half[0].rumble, 1000) > 0);
    // The search for a controller, as the console sends it over USB (0x00) and Bluetooth (0x01)
    for (int transport = 0; transport < 2; transport++) {
        uint8_t find[] = { 0x0A, 0x91, (uint8_t)transport, 0x02, 0x00, 0x04, 0x00, 0x00, JOYCON2_SAMPLE_FIND, 0x00, 0x00, 0x00 };
        CHECK(!joycon2_rumble_searched(&half[0].rumble) && !joycon2_rumble_searched(&half[1].rumble));
        CHECK((joycon2_command(&half[1], find, sizeof(find), reply) == 12) == (transport == 0));
        CHECK(joycon2_rumble_searched(&half[1].rumble) == (transport == 0) && !joycon2_rumble_searched(&half[0].rumble));
    }
    play[3] = 0x08;  // meaning unknown: received, not played
    joycon2_connect(&half[0]);
    CHECK(joycon2_command(&half[0], play, 12, reply) == 8 && joycon2_rumble_now(&half[0].rumble, 1000) == 0);
    joycon2_connect(&half[1]);
    CHECK(joycon2_rumble_now(&half[1].rumble, 1000) == 0);
}

int main(void)
{
    joycon2_init(&joycon, address);
    test_aes();
    test_identity();
    test_commands_not_for_us();
    test_pairing();
    test_report();
    test_features();
    test_mouse();
    test_motion();
    test_pair();
    printf("joycon2: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
