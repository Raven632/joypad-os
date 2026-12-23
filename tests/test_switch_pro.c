// test_switch_pro.c - PC tests for src/usb/usbd/switch_pro/switch_pro_proto.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_pro_proto.h"
#include "core/buttons.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK_EQ(actual, expected) do { \
    long a_ = (long)(actual), e_ = (long)(expected); \
    checks++; \
    if (a_ != e_) { \
        failures++; \
        printf("%s:%d: %s = 0x%lx, expected 0x%lx\n", __FILE__, __LINE__, #actual, a_, e_); \
    } \
} while (0)

static const uint8_t MAC[6] = { 0x7C, 0xBB, 0x8A, 0x12, 0x34, 0x56 };
static uint8_t out[64];

// As the interrupt OUT endpoint delivers it: id in data[0], padded to 64 bytes.
static void host_sends(switch_pro_t* s, const uint8_t* data, unsigned len)
{
    uint8_t packet[64] = { 0 };
    memcpy(packet, data, len);
    switch_pro_handle_output(s, 0, packet, sizeof(packet));
}

static void host_usb(switch_pro_t* s, uint8_t command)
{
    host_sends(s, (const uint8_t[]){ 0x80, command }, 2);
}

static void host_subcommand(switch_pro_t* s, uint8_t id, const uint8_t* arg, unsigned len)
{
    uint8_t packet[64] = { 0x01, 0x05, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40, id };
    if (len) memcpy(&packet[11], arg, len);
    host_sends(s, packet, sizeof(packet));
}

static bool next(switch_pro_t* s, const switch_pro_input_t* in)
{
    memset(out, 0xEE, sizeof(out));
    return switch_pro_next_report(s, in ? in : &switch_pro_neutral, out);
}

// A session where the state reports are already running.
static switch_pro_t streaming(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    host_usb(&s, 0x04);
    return s;
}

static unsigned x12(const uint8_t* p) { return p[0] | ((p[1] & 0x0F) << 8); }
static unsigned y12(const uint8_t* p) { return (p[1] >> 4) | (p[2] << 4); }

static void test_silent_until_asked(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    CHECK_EQ(next(&s, NULL), false);
    switch_pro_connect(&s);
    CHECK_EQ(next(&s, NULL), true);   // identity
    CHECK_EQ(out[0], 0x81);
    CHECK_EQ(next(&s, NULL), false);  // nothing else before the host asks
}

static void test_usb_handshake(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);

    host_usb(&s, 0x01);
    CHECK_EQ(next(&s, NULL), true);
    const uint8_t identity[] = { 0x81, 0x01, 0x00, 0x03, 0x56, 0x34, 0x12, 0x8A, 0xBB, 0x7C, 0x00 };
    CHECK_EQ(memcmp(out, identity, sizeof(identity)), 0);

    for (uint8_t command = 0x02; command <= 0x03; command++) {
        host_usb(&s, command);
        CHECK_EQ(next(&s, NULL), true);
        CHECK_EQ(out[0], 0x81);
        CHECK_EQ(out[1], command);
        for (int i = 2; i < 64; i++) CHECK_EQ(out[i], 0);
    }

    CHECK_EQ(next(&s, NULL), false);
    host_usb(&s, 0x04);  // no reply, the stream starts
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x30);
    host_usb(&s, 0x05);  // no reply, the stream goes on
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x30);
}

static void test_new_session_forgets_the_old_one(void)
{
    switch_pro_t s = streaming();
    host_subcommand(&s, 0x40, (const uint8_t[]){ 1 }, 1);
    host_subcommand(&s, 0x30, (const uint8_t[]){ 0x0F }, 1);
    switch_pro_connect(&s);
    CHECK_EQ(s.streaming, false);
    CHECK_EQ(s.motion_mode, SWITCH_MOTION_OFF);
    CHECK_EQ(s.player_leds, 0);
    CHECK_EQ(memcmp(s.mac, MAC, 6), 0);
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x81);
    CHECK_EQ(next(&s, NULL), false);
}

static void test_neutral_state(void)
{
    switch_pro_t s = streaming();
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x30);
    CHECK_EQ(out[1], 0);
    CHECK_EQ(out[2], 0x80);  // full battery, not charging
    CHECK_EQ(out[3], 0x00);
    CHECK_EQ(out[4], 0x80);
    CHECK_EQ(out[5], 0x00);
    CHECK_EQ(x12(&out[6]), 0x800);
    CHECK_EQ(y12(&out[6]), 0x800);
    CHECK_EQ(x12(&out[9]), 0x800);
    CHECK_EQ(y12(&out[9]), 0x800);
    CHECK_EQ(out[12], 0x09);
    for (int i = 13; i < 64; i++) CHECK_EQ(out[i], 0);
    next(&s, NULL);
    CHECK_EQ(out[1], 1);  // the counter moves
}

static void test_every_button(void)
{
    static const struct { uint32_t joypad; uint8_t bytes[3]; } cases[] = {
        { JP_BUTTON_B1, { 0x04, 0x80, 0x00 } }, { JP_BUTTON_B2, { 0x08, 0x80, 0x00 } },
        { JP_BUTTON_B3, { 0x01, 0x80, 0x00 } }, { JP_BUTTON_B4, { 0x02, 0x80, 0x00 } },
        { JP_BUTTON_R1, { 0x40, 0x80, 0x00 } }, { JP_BUTTON_R2, { 0x80, 0x80, 0x00 } },
        { JP_BUTTON_S1, { 0x00, 0x81, 0x00 } }, { JP_BUTTON_S2, { 0x00, 0x82, 0x00 } },
        { JP_BUTTON_R3, { 0x00, 0x84, 0x00 } }, { JP_BUTTON_L3, { 0x00, 0x88, 0x00 } },
        { JP_BUTTON_A1, { 0x00, 0x90, 0x00 } }, { JP_BUTTON_A2, { 0x00, 0xA0, 0x00 } },
        { JP_BUTTON_DD, { 0x00, 0x80, 0x01 } }, { JP_BUTTON_DU, { 0x00, 0x80, 0x02 } },
        { JP_BUTTON_DR, { 0x00, 0x80, 0x04 } }, { JP_BUTTON_DL, { 0x00, 0x80, 0x08 } },
        { JP_BUTTON_L1, { 0x00, 0x80, 0x40 } }, { JP_BUTTON_L2, { 0x00, 0x80, 0x80 } },
        { JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5, { 0x00, 0x80, 0x00 } },
        { 0xFFFFFFFF, { 0xCF, 0xBF, 0xCF } },
    };
    switch_pro_t s = streaming();
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        switch_pro_input_t in = switch_pro_neutral;
        in.buttons = cases[i].joypad;
        next(&s, &in);
        for (int b = 0; b < 3; b++) CHECK_EQ(out[3 + b], cases[i].bytes[b]);
    }
}

static void test_sticks(void)
{
    CHECK_EQ(switch_pro_stick_12bit(0), 0x800 - 0x6A4);
    CHECK_EQ(switch_pro_stick_12bit(1), 0x800 - 0x6A4);
    CHECK_EQ(switch_pro_stick_12bit(128), 0x800);
    CHECK_EQ(switch_pro_stick_12bit(255), 0x800 + 0x6A4);
    for (int v = 1; v < 255; v++) {
        CHECK_EQ(switch_pro_stick_12bit((uint8_t)v) < switch_pro_stick_12bit((uint8_t)(v + 1)), true);
    }

    switch_pro_t s = streaming();
    switch_pro_input_t in = { .lx = 255, .ly = 1, .rx = 1, .ry = 255 };  // right+up, left+down
    next(&s, &in);
    CHECK_EQ(x12(&out[6]), 0x800 + 0x6A4);
    CHECK_EQ(y12(&out[6]), 0x800 + 0x6A4);  // up is the high end for a Switch
    CHECK_EQ(x12(&out[9]), 0x800 - 0x6A4);
    CHECK_EQ(y12(&out[9]), 0x800 - 0x6A4);
}

static void test_battery(void)
{
    static const struct { uint8_t percent; bool charging; uint8_t byte; } cases[] = {
        { 0, false, 0x80 }, { 100, false, 0x80 }, { 75, false, 0x80 }, { 74, false, 0x60 },
        { 50, false, 0x60 }, { 49, false, 0x40 }, { 25, false, 0x40 }, { 24, false, 0x20 },
        { 8, false, 0x20 }, { 7, false, 0x00 }, { 1, true, 0x10 }, { 100, true, 0x90 },
    };
    switch_pro_t s = streaming();
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        switch_pro_input_t in = switch_pro_neutral;
        in.battery = cases[i].percent;
        in.charging = cases[i].charging;
        next(&s, &in);
        CHECK_EQ(out[2], cases[i].byte);
    }
}

static void test_device_info(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    host_subcommand(&s, 0x02, NULL, 0);
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x21);
    CHECK_EQ(out[12], 0x09);
    const uint8_t tail[] = { 0x82, 0x02, 0x04, 0x91, 0x03, 0x02,
                             0x7C, 0xBB, 0x8A, 0x12, 0x34, 0x56, 0x01, 0x02, 0x00 };
    CHECK_EQ(memcmp(&out[13], tail, sizeof(tail)), 0);
}

static void test_acknowledgements(void)
{
    static const struct { uint8_t id, ack; } cases[] = {
        { 0x00, 0x80 }, { 0x01, 0x81 }, { 0x03, 0x80 }, { 0x04, 0x83 }, { 0x06, 0x80 },
        { 0x08, 0x80 }, { 0x11, 0x80 }, { 0x21, 0x80 }, { 0x22, 0x80 }, { 0x30, 0x80 },
        { 0x31, 0xB0 }, { 0x33, 0x80 }, { 0x38, 0x80 }, { 0x40, 0x80 }, { 0x41, 0x80 },
        { 0x43, 0xC0 }, { 0x48, 0x80 }, { 0x50, 0xD0 }, { 0xFF, 0x80 },
    };
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        host_subcommand(&s, cases[i].id, NULL, 0);
        CHECK_EQ(next(&s, NULL), true);
        CHECK_EQ(out[0], 0x21);
        CHECK_EQ(out[13], cases[i].ack);
        CHECK_EQ(out[14], cases[i].id);
        CHECK_EQ(next(&s, NULL), false);  // exactly one reply each
    }
}

static void test_host_settings(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    host_subcommand(&s, 0x40, (const uint8_t[]){ 1 }, 1);
    host_subcommand(&s, 0x48, (const uint8_t[]){ 1 }, 1);
    host_subcommand(&s, 0x30, (const uint8_t[]){ 0x03 }, 1);
    host_subcommand(&s, 0x31, NULL, 0);
    CHECK_EQ(s.motion_mode, SWITCH_MOTION_PLAIN);
    CHECK_EQ(s.vibration_enabled, true);
    for (int i = 0; i < 4; i++) CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[14], 0x31);
    CHECK_EQ(out[15], 0x03);
    host_subcommand(&s, 0x40, (const uint8_t[]){ 0 }, 1);
    CHECK_EQ(s.motion_mode, SWITCH_MOTION_OFF);

    CHECK_EQ(s.streaming, false);
    host_subcommand(&s, 0x03, (const uint8_t[]){ 0x3F }, 1);  // not available on a cable
    CHECK_EQ(s.streaming, false);
    host_subcommand(&s, 0x03, (const uint8_t[]){ 0x30 }, 1);
    CHECK_EQ(s.streaming, true);
}

static void read_flash(switch_pro_t* s, uint32_t address, uint8_t len)
{
    host_subcommand(s, 0x10, (const uint8_t[]){ (uint8_t)address, (uint8_t)(address >> 8),
                    (uint8_t)(address >> 16), (uint8_t)(address >> 24), len }, 5);
}

static void test_flash(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);

    read_flash(&s, 0x603D, 0x12);
    CHECK_EQ(next(&s, NULL), true);
    const uint8_t sticks[] = { 0x90, 0x10, 0x3D, 0x60, 0x00, 0x00, 0x12,
        0xA4, 0x46, 0x6A, 0x00, 0x08, 0x80, 0xA4, 0x46, 0x6A,   // left: max, center, min
        0x00, 0x08, 0x80, 0xA4, 0x46, 0x6A, 0xA4, 0x46, 0x6A,   // right: center, min, max
        0x00 };
    CHECK_EQ(memcmp(&out[13], sticks, sizeof(sticks)), 0);

    read_flash(&s, 0x8010, 0x16);  // no user calibration
    CHECK_EQ(next(&s, NULL), true);
    for (int i = 0; i < 0x16; i++) CHECK_EQ(out[20 + i], 0xFF);
    CHECK_EQ(out[20 + 0x16], 0x00);

    read_flash(&s, 0x0001603D, 4);  // the whole address counts, not its low half
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[17], 0x01);
    CHECK_EQ(out[20], 0xFF);

    read_flash(&s, 0x6000, 44);  // as much as fits in one report
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[20 + 0x12], 0x03);
    read_flash(&s, 0x6000, 45);  // does not fit: no reply rather than a broken one
    CHECK_EQ(next(&s, NULL), false);

    CHECK_EQ(switch_pro_flash_byte(0x6011), 0xFF);
    CHECK_EQ(switch_pro_flash_byte(0x6012), 0x03);
    CHECK_EQ(switch_pro_flash_byte(0x6086), 0x0F);
    CHECK_EQ(switch_pro_flash_byte(0x6097), 0x63);
    CHECK_EQ(switch_pro_flash_byte(0x6098), 0x0F);
    CHECK_EQ(switch_pro_flash_byte(0x60A9), 0x63);
    CHECK_EQ(switch_pro_flash_byte(0x60AA), 0xFF);
}

static void test_replies_keep_order_and_go_before_state(void)
{
    switch_pro_t s = streaming();
    host_subcommand(&s, 0x08, NULL, 0);
    host_subcommand(&s, 0x48, (const uint8_t[]){ 1 }, 1);
    next(&s, NULL);
    CHECK_EQ(out[14], 0x08);
    next(&s, NULL);
    CHECK_EQ(out[14], 0x48);
    next(&s, NULL);
    CHECK_EQ(out[0], 0x30);
    CHECK_EQ(out[1], 2);

    // Too many at once: the first ones survive, nothing breaks.
    for (int round = 0; round < 3; round++) {
        for (int i = 0; i < 20; i++) host_subcommand(&s, (uint8_t)(0x60 + i), NULL, 0);
        for (int i = 0; i < SWITCH_PRO_REPLY_SLOTS; i++) {
            next(&s, NULL);
            CHECK_EQ(out[14], 0x60 + i);
        }
        next(&s, NULL);
        CHECK_EQ(out[0], 0x30);
    }
}

static void test_vibration(void)
{
    static const uint8_t full[4] = { 0x74, 0xC8, 0x3D, 0x72 }, off[4] = { 0x00, 0x01, 0x40, 0x40 };
    switch_pro_t s = streaming();
    CHECK_EQ(s.rumble_strength[0], 0);
    CHECK_EQ(s.rumble_strength[1], 0);

    uint8_t packet[64] = { 0x10, 0x07 };  // left side only
    memcpy(&packet[2], full, 4);
    memcpy(&packet[6], off, 4);
    uint8_t before = s.rumble_count;
    host_sends(&s, packet, 10);
    CHECK_EQ(s.rumble_strength[0], 255);
    CHECK_EQ(s.rumble_strength[1], 0);
    CHECK_EQ(s.rumble_count, before + 1);
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x30);  // no reply to vibration

    // Commands carry vibration too: here it moves to the right side.
    packet[0] = 0x01;
    memcpy(&packet[2], off, 4);
    memcpy(&packet[6], full, 4);
    packet[10] = 0x08;
    host_sends(&s, packet, 12);
    CHECK_EQ(s.rumble_strength[0], 0);
    CHECK_EQ(s.rumble_strength[1], 255);

    // USB commands do not touch it, a report that is too short neither.
    host_usb(&s, 0x02);
    switch_pro_handle_output(&s, 0, (const uint8_t[]){ 0x10, 0, 0, 1, 0x40, 0x40, 0, 1, 0x40 }, 9);
    CHECK_EQ(s.rumble_strength[1], 255);

    switch_pro_stop_rumble(&s);
    CHECK_EQ(s.rumble_strength[1], 0);
    host_sends(&s, packet, 12);
    CHECK_EQ(s.rumble_strength[1], 255);
    switch_pro_connect(&s);  // a new host starts silent
    CHECK_EQ(s.rumble_strength[1], 0);
}

static void test_motion(void)
{
    static const int16_t flat[3] = { 0, 8192, 0 }, turn[3] = { 0, 1638, 0 };  // DualShock 4 axes
    static const uint8_t plain[12] = { 0, 0, 0, 0, 0x00, 0x10, 0, 0, 0, 0, 0x94, 0x05 };
    switch_pro_t s = streaming();
    switch_motion_add(&s.motion, flat, turn, 4000, 2000, 1000);
    next(&s, NULL);
    for (int i = 13; i < 64; i++) CHECK_EQ(out[i], 0);  // the host has not asked for motion

    host_subcommand(&s, 0x40, (const uint8_t[]){ 1 }, 1);
    next(&s, NULL);
    CHECK_EQ(out[0], 0x21);
    next(&s, NULL);
    for (int i = 0; i < 36; i++) CHECK_EQ(out[13 + i], plain[i % 12]);
    for (int i = 49; i < 64; i++) CHECK_EQ(out[i], 0);

    host_subcommand(&s, 0x41, (const uint8_t[]){ 2, 1, 1, 1 }, 4);  // 1000 deg/s, 4 g
    next(&s, NULL);
    next(&s, NULL);
    CHECK_EQ(out[13 + 5], 0x20);
    CHECK_EQ(out[13 + 11], 0x0B);

    for (uint8_t mode = 2; mode <= 5; mode++) {  // the quaternion format
        host_subcommand(&s, 0x40, &mode, 1);
        next(&s, NULL);
        next(&s, NULL);
        CHECK_EQ(out[13 + 5], 0x20);
        CHECK_EQ(out[13 + 6] & 3, 2);
        CHECK_EQ(out[13 + 35] >> 2, 3);
    }
    switch_pro_connect(&s);  // a new host starts from the defaults
    CHECK_EQ(s.motion_mode, SWITCH_MOTION_OFF);
    CHECK_EQ(s.motion.gyro_sensitivity, 3);
}

static void test_control_transfer_path(void)
{
    // SET_REPORT over endpoint 0: the USB stack has split the id off.
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    switch_pro_handle_output(&s, 0x80, (const uint8_t[]){ 0x02 }, 1);
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[0], 0x81);
    CHECK_EQ(out[1], 0x02);

    uint8_t body[63] = { 0x00, 0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40, 0x02 };
    switch_pro_handle_output(&s, 0x01, body, sizeof(body));
    CHECK_EQ(next(&s, NULL), true);
    CHECK_EQ(out[13], 0x82);
}

static void test_broken_input(void)
{
    switch_pro_t s;
    switch_pro_init(&s, MAC);
    uint8_t junk[200];
    memset(junk, 0x01, sizeof(junk));
    for (uint8_t id = 0; id < 3; id++) {
        for (uint16_t len = 0; len <= sizeof(junk); len++) switch_pro_handle_output(&s, id, junk, len);
    }
    switch_pro_handle_output(&s, 0, NULL, 0);
    while (next(&s, NULL)) { }

    switch_pro_handle_output(&s, 0, (const uint8_t[]){ 0x01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10 }, 11);
    CHECK_EQ(next(&s, NULL), false);  // a flash read without an address

    // Every report id with pseudo-random bytes and lengths.
    uint32_t seed = 1;
    for (int i = 0; i < 200000; i++) {
        for (int k = 0; k < 64; k++) {
            seed = seed * 1103515245u + 12345u;
            junk[k] = (uint8_t)(seed >> 16);
        }
        switch_pro_handle_output(&s, (uint8_t)(i % 3 ? 0 : i), junk, (uint16_t)(seed % 65));
        if (i % 4 == 0) next(&s, NULL);
        if (s.reply_count > SWITCH_PRO_REPLY_SLOTS) { CHECK_EQ(s.reply_count, 0); break; }
    }
}

static void test_mac(void)
{
    uint8_t mac[6];
    switch_pro_mac_from_serial("A1B2C3D4E5F60718", mac);
    CHECK_EQ(memcmp(mac, (const uint8_t[]){ 0x7C, 0xBB, 0x8A, 0xF6, 0x07, 0x18 }, 6), 0);
    switch_pro_mac_from_serial("abc", mac);
    CHECK_EQ(memcmp(mac, (const uint8_t[]){ 0x7C, 0xBB, 0x8A, 0x00, 0x0A, 0xBC }, 6), 0);
    switch_pro_mac_from_serial("", mac);
    CHECK_EQ(memcmp(mac, (const uint8_t[]){ 0x7C, 0xBB, 0x8A, 0x00, 0x00, 0x00 }, 6), 0);
}

int main(void)
{
    test_silent_until_asked();
    test_usb_handshake();
    test_new_session_forgets_the_old_one();
    test_neutral_state();
    test_every_button();
    test_sticks();
    test_battery();
    test_device_info();
    test_acknowledgements();
    test_host_settings();
    test_flash();
    test_replies_keep_order_and_go_before_state();
    test_vibration();
    test_motion();
    test_control_transfer_path();
    test_broken_input();
    test_mac();
    printf("switch_pro: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
