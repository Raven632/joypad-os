// test_switch_setup.c - PC tests for src/usb/usbd/switch_pro/switch_setup.h
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_setup.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

static const uint8_t ask[SWITCH_SETUP_LEN] = { 1, 0xA2, 'S', 'C', '2' };

static void test_command(void)
{
    const uint8_t* data = NULL;
    uint8_t report[SWITCH_SETUP_LEN];
    for (int command = 0; command < 256; command++) {
        memcpy(report, ask, sizeof(report));
        report[5] = (uint8_t)command;
        report[6] = 0x55;
        bool known = command >= 1 && command <= 3;
        data = NULL;
        CHECK(switch_setup_command(report, sizeof(report), &data) == (known ? (switch_setup_command_t)command : SWITCH_SETUP_NONE));
        CHECK(known ? data == &report[6] : data == NULL);
    }
    // Any length but the whole one, another report, one wrong byte of the sign
    memcpy(report, ask, sizeof(report));
    report[5] = SWITCH_SETUP_SAVE;
    for (uint16_t len = 0; len < SWITCH_SETUP_LEN; len++) CHECK(switch_setup_command(report, len, &data) == SWITCH_SETUP_NONE);
    for (int at = 0; at < 5; at++) {
        for (int bit = 0; bit < 8; bit++) {
            report[at] ^= (uint8_t)(1 << bit);
            CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);
            report[at] ^= (uint8_t)(1 << bit);
        }
    }
    CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_SAVE);

    // Vibration of a console begins with 0x50 to 0x5F (Joy-Con 2) or a counter to 0x0F (Pro
    // Controller), of a PC tool with 0: never a command
    for (int first = 0; first < 256; first++) {
        if (first == 0xA2) continue;
        report[1] = (uint8_t)first;
        CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);
    }
}

static void test_answer(void)
{
    const switch_setup_t s = {
        .has = SWITCH_SETUP_HAS_TUNES | SWITCH_SETUP_HAS_PRO | SWITCH_SETUP_HAS_LIVE, .back = { 1, 2, 3 }, .tunes = { 4, 5, 6 },
        .battery_state = 1, .battery_level = 87,
        .live = {
            .pressed = 0x02100401, .sent = 0x00020302, .sticks = { 0, 255, 128, 127 }, .sent_sticks = { 1, 254, 129, 126 },
            .triggers = { 200, 10 }, .pads = { { 1, 20, 30 }, { 3, 40, 50 } }, .pose = { .q = { 0.5f, -0.5f, 0, 1 }, .known = true }, .mouse = true,
        },
    };
    static const uint8_t expected[SWITCH_SETUP_LEN] = {
        5, 0xA2, 'S', 'C', '2', 2, 1, 7, 1, 2, 3, 4, 5, 6, 1, 87,
        0x01, 0x04, 0x10, 0x02, 0x02, 0x03, 0x02, 0x00, 0, 255, 128, 127, 1, 254, 129, 126,
        200, 10, 1, 20, 30, 3, 40, 50, 0xFF, 0x3F, 0x01, 0xC0, 0, 0, 0xFF, 0x7F, 1,
    };
    uint8_t report[SWITCH_SETUP_LEN];
    memset(report, 0xAA, sizeof(report));
    switch_setup_answer(&s, SWITCH_SETUP_SAVE, SWITCH_SETUP_REPORT_OUT, report);
    CHECK(!memcmp(report, expected, sizeof(report)));
    const uint8_t* data;
    CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);  // an answer is no command
    switch_setup_answer(&s, SWITCH_SETUP_SAVE, SWITCH_SETUP_REPORT_OUT_PRO, report);
    CHECK(report[0] == 0x81 && !memcmp(&report[1], &expected[1], sizeof(report) - 1));
    CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);
}

static void test_live(void)
{
    switch_live_t l;
    memset(&l, 0xAA, sizeof(l));
    switch_live_init(&l);
    CHECK(l.pressed == 0 && l.sent == 0 && !l.mouse && !l.pose.known);
    for (int i = 0; i < 4; i++) CHECK(l.sticks[i] == 128 && l.sent_sticks[i] == 128);

    input_event_t event = {
        .type = INPUT_TYPE_GAMEPAD, .buttons = 0x55, .analog = { 1, 2, 3, 4, 5, 6 }, .has_touch = true,
        .touch = { { .x = 0xFFFF, .y = 0x00FF, .active = true }, { .x = 0x8000, .y = 0x7FFF, .active = true, .clicked = true } },
        .has_motion = true, .accel = { 0, 16384, 0 }, .accel_range = 2000,
    };
    switch_live_event(&l, &event, 0x00100001, true, 1000);  // the mode knows the buttons better than the event
    CHECK(l.pressed == 0x00100001 && !memcmp(l.sticks, (uint8_t[]){ 1, 2, 3, 4 }, 4) && l.triggers[0] == 5 && l.triggers[1] == 6);
    CHECK(l.pads[0].state == SWITCH_LIVE_TOUCHED && l.pads[0].x == 255 && l.pads[0].y == 0);
    CHECK(l.pads[1].state == (SWITCH_LIVE_TOUCHED | SWITCH_LIVE_CLICKED) && l.pads[1].x == 128 && l.pads[1].y == 127);
    // Upright: the upper edge is above. A quarter turn around X, 0.7071 is 23170
    uint8_t out[SWITCH_LIVE_LEN];
    const uint8_t quarter[8] = { 0x82, 0x5A, 0, 0, 0, 0, 0x82, 0x5A };
    switch_live_put(&l, out);
    for (int i = 0; i < 8; i++) CHECK(abs(out[24 + i] - quarter[i]) <= (i % 2 ? 0 : 60));  // the last bits of the sine

    // The same position of a controller with the axes of a DualShock 4: Z goes to the player, so away from it is up
    switch_live_t other;
    switch_live_init(&other);
    event.accel[1] = 0;
    event.accel[2] = -16384;
    switch_live_event(&other, &event, 0, false, 1000);
    for (int i = 0; i < 4; i++) CHECK(fabsf(other.pose.q[i] - l.pose.q[i]) < 1e-3f);

    // A finger that has left the pad, a controller without pads and gyroscope, one that has gone
    event.touch[1].active = false;
    switch_live_event(&l, &event, 0, true, 2000);
    CHECK(l.pads[1].state == 0 && l.pads[1].x == 0 && l.pads[1].y == 0 && l.pads[0].state == SWITCH_LIVE_TOUCHED);
    event.has_touch = event.has_motion = false;
    switch_live_event(&l, &event, 7, true, 3000);
    CHECK(l.pads[0].state == 0 && !l.pose.known && l.pressed == 7);
    switch_live_put(&l, out);
    for (int i = 0; i < 8; i++) CHECK(out[24 + i] == 0);
    const input_event_t gone = { .type = INPUT_TYPE_NONE };
    switch_live_event(&l, &gone, 7, true, 4000);
    CHECK(l.pressed == 0 && l.sticks[0] == 128 && l.sticks[3] == 128 && l.triggers[0] == 0);
}

int main(void)
{
    test_command();
    test_answer();
    test_live();
    printf("switch_setup: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
