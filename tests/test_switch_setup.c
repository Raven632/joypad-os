// test_switch_setup.c - PC tests for src/usb/usbd/switch_pro/switch_setup.h
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_setup.h"
#include <stdio.h>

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

    // Vibration of a console begins with 0x50 to 0x5F, of a PC tool with 0: never a command
    for (int first = 0; first < 256; first++) {
        if (first == 0xA2) continue;
        report[1] = (uint8_t)first;
        CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);
    }
}

static void test_answer(void)
{
    const switch_setup_t s = {
        .has = SWITCH_SETUP_HAS_TUNES | SWITCH_SETUP_HAS_PRO, .back = { 1, 2, 3 }, .tunes = { 4, 5, 6 },
        .battery_state = 1, .battery_level = 87,
    };
    static const uint8_t expected[SWITCH_SETUP_LEN] = { 5, 0xA2, 'S', 'C', '2', 2, 1, 3, 1, 2, 3, 4, 5, 6, 1, 87 };
    uint8_t report[SWITCH_SETUP_LEN];
    memset(report, 0xAA, sizeof(report));
    switch_setup_answer(&s, SWITCH_SETUP_SAVE, report);
    CHECK(!memcmp(report, expected, sizeof(report)));
    const uint8_t* data;
    CHECK(switch_setup_command(report, sizeof(report), &data) == SWITCH_SETUP_NONE);  // an answer is no command
}

int main(void)
{
    test_command();
    test_answer();
    printf("switch_setup: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
