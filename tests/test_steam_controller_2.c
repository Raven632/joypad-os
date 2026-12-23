// test_steam_controller_2.c - PC tests for the Steam Controller 2 report helpers
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "usb/usbh/hid/devices/vendors/valve/steam_controller_2.h"
#include <stdio.h>
#include <string.h>

int main(void)
{
    static const struct { uint8_t report[2]; uint16_t len; bool gone; } cases[] = {
        { { 0x79, 1 }, 2, true },   { { 0x46, 1 }, 2, true },
        { { 0x79, 2 }, 2, false },  { { 0x46, 2 }, 2, false },  // connected
        { { 0x79, 0 }, 2, false },  { { 0x79, 1 }, 1, false },  // unknown state, cut short
        { { 0x79, 1 }, 0, false },
        { { 0x42, 1 }, 2, false },  // state report
        { { 0x43, 1 }, 2, false },  // battery: discharging
    };
    int failed = 0;
    int count = (int)(sizeof(cases) / sizeof(cases[0]));

    // MsgHapticRumble: type, intensity, left speed and gain, right speed and gain
    static const uint8_t expected[SC2_RUMBLE_PAYLOAD_LEN] = { 0, 0, 0, 0x80, 0x80, 0, 0xFF, 0xFF, 0 };
    uint8_t payload[SC2_RUMBLE_PAYLOAD_LEN];
    sc2_rumble_payload(0x80, 0xFF, payload);
    if (memcmp(payload, expected, sizeof(expected)) != 0) {
        printf("steam_controller_2: vibration payload is wrong\n");
        failed++;
    }
    for (int i = 0; i < count; i++) {
        if (sc2_is_disconnect_report(cases[i].report, cases[i].len) != cases[i].gone) {
            printf("steam_controller_2: case %d is wrong\n", i);
            failed++;
        }
    }
    printf("steam_controller_2: %d checks, %d failed\n", count + 1, failed);
    return failed != 0;
}
