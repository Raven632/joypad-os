// test_steam_controller_2.c - PC tests for the Steam Controller 2 report helpers
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "usb/usbh/hid/devices/vendors/valve/steam_controller_2.h"
#include <stdio.h>
#include <string.h>

static int failed, checks;
#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failed++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

#define Y     SC2_BUTTON_Y
#define STEAM SC2_BUTTON_STEAM
#define BOTH  (Y | STEAM)
#define A     0x00000001u

// As the driver does it, with nothing to play before
static bool due(sc2_off_t* off, uint32_t now)
{
    sc2_off_decides(off, now, 0);
    return sc2_off_due(off, now);
}

// A tune is played before the command. Hands let go when they hear it
static void test_goodbye(uint32_t start)
{
    for (int again = 0; again < 2; again++) {
        sc2_off_t off = { 0 };
        uint32_t now = start, decided = 0, commands = 0;
        for (uint32_t ms = 0; ms < 3000; ms += 4, now += 4) {
            bool held = ms < SC2_OFF_HOLD_MS + 40 || (again && ms > SC2_OFF_HOLD_MS + 400 && ms < SC2_OFF_HOLD_MS + 600);
            CHECK(sc2_off_buttons(&off, held ? BOTH : 0, now) == 0);
            if (sc2_off_decides(&off, now, 1000)) {
                CHECK(!decided && ms == SC2_OFF_HOLD_MS);
                decided = ms;
            }
            CHECK(!sc2_off_quiet(&off, now) || commands);  // the notes have to get through
            if (!sc2_off_due(&off, now)) continue;
            if (!commands++) CHECK(ms == decided + 1000);
            sc2_off_sent(&off, now);
        }
        CHECK(decided && commands > 5);
    }
    // It falls silent during the tune and comes back later: it was not meant for that time
    sc2_off_t off = { 0 };
    for (uint32_t ms = 0; ms <= SC2_OFF_HOLD_MS; ms += 4) sc2_off_buttons(&off, BOTH, start + ms);
    CHECK(sc2_off_decides(&off, start + SC2_OFF_HOLD_MS, 1000));
    for (uint32_t ms = SC2_OFF_HOLD_MS + 1000; ms < 5000; ms += 50) CHECK(!sc2_off_due(&off, start + ms));
    CHECK(sc2_off_buttons(&off, 0, start + 5000) == 0 && !due(&off, start + 5000) && !due(&off, start + 5090));
}

static void test_off(uint32_t start)
{
    // Bits as in SDL's TritonButtons: Y is bit 3 of byte 2, Steam bit 0 of byte 4
    static const uint8_t y[6] = { 0x42, 0, 0x08, 0, 0, 0 }, steam[6] = { 0x42, 0, 0, 0, 0x01, 0 };
    CHECK(sc2_button_bits(y) == Y && sc2_button_bits(steam) == STEAM);

    for (int order = 0; order < 2; order++) {
        sc2_off_t off = { 0 };
        uint32_t now = start, first = order ? Y : STEAM;

        // One of them alone is an ordinary button, however long it is held
        for (int i = 0; i < 6000; i += 4, now += 4) {
            CHECK(sc2_off_buttons(&off, first | A, now) == (first | A));
            CHECK(!due(&off, now) && !sc2_off_quiet(&off, now));
        }
        // Both: hidden at once, the command after a second, others stay visible
        uint32_t since = now;
        for (; now - since < SC2_OFF_HOLD_MS; now++) {
            CHECK(sc2_off_buttons(&off, BOTH | A, now) == A && !due(&off, now));
        }
        for (int i = 0; i < 50; i++, now++) {  // wanted until it is on its way
            CHECK(sc2_off_buttons(&off, BOTH, now) == 0 && due(&off, now) && !sc2_off_quiet(&off, now));
        }
        sc2_off_sent(&off, now);
        // Again and again while it talks, also after both have been let go
        uint32_t commands = 1, last = now;
        for (uint32_t sent = now; now - sent < SC2_OFF_QUIET_MS; now++) {
            CHECK(sc2_off_buttons(&off, now - sent < 40 ? BOTH : 0, now) == 0 && sc2_off_quiet(&off, now));
            CHECK(due(&off, now) == (now - last >= SC2_OFF_AGAIN_MS));
            if (!due(&off, now)) continue;
            sc2_off_sent(&off, last = now);
            commands++;
        }
        CHECK(commands == SC2_OFF_QUIET_MS / SC2_OFF_AGAIN_MS);
        // It did not listen: everything goes on
        for (int i = 0; i < 9000; i += 4, now += 4) {
            CHECK(sc2_off_buttons(&off, first, now) == first && !due(&off, now) && !sc2_off_quiet(&off, now));
        }
        // Held once more: one more try
        since = now;
        CHECK(sc2_off_buttons(&off, BOTH, now) == 0 && !due(&off, now));
        while (now - since < SC2_OFF_HOLD_MS) CHECK(!due(&off, now) && sc2_off_buttons(&off, BOTH, ++now) == 0);
        CHECK(due(&off, now));
        sc2_off_sent(&off, now);

        // Now it listens: silent, so nothing more is sent, and it can be switched on at once
        for (int i = 1; i < 9000; i++) CHECK(!due(&off, now + i));
        now += SC2_OFF_GONE_MS;
        for (int i = 0; i < 4000; i += 4, now += 4) {
            CHECK(sc2_off_buttons(&off, STEAM, now) == STEAM && !due(&off, now) && !sc2_off_quiet(&off, now));
        }
    }

    // Let go too early: nothing is sent, and the other one stays hidden until it is let go, too
    sc2_off_t off = { 0 };
    CHECK(sc2_off_buttons(&off, BOTH, start) == 0);
    CHECK(sc2_off_buttons(&off, STEAM, start + SC2_OFF_HOLD_MS - 1) == 0);
    CHECK(!due(&off, start + 5000) && sc2_off_buttons(&off, STEAM, start + 5000) == 0);
    for (uint32_t t = 5001; t < 5001 + SC2_OFF_HOLD_MS; t++) {
        CHECK(sc2_off_buttons(&off, STEAM | Y, start + t) == 0 && !due(&off, start + t));
    }
    CHECK(sc2_off_buttons(&off, Y, start + 6502) == 0 && sc2_off_buttons(&off, Y | STEAM, start + 6503) == 0);
    CHECK(sc2_off_buttons(&off, 0, start + 6504) == 0 && sc2_off_buttons(&off, Y, start + 6505) == Y);

    // The controller falls silent while both are held: no command may wait for it to come back
    off = (sc2_off_t){ 0 };
    for (uint32_t t = 0; t < 300; t += 4) CHECK(sc2_off_buttons(&off, BOTH, start + t) == 0 && !due(&off, start + t));
    for (uint32_t t = SC2_OFF_HOLD_MS; t < 9000; t++) CHECK(!due(&off, start + t));
    CHECK(sc2_off_buttons(&off, 0, start + 9000) == 0 && !due(&off, start + 9000));

    // 01 9F 04 "off!", filled up to 64 bytes
    uint8_t report[SC2_FEATURE_LEN], expected[64] = { 0x01, 0x9F, 0x04, 0x6F, 0x66, 0x66, 0x21 };
    memset(report, 0xAA, sizeof(report));
    sc2_off_command(report);
    CHECK(sizeof(report) == 64 && !memcmp(report, expected, 64));
}

int main(void)
{
    test_off(0);
    test_goodbye(0);
    test_goodbye(UINT32_MAX - 1200);
    test_off(UINT32_MAX - 7000);  // the clock starts again from zero after 49 days
    static const struct { uint8_t report[2]; uint16_t len; bool gone; } cases[] = {
        { { 0x79, 1 }, 2, true },   { { 0x46, 1 }, 2, true },
        { { 0x79, 2 }, 2, false },  { { 0x46, 2 }, 2, false },  // connected
        { { 0x79, 0 }, 2, false },  { { 0x79, 1 }, 1, false },  // unknown state, cut short
        { { 0x79, 1 }, 0, false },
        { { 0x42, 1 }, 2, false },  // state report
        { { 0x43, 1 }, 2, false },  // battery: discharging
    };
    int count = (int)(sizeof(cases) / sizeof(cases[0]));

    // MsgHapticRumble: type, intensity, left speed and gain, right speed and gain
    static const uint8_t expected[SC2_RUMBLE_PAYLOAD_LEN] = { 0, 0, 0, 0x80, 0x80, 0, 0xFF, 0xFF, 0 };
    uint8_t payload[SC2_RUMBLE_PAYLOAD_LEN];
    sc2_rumble_payload(0x80, 0xFF, payload);
    if (memcmp(payload, expected, sizeof(expected)) != 0) {
        printf("steam_controller_2: vibration payload is wrong\n");
        failed++;
    }
    // Pad clicks: bits 22 and 26 of the buttons, which start at byte 2
    static const uint8_t left[6] = { 0x42, 0, 0, 0, 0, 0x04 }, right[6] = { 0x42, 0, 0, 0, 0x40, 0 };
    if (sc2_button_bits(left) != SC2_LEFT_PAD_CLICK || sc2_button_bits(right) != SC2_RIGHT_PAD_CLICK) {
        printf("steam_controller_2: pad clicks are wrong\n");
        failed++;
    }
    for (int i = 0; i < count; i++) {
        if (sc2_is_disconnect_report(cases[i].report, cases[i].len) != cases[i].gone) {
            printf("steam_controller_2: case %d is wrong\n", i);
            failed++;
        }
    }
    printf("steam_controller_2: %d checks, %d failed\n", count + 2 + checks, failed);
    return failed != 0;
}
