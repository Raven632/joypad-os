// test_sc2_tune.c - PC tests for src/usb/usbh/hid/devices/vendors/valve/sc2_tune.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "usb/usbh/hid/devices/vendors/valve/sc2_tune.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition) && failures++ < 20) printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
} while (0)

static void test_payload(void)
{
    // MsgHapticLfoTone: side, gain_db, frequency, duration_ms, lfo_freq, lfo_depth. SDL counts 10 bytes with the ID
    uint8_t p[SC2_TONE_PAYLOAD_LEN];
    memset(p, 0xAA, sizeof(p));
    sc2_tone_payload(4, -6, 0x0310, 0x0122, p);
    CHECK(!memcmp(p, "\x04\xFA\x10\x03\x22\x01\x00\x00\x00", 9) && 1 + sizeof(p) == 10);
}

// Plays a tune with a driver that can send only now and then, and notes what each motor does
static void play(sc2_tune_id_t id, uint32_t start, uint32_t busy_ms, int expected)
{
    sc2_tune_t t;
    uint32_t ends[8] = { 0 }, first = 0, last_end = 0;
    bool used[8] = { false };
    int sent = 0;
    memset(&t, 0, sizeof(t));
    CHECK(!sc2_tune_playing(&t, start));
    sc2_tune_start(&t, id, start);
    for (uint32_t ms = 0; ms < 3000; ms++) {
        uint8_t p[SC2_TONE_PAYLOAD_LEN];
        uint32_t now = start + ms;
        if (!sc2_tune_due(&t, now, p) || (busy_ms && ms % busy_ms)) continue;
        sc2_tune_sent(&t);
        sent++;
        CHECK(sc2_tune_playing(&t, now));  // vibration has to wait
        uint32_t hz = p[2] | (uint32_t)p[3] << 8, length = p[4] | (uint32_t)p[5] << 8;
        CHECK((p[0] == 3 || p[0] == 4) && (int8_t)p[1] <= 0 && (int8_t)p[1] >= -30);
        CHECK(hz >= 100 && hz <= 1000 && length >= 20 && length <= 300);
        if (used[p[0]]) CHECK(ms >= ends[p[0]] + 20);  // a rest between two notes of a motor
        used[p[0]] = true;
        ends[p[0]] = ms + length;
        if (!first) first = ms;
        if (ms + length > last_end) last_end = ms + length;
    }
    CHECK(sent == expected && !sc2_tune_playing(&t, start + 3000) && t.id == SC2_TUNE_NONE);
    if (sent) CHECK(first >= 200 && last_end - first < 600);
}

static void test_tunes(void)
{
    static const uint32_t starts[] = { 0, 5000, 0xFFFFFF00u, 0xFFFFFFFFu, 0x7FFFFFFFu };
    for (unsigned i = 0; i < sizeof(starts) / sizeof(starts[0]); i++) {
        for (uint32_t busy = 0; busy <= 15; busy += 5) {
            play(SC2_TUNE_PAIR, starts[i], busy, 2);
            play(SC2_TUNE_PRO, starts[i], busy, 6);
        }
        play(SC2_TUNE_NONE, starts[i], 0, 0);
        play(SC2_TUNES, starts[i], 0, 0);
    }
}

// Nothing can be sent for long: no late notes, and vibration is not held up
static void test_blocked(void)
{
    for (int id = SC2_TUNE_PAIR; id < SC2_TUNES; id++) {
        sc2_tune_t t = { 0 };
        uint8_t p[SC2_TONE_PAYLOAD_LEN];
        sc2_tune_start(&t, (sc2_tune_id_t)id, 1000);
        CHECK(sc2_tune_due(&t, 1320, p) && sc2_tune_due(&t, 1330, p));
        CHECK(!sc2_tune_due(&t, 1600, p) && !sc2_tune_playing(&t, 1600) && !sc2_tune_due(&t, 1601, p));
    }
}

static void test_choice(void)
{
    CHECK(sc2_tune_chosen() == SC2_TUNE_NONE);
    sc2_tune_choose(SC2_TUNE_PRO);
    CHECK(sc2_tune_chosen() == SC2_TUNE_PRO);
}

int main(void)
{
    test_payload();
    test_tunes();
    test_blocked();
    test_choice();
    printf("sc2 tune: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
