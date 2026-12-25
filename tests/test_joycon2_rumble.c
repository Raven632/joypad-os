// test_joycon2_rumble.c - PC tests for src/usb/usbd/joycon2/joycon2_rumble.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "joycon2_rumble.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition) && failures++ < 20) printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
} while (0)

static joycon2_rumble_t r;
static uint8_t report[64];

// The same layout as SDL's EncodeHDRumble(): 10 bits each, from the lowest one on
static void make(unsigned high_tone, unsigned high, unsigned low_tone, unsigned low)
{
    memset(report, 0, sizeof(report));
    report[0] = 0x01;
    report[1] = 0x53;
    uint64_t all = high_tone | (uint64_t)high << 10 | (uint64_t)low_tone << 20 | (uint64_t)low << 30;
    for (int i = 0; i < 5; i++) report[2 + i] = (uint8_t)(all >> (8 * i));
}

static uint8_t strength(unsigned high, unsigned low)
{
    memset(&r, 0, sizeof(r));
    make(0x187, high, 0x112, low);
    joycon2_rumble_report(&r, report, sizeof(report), 1000);
    return joycon2_rumble_now(&r, 1000);
}

static void test_strength(void)
{
    CHECK(strength(0, 0) == 0 && strength(2, 2) == 0 && strength(0, 2) == 0);
    CHECK(strength(3, 0) > 0 && strength(0, 3) > 0);
    CHECK(strength(453, 0) == 255 && strength(0, 453) == 255 && strength(1023, 1023) == 255);
    int before = 0;
    for (unsigned v = 0; v < 1024; v++) {
        int high = strength(v, 0), low = strength(0, v), both = strength(v, v / 2);
        CHECK(high == low && high == both && high >= before && high - before <= 2);
        before = high;
    }
    CHECK(strength(226, 0) >= 126 && strength(226, 0) <= 129);
    // The tones do not matter
    for (unsigned tone = 0; tone < 1024; tone++) {
        make(tone, 0, 1023 - tone, 0);
        joycon2_rumble_report(&r, report, sizeof(report), 1000);
        CHECK(joycon2_rumble_now(&r, 1000) == 0);
        make(tone, 200, 1023 - tone, 100);
        joycon2_rumble_report(&r, report, sizeof(report), 1000);
        CHECK(joycon2_rumble_now(&r, 1000) == strength(200, 100));
    }
}

static void test_time(void)
{
    uint32_t now = 0xFFFF0000u;  // the clock turns over on the way
    memset(&r, 0, sizeof(r));
    CHECK(joycon2_rumble_now(&r, now) == 0);
    make(0x187, 300, 0x112, 300);
    joycon2_rumble_report(&r, report, sizeof(report), now);
    CHECK(joycon2_rumble_now(&r, now) > 0 && joycon2_rumble_now(&r, now + 900000) > 0);
    CHECK(joycon2_rumble_now(&r, now + 1100000) == 0);  // the host has gone
    CHECK(joycon2_rumble_now(&r, now + 1200000) == 0);
    joycon2_rumble_report(&r, report, sizeof(report), now);
    make(0x187, 0, 0x112, 0);
    joycon2_rumble_report(&r, report, sizeof(report), now + 10);
    CHECK(joycon2_rumble_now(&r, now + 10) == 0);

    // Not for us, or too short
    make(0x187, 300, 0x112, 300);
    for (uint16_t len = 0; len < 7; len++) joycon2_rumble_report(&r, report, len, now);
    report[0] = 0x02;
    joycon2_rumble_report(&r, report, sizeof(report), now);
    CHECK(joycon2_rumble_now(&r, now) == 0);
}

static void test_samples(void)
{
    static const struct { uint8_t beats; int least_ms, most_ms; } expected[8] = {
        { 0, 0, 0 }, { 1, 900, 1100 }, { 2, 400, 800 }, { 2, 100, 200 }, { 2, 200, 400 }, { 2, 100, 200 }, { 1, 50, 120 }, { 1, 50, 120 },
    };
    for (int id = 0; id < 256; id++) {
        memset(&r, 0, sizeof(r));
        joycon2_rumble_sample(&r, (uint8_t)id);
        uint32_t start = 0xFFFFFF00u;
        int beats = 0, on = 0;
        bool before = false;
        for (int ms = 0; ms < 3000; ms++) {
            bool now = joycon2_rumble_now(&r, start + (uint32_t)ms * 1000) > 0;
            beats += now && !before;
            on += now;
            before = now;
        }
        CHECK(beats == (id < 8 ? expected[id].beats : 0));
        CHECK(id >= 8 ? on == 0 : on >= expected[id].least_ms && on <= expected[id].most_ms);
        CHECK(!before);
    }
    // Sample 2 is the search for a controller, told once each time
    memset(&r, 0, sizeof(r));
    CHECK(!joycon2_rumble_searched(&r));
    for (int id = 0; id < 256; id++) {
        joycon2_rumble_sample(&r, (uint8_t)id);
        CHECK(joycon2_rumble_searched(&r) == (id == 2) && !joycon2_rumble_searched(&r));
    }
    joycon2_rumble_sample(&r, 2);
    joycon2_rumble_sample(&r, 0);  // found before anybody could tell
    CHECK(!joycon2_rumble_searched(&r));
    // 0 stops it. Reports of a silent game do not, and a stronger vibration wins.
    joycon2_rumble_sample(&r, 1);
    CHECK(joycon2_rumble_now(&r, 5000) == 140);
    make(0x187, 0, 0x112, 2);
    joycon2_rumble_report(&r, report, sizeof(report), 6000);
    CHECK(joycon2_rumble_now(&r, 6000) == 140);
    make(0x187, 453, 0x112, 0);
    joycon2_rumble_report(&r, report, sizeof(report), 7000);
    CHECK(joycon2_rumble_now(&r, 7000) == 255);
    make(0x187, 0, 0x112, 0);
    joycon2_rumble_report(&r, report, sizeof(report), 8000);
    joycon2_rumble_sample(&r, 0);
    CHECK(joycon2_rumble_now(&r, 8000) == 0);
}

int main(void)
{
    test_strength();
    test_time();
    test_samples();
    printf("test_joycon2_rumble: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
