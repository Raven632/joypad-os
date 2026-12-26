// test_switch_back.c - PC tests for src/usb/usbd/switch_pro/switch_back.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_back.h"
#include "core/buttons.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

#define CAPTURE JP_BUTTON_A2
#define L4 JP_BUTTON_L4
static const uint32_t back_button[4] = { JP_BUTTON_L4, JP_BUTTON_R4, JP_BUTTON_L5, JP_BUTTON_R5 };
static switch_back_t back;
static uint32_t now;   // ms
static uint32_t seen;  // by the host

static bool press(uint32_t buttons)
{
    bool swap = switch_back_update(&back, buttons, now);
    seen = switch_back_apply(&back, buttons);
    return swap;
}

// Nothing may happen by itself while the buttons stay the same
static void wait(uint32_t buttons, uint32_t ms)
{
    uint32_t shown = seen;
    for (uint32_t i = 0; i < ms; i++, now++) CHECK(!press(buttons) && seen == shown);
}

// The settings as the page packs them
static void pack(const uint8_t job[4], uint8_t off, uint8_t stored[SWITCH_BACK_STORED_LEN])
{
    uint32_t packed = (uint32_t)off << 20;
    for (int i = 0; i < 4; i++) packed |= (uint32_t)job[i] << (5 * i);
    for (int i = 0; i < 3; i++) stored[i] = (uint8_t)(packed >> (8 * i));
}

static void test_swap(void)
{
    const uint32_t other = JP_BUTTON_B1 | JP_BUTTON_L1;
    switch_back_init(&back, NULL);
    CHECK(!press(0));

    // Held for a second: once. The rest passes, the two do not, until they are let go
    for (int round = 0; round < 3; round++) {
        CHECK(!press(L4) && seen == 0);
        CHECK(!press(L4 | CAPTURE | other) && seen == other);
        wait(L4 | CAPTURE | other, SWITCH_BACK_HOLD_MS);
        CHECK(press(L4 | CAPTURE | other) && seen == other);
        wait(L4 | CAPTURE | other, 5000);
        if (round == 0) CHECK(!press(L4) && seen == 0);
        if (round == 1) CHECK(!press(CAPTURE) && seen == 0);
        CHECK(!press(0) && seen == 0);
        CHECK(!press(CAPTURE) && seen == CAPTURE);
        CHECK(!press(0));
    }

    // Any shorter: nothing at all, whichever is let go first
    static const uint32_t ms[] = { 0, 1, 50, 300, 700, SWITCH_BACK_HOLD_MS - 1 };
    for (unsigned i = 0; i < sizeof(ms) / sizeof(ms[0]); i++) {
        for (int first = 0; first < 3; first++) {
            uint32_t left = first == 0 ? L4 : first == 1 ? CAPTURE : 0;
            press(L4);
            CHECK(!press(L4 | CAPTURE) && seen == 0);
            wait(L4 | CAPTURE, ms[i]);
            CHECK(!press(left) && seen == 0);
            wait(left, 3000);
            CHECK(!press(0) && seen == 0);
        }
    }

    // Two short ones do not add up to a long one
    press(L4);
    press(L4 | CAPTURE);
    wait(L4 | CAPTURE, 600);
    CHECK(!press(L4));
    CHECK(!press(L4 | CAPTURE));
    wait(L4 | CAPTURE, SWITCH_BACK_HOLD_MS);
    CHECK(press(L4 | CAPTURE));
    CHECK(!press(0));

    // The regular calls may come late, but one that comes too late to see it held does not count
    press(L4);
    press(L4 | CAPTURE);
    now += 5000;
    CHECK(!press(0));
}

static void test_others(void)
{
    // Capture alone is an ordinary button, also when L4 follows
    switch_back_init(&back, NULL);
    press(0);
    CHECK(!press(CAPTURE) && seen == CAPTURE);
    wait(CAPTURE, 3000);
    CHECK(!press(CAPTURE | L4) && seen == CAPTURE);
    wait(CAPTURE | L4, 3000);
    CHECK(!press(L4) && !press(0));

    // The other back buttons have no combination: Capture gets through
    for (int i = 1; i < 4; i++) {
        press(back_button[i]);
        CHECK(!press(back_button[i] | CAPTURE) && seen == CAPTURE);
        wait(back_button[i] | CAPTURE, 3000);
        CHECK(!press(back_button[i]) && !press(0));
    }

    // Sony controllers report a click of the touchpad as Capture and L4 or R4 in the same report
    for (int i = 0; i < 2; i++) {
        CHECK(!press(back_button[i] | CAPTURE) && seen == CAPTURE);
        wait(back_button[i] | CAPTURE, 3000);
        CHECK(!press(back_button[i ^ 1] | CAPTURE) && seen == CAPTURE);  // the finger slides
        wait(back_button[i ^ 1] | CAPTURE, 3000);
        CHECK(!press(0) && seen == 0);
    }
}

// The controller disappears in the middle
static void test_cancel(void)
{
    switch_back_init(&back, NULL);
    press(0);
    press(L4);
    press(L4 | CAPTURE);
    wait(L4 | CAPTURE, 900);
    switch_back_cancel(&back);
    wait(L4 | CAPTURE, 3000);  // the last buttons may stay for a while
    CHECK(!press(0) && seen == 0);
    wait(0, 2000);
    press(L4);
    press(L4 | CAPTURE);
    wait(L4 | CAPTURE, SWITCH_BACK_HOLD_MS);
    CHECK(press(L4 | CAPTURE));
}

static void test_jobs(void)
{
    uint8_t stored[SWITCH_BACK_STORED_LEN];
    for (int i = 0; i < 4; i++) {
        for (uint8_t bit = 0; bit < 18; bit++) {
            uint8_t job[4] = { 0 };
            job[i] = bit + 1;
            pack(job, 0, stored);
            switch_back_init(&back, stored);
            CHECK(!press(0) && seen == 0);
            CHECK(!press(back_button[i]) && seen == 1u << bit);
            wait(back_button[i], 1500);
            CHECK(!press(back_button[i] | JP_BUTTON_B1) && seen == (1u << bit | JP_BUTTON_B1));
            CHECK(!press(0) && seen == 0);
        }
    }

    // Four different ones, together, and none disturbs another
    static const uint8_t four[4] = { 1, 18, 7, 16 };  // B1, Capture, L2, right
    static const uint32_t job[4] = { JP_BUTTON_B1, CAPTURE, JP_BUTTON_L2, JP_BUTTON_DR };
    pack(four, 0, stored);
    switch_back_init(&back, stored);
    press(0);
    for (int set = 0; set < 16; set++) {
        uint32_t held = 0, expected = 0;
        for (int i = 0; i < 4; i++) {
            if (!(set >> i & 1)) continue;
            held |= back_button[i];
            expected |= job[i];
        }
        CHECK(!press(held) && seen == expected && !press(0));
    }
    // R4 repeats Capture. That is no combination
    press(L4);
    CHECK(!press(L4 | JP_BUTTON_R4));
    wait(L4 | JP_BUTTON_R4, 3000);
    press(0);

    // The combination takes the job's button back from the host, also after a change of mode
    CHECK(!press(L4) && seen == JP_BUTTON_B1);
    CHECK(!press(L4 | CAPTURE) && seen == 0);
    wait(L4 | CAPTURE, SWITCH_BACK_HOLD_MS);
    CHECK(press(L4 | CAPTURE) && seen == 0);
    switch_back_init(&back, stored);
    CHECK(switch_back_apply(&back, back.before) == 0);  // before the first event
    CHECK(!press(L4 | CAPTURE) && seen == 0);
    wait(L4 | CAPTURE, 3000);                           // not back again at once
    CHECK(!press(L4) && seen == 0);
    CHECK(!press(0));
    CHECK(!press(L4) && seen == JP_BUTTON_B1);
    press(0);

    // New settings while a button is held
    static const uint8_t none[SWITCH_BACK_STORED_LEN];
    CHECK(!press(L4) && seen == JP_BUTTON_B1);
    switch_back_load(&back, none);
    CHECK(!press(L4) && seen == 0);
    press(L4 | CAPTURE);
    wait(L4 | CAPTURE, 500);
    switch_back_load(&back, stored);
    wait(L4 | CAPTURE, SWITCH_BACK_HOLD_MS - 500);
    CHECK(press(L4 | CAPTURE) && seen == 0);
}

// The gyroscope is put straight by a button that the console does not hear of
static void test_center(void)
{
    uint8_t stored[SWITCH_BACK_STORED_LEN];
    for (int i = 0; i < 4; i++) {
        uint8_t job[4] = { 1, 2, 3, 4 };
        job[i] = SWITCH_BACK_CENTER;
        pack(job, 0, stored);
        switch_back_init(&back, stored);
        press(back_button[i]);
        CHECK(!switch_back_center(&back, back_button[i]));  // still down from the change of the mode
        press(0);
        CHECK(!switch_back_center(&back, 0));
        for (int other = 0; other < 4; other++) {
            press(back_button[other]);
            CHECK(switch_back_center(&back, back_button[other]) == (other == i));
            CHECK(seen == (other == i ? 0 : 1u << other));
            press(0);
        }
        uint32_t all = JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5;
        press(all | JP_BUTTON_L1);
        CHECK(switch_back_center(&back, all) && seen == ((0xFu & ~(1u << i)) | JP_BUTTON_L1));
        press(0);
        // As a part of the combination it does nothing
        press(L4);
        press(L4 | CAPTURE);
        CHECK(!switch_back_center(&back, L4 | CAPTURE) && seen == 0);
        press(0);
    }
}

static void test_storage(void)
{
    // Every state is understood, and nonsense switches nothing off
    for (uint8_t off = 0; off < 16; off++) {
        uint8_t stored[3];
        static const uint8_t job[4] = { 0, 13, 0, 0 };
        pack(job, off, stored);
        switch_back_init(&back, stored);
        CHECK(back.off == (off < 8 ? off : 0) && back.job[1] == 13 && !back.job[0] && !back.job[2] && !back.job[3]);
    }
    // Whatever the settings contain, only real buttons come out
    for (uint32_t value = 0; value < 1u << 24; value += 4093) {
        uint8_t stored[3] = { (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16) };
        switch_back_init(&back, stored);
        press(0);
        press(JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5);
        CHECK(!(seen >> 18) && back.off < 8);
    }
    uint8_t erased[3] = { 0xFF, 0xFF, 0xFF };
    switch_back_init(&back, erased);
    CHECK(!back.off && !back.job[0] && !back.job[1] && !back.job[2] && !back.job[3]);
}

int main(void)
{
    now = 0;
    test_swap();
    test_others();
    test_cancel();
    now = UINT32_MAX - 5000;  // the clock starts again from zero after 49 days
    test_swap();
    now = UINT32_MAX - 1500;
    test_jobs();
    test_center();
    test_storage();
    printf("switch_back: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
