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
static const uint32_t back_button[4] = { JP_BUTTON_L4, JP_BUTTON_R4, JP_BUTTON_L5, JP_BUTTON_R5 };
static switch_back_t back;
static uint32_t now;   // ms
static uint32_t seen;  // by the host

static switch_back_event_t press(uint32_t buttons)
{
    switch_back_event_t event = switch_back_update(&back, buttons, now);
    seen = switch_back_apply(&back, buttons);
    return event;
}

// Nothing may happen by itself while the buttons stay the same
static void wait(uint32_t buttons, uint32_t ms)
{
    uint32_t shown = seen;
    for (uint32_t i = 0; i < ms; i++, now++) CHECK(press(buttons) == SWITCH_BACK_NOTHING && seen == shown);
}

// Rising edges of the vibration during the next second
static int buzzes(uint32_t buttons, uint32_t* on_ms)
{
    int count = 0;
    bool was = false;
    *on_ms = 0;
    for (int i = 0; i < 1000; i++, now++) {
        bool on = switch_back_buzzing(&back, now);
        if (on && !was) count++;
        *on_ms += on;
        was = on;
        CHECK(press(buttons) == SWITCH_BACK_NOTHING);
    }
    return count;
}

static void restart(void)
{
    uint8_t stored[SWITCH_BACK_STORED_LEN];
    switch_back_store(&back, stored);
    switch_back_init(&back, stored);
    CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0);
}

// Holds the combination until the controller asks for a button
static void begin_choice(int i)
{
    uint32_t on_ms;
    press(back_button[i]);
    press(back_button[i] | CAPTURE);
    CHECK(!(seen & CAPTURE));
    wait(back_button[i] | CAPTURE, SWITCH_BACK_HOLD_MS);
    CHECK(!switch_back_buzzing(&back, now));
    CHECK(press(back_button[i] | CAPTURE) == SWITCH_BACK_NOTHING);
    CHECK(buzzes(back_button[i] | CAPTURE, &on_ms) == 1 && on_ms < 300);
    CHECK(press(back_button[i]) == SWITCH_BACK_NOTHING && seen == 0);
    CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0);
}

static void test_swap(void)
{
    const uint32_t other = JP_BUTTON_B1 | JP_BUTTON_L1;
    switch_back_init(&back, NULL);
    CHECK(press(0) == SWITCH_BACK_NOTHING);
    for (int i = 0; i < 4; i++) {
        for (int k = 0; k < 2; k++) {
            // Once, when Capture is let go. The rest passes, Capture does not
            press(back_button[i]);
            CHECK(seen == 0);
            CHECK(press(back_button[i] | CAPTURE | other) == SWITCH_BACK_NOTHING && seen == other);
            wait(back_button[i] | CAPTURE | other, SWITCH_BACK_HOLD_MS - 1);
            CHECK(press(back_button[i] | other) == SWITCH_BACK_SWAP && seen == other);
            wait(back_button[i] | other, 50);
            press(0);
        }
        // The back button is let go first
        press(back_button[i]);
        press(back_button[i] | CAPTURE);
        CHECK(press(CAPTURE) == SWITCH_BACK_NOTHING && seen == 0);
        CHECK(press(0) == SWITCH_BACK_SWAP && seen == 0);
    }

    // Capture alone is an ordinary button, also when a back button follows
    CHECK(press(CAPTURE) == SWITCH_BACK_NOTHING && seen == CAPTURE);
    wait(CAPTURE, 3000);
    CHECK(press(CAPTURE | JP_BUTTON_R4) == SWITCH_BACK_NOTHING && seen == CAPTURE);
    wait(CAPTURE | JP_BUTTON_R4, 3000);
    CHECK(press(JP_BUTTON_R4) == SWITCH_BACK_NOTHING && press(0) == SWITCH_BACK_NOTHING);

    // Several back buttons: a short press changes the mode, a long one does nothing
    uint32_t two = JP_BUTTON_L4 | JP_BUTTON_L5, on_ms;
    press(two);
    press(two | CAPTURE);
    CHECK(press(two) == SWITCH_BACK_SWAP && press(0) == SWITCH_BACK_NOTHING);
    press(two);
    press(two | CAPTURE);
    wait(two | CAPTURE, SWITCH_BACK_HOLD_MS + 500);
    CHECK(buzzes(two | CAPTURE, &on_ms) == 0);
    CHECK(press(two) == SWITCH_BACK_NOTHING && press(0) == SWITCH_BACK_NOTHING);
}

// Sony controllers report a click of the touchpad as Capture and L4 or R4 in the same report
static void test_touchpad_click(void)
{
    uint32_t on_ms;
    switch_back_init(&back, NULL);
    press(0);
    for (int i = 0; i < 4; i++) {
        for (int k = 0; k < 2; k++) {
            uint32_t ms = k ? SWITCH_BACK_HOLD_MS + 500 : 200;
            CHECK(press(back_button[i] | CAPTURE) == SWITCH_BACK_NOTHING && seen == CAPTURE);
            wait(back_button[i] | CAPTURE, ms);
            CHECK(press(back_button[i ^ 1] | CAPTURE) == SWITCH_BACK_NOTHING && seen == CAPTURE);  // the finger slides
            CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0 && buzzes(0, &on_ms) == 0);
        }
    }
    // A real back button is held during the click: the click's own one does not count
    press(JP_BUTTON_R5);
    press(JP_BUTTON_R5 | JP_BUTTON_L4 | CAPTURE);
    CHECK(press(0) == SWITCH_BACK_SWAP && !switch_back_is_mode(&back) && switch_back_toggle(&back, now));
    CHECK(back.off == SWITCH_OFF_MOUSE);
}

// The controller disappears in the middle of a combination: that is not letting go
static void test_cancel(void)
{
    uint32_t on_ms;
    switch_back_init(&back, NULL);
    press(0);
    for (int i = 0; i < 4; i++) {
        press(back_button[i]);
        press(back_button[i] | CAPTURE);
        wait(back_button[i] | CAPTURE, 300);
        switch_back_cancel(&back);
        CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0);
        wait(0, 2000);

        begin_choice(i);
        switch_back_cancel(&back);
        CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0);
        CHECK(press(JP_BUTTON_A1) == SWITCH_BACK_NOTHING && seen == JP_BUTTON_A1);  // an ordinary press again
        CHECK(press(0) == SWITCH_BACK_NOTHING && buzzes(0, &on_ms) == 0);
        CHECK(!back.job[i]);
    }
}

static void test_choose(void)
{
    uint32_t on_ms;
    switch_back_init(&back, NULL);
    press(0);
    for (int i = 0; i < 4; i++) {
        for (int bit = 0; bit < 18; bit++) {
            uint32_t button = 1u << bit;
            begin_choice(i);
            CHECK(press(button) == SWITCH_BACK_CHANGED && seen == 0);
            CHECK(buzzes(button, &on_ms) == 2 && on_ms < 400);
            CHECK(seen == 0);  // until it is let go
            press(0);
            CHECK(press(button) == SWITCH_BACK_NOTHING && seen == button);
            press(0);
            restart();  // the choice is stored
            CHECK(press(back_button[i]) == SWITCH_BACK_NOTHING && seen == button);
            wait(back_button[i], 3000);
            CHECK(press(back_button[i] | JP_BUTTON_B1) == SWITCH_BACK_NOTHING && seen == (button | JP_BUTTON_B1));
            CHECK(press(0) == SWITCH_BACK_NOTHING && seen == 0);
        }
    }
}

static void test_jobs(void)
{
    // Four different ones, together, and none disturbs another
    static const uint32_t job[4] = { JP_BUTTON_B1, CAPTURE, JP_BUTTON_L2, JP_BUTTON_DR };
    uint32_t on_ms;
    switch_back_init(&back, NULL);
    press(0);
    for (int i = 0; i < 4; i++) {
        begin_choice(i);
        CHECK(press(job[i]) == SWITCH_BACK_CHANGED);
        press(0);
    }
    restart();
    for (int set = 0; set < 16; set++) {
        uint32_t held = 0, expected = 0;
        for (int i = 0; i < 4; i++) {
            if (!(set >> i & 1)) continue;
            held |= back_button[i];
            expected |= job[i];
        }
        CHECK(press(held) == SWITCH_BACK_NOTHING && seen == expected);
        press(0);
    }

    // The combination takes the job's button back from the host, also after a change of mode
    CHECK(press(JP_BUTTON_L4) == SWITCH_BACK_NOTHING && seen == JP_BUTTON_B1);
    CHECK(press(JP_BUTTON_L4 | CAPTURE) == SWITCH_BACK_NOTHING && seen == 0);
    CHECK(press(JP_BUTTON_L4) == SWITCH_BACK_SWAP && seen == 0);
    uint8_t stored[SWITCH_BACK_STORED_LEN];
    switch_back_store(&back, stored);
    switch_back_init(&back, stored);
    CHECK(switch_back_apply(&back, back.before) == 0);  // before the first event
    CHECK(press(JP_BUTTON_L4 | CAPTURE) == SWITCH_BACK_NOTHING && seen == 0);
    CHECK(press(JP_BUTTON_L4) == SWITCH_BACK_NOTHING && seen == 0);
    CHECK(press(0) == SWITCH_BACK_NOTHING);
    CHECK(press(JP_BUTTON_L4) == SWITCH_BACK_NOTHING && seen == JP_BUTTON_B1);
    press(0);

    // The back button itself takes the job away, another one changes nothing
    begin_choice(0);
    CHECK(press(JP_BUTTON_R4) == SWITCH_BACK_NOTHING && seen == 0);
    CHECK(press(0) == SWITCH_BACK_NOTHING);
    CHECK(press(JP_BUTTON_L4) == SWITCH_BACK_CHANGED && seen == 0);
    CHECK(buzzes(JP_BUTTON_L4, &on_ms) == 1 && on_ms > 500);
    press(0);
    restart();
    press(JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5);
    CHECK(seen == (job[1] | job[2] | job[3]));
    press(0);

    // No choice: everything stays, and what is held then does not reach the host
    begin_choice(1);
    wait(0, SWITCH_BACK_CHOOSE_MS - 1500);
    CHECK(press(JP_BUTTON_A3) == SWITCH_BACK_NOTHING);  // the console has no such button
    now += 2000;
    CHECK(press(JP_BUTTON_L5) == SWITCH_BACK_NOTHING && seen == 0);
    wait(JP_BUTTON_L5, 100);
    press(0);
    CHECK(press(JP_BUTTON_R4) == SWITCH_BACK_NOTHING && seen == CAPTURE);
    CHECK(press(0) == SWITCH_BACK_NOTHING && buzzes(0, &on_ms) == 0);
}

static void test_toggle(void)
{
    static const uint8_t what[4] = { 0, SWITCH_OFF_GYRO, SWITCH_OFF_RUMBLE, SWITCH_OFF_MOUSE };  // L4 R4 L5 R5
    uint32_t on_ms;
    switch_back_init(&back, NULL);
    press(0);
    begin_choice(1);
    CHECK(press(JP_BUTTON_DU) == SWITCH_BACK_CHANGED);  // a job and the switches share the settings
    press(0);
    CHECK(back.off == 0);
    now += 1000;

    uint8_t expected = 0;
    for (int round = 0; round < 40; round++) {
        int i = (round * 7 + round / 4) & 3;
        press(back_button[i]);
        press(back_button[i] | CAPTURE);
        CHECK(press(back_button[i]) == SWITCH_BACK_SWAP && back.off == expected);
        expected ^= what[i];
        CHECK(switch_back_is_mode(&back) == !what[i]);  // L4 only
        CHECK(switch_back_toggle(&back, now) == (what[i] != 0) && back.off == expected);
        // One buzz = off, two = on, none = nothing belongs to it
        CHECK(buzzes(back_button[i], &on_ms) == (!what[i] ? 0 : expected & what[i] ? 1 : 2) && on_ms < 400);
        press(0);
        restart();
        CHECK(back.off == expected && back.job[0] == 0 && back.job[1] == 13 && back.job[2] == 0 && back.job[3] == 0);
    }
    CHECK(1u << (back.job[1] - 1) == JP_BUTTON_DU);

    // Several back buttons mean none of them
    press(JP_BUTTON_R4 | JP_BUTTON_L5);
    press(JP_BUTTON_R4 | JP_BUTTON_L5 | CAPTURE);
    CHECK(press(0) == SWITCH_BACK_SWAP && !switch_back_toggle(&back, now) && back.off == expected);

    // Every state survives the settings, and nonsense in them switches nothing off
    for (uint32_t bits = 0; bits < 16; bits++) {
        uint8_t stored[3] = { 0, 0, (uint8_t)(bits << 4) }, again[3];
        switch_back_init(&back, stored);
        CHECK(back.off == (bits < 8 ? bits : 0));
        switch_back_store(&back, again);
        CHECK(!memcmp(stored, again, 3) == (bits < 8));
    }
}

static void test_storage(void)
{
    // Whatever the settings contain, only real buttons come out
    for (uint32_t value = 0; value < 1u << 24; value += 4093) {
        uint8_t stored[3] = { (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16) };
        switch_back_init(&back, stored);
        press(0);
        press(JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5);
        CHECK(!(seen >> 18));
    }
    uint8_t erased[3] = { 0xFF, 0xFF, 0xFF }, empty[3] = { 0 }, again[3];
    switch_back_init(&back, erased);
    switch_back_store(&back, again);
    CHECK(!memcmp(again, empty, 3));
}

int main(void)
{
    now = 0;
    test_swap();
    test_choose();
    test_touchpad_click();
    test_cancel();
    now = UINT32_MAX - 5000;  // the clock starts again from zero after 49 days
    test_swap();
    now = UINT32_MAX - 5000;
    test_jobs();
    test_toggle();
    test_storage();
    printf("switch_back: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
