// test_switch_wake.c - PC tests for src/usb/usbd/switch_pro/switch_wake.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_wake.h"
#include <stdio.h>

static int failures, checks;

#define CHECK_EQ(actual, expected) do { \
    long a_ = (long)(actual), e_ = (long)(expected); \
    checks++; \
    if (a_ != e_) { \
        failures++; \
        printf("%s:%d: %s = %ld, expected %ld\n", __FILE__, __LINE__, #actual, a_, e_); \
    } \
} while (0)

static switch_wake_t w;
static uint32_t now;
static bool awake, home, allowed;
static uint8_t on_count;
static int resumes, disconnects, connects;
static uint32_t disconnected_at, connected_at;

// Run the main loop for a while and count what the board does.
static void run(uint32_t ms)
{
    for (uint32_t end = now + ms; now != end; now++) {
        switch (switch_wake_update(&w, awake, home, on_count, now)) {
            case SWITCH_WAKE_RESUME:
                resumes++;
                if (!allowed) switch_wake_refused(&w, now);
                break;
            case SWITCH_WAKE_DISCONNECT: disconnects++; disconnected_at = now; break;
            case SWITCH_WAKE_CONNECT: connects++; connected_at = now; break;
            default: break;
        }
    }
}

static void press(uint32_t ms) { home = true; run(ms); home = false; run(50); }

static void start(bool resume_allowed)
{
    allowed = resume_allowed;
    awake = home = false;
    resumes = disconnects = connects = 0;
    switch_wake_init(&w, on_count);
    awake = true;
    run(100);
}

static void expect(int line, int r, int d, int c)
{
    checks++;
    if (resumes != r || disconnects != d || connects != c) {
        failures++;
        printf("%s:%d: resume %d, disconnect %d, connect %d; expected %d %d %d\n",
               __FILE__, line, resumes, disconnects, connects, r, d, c);
    }
}
#define EXPECT(r, d, c) expect(__LINE__, r, d, c)

// Steam + Y: the driver hides Steam as soon as Y joins it, which looks like letting go
static void test_home_taken(void)
{
    for (int late = 0; late < 900; late += 150) {
        start(true);
        awake = false;
        run(5000);
        home = true;
        run(100 + late);
        switch_wake_home_taken(&w);
        home = false;
        run(20000);
        EXPECT(0, 0, 0);
        press(200);  // the next press counts again
        EXPECT(1, 0, 0);
        run(7000);
        EXPECT(1, 1, 1);
    }
    // Home was let go in time: too late to take it back
    start(true);
    awake = false;
    run(5000);
    press(200);
    switch_wake_home_taken(&w);
    run(7000);
    EXPECT(1, 1, 1);
}

static void test_short_press(void)
{
    start(true);
    press(100);
    EXPECT(0, 0, 0);  // the host is awake
    awake = false;
    run(10000);
    EXPECT(0, 0, 0);  // asleep, nobody touches Home
    home = true;
    run(200);
    EXPECT(0, 0, 0);  // it may still become a long press
    home = false;
    run(1);
    EXPECT(1, 0, 0);
    run(2000);
    awake = true;
    run(20000);
    EXPECT(1, 0, 0);  // the host woke up, no more attempts

    awake = false;  // and the next night
    run(1000);
    press(100);
    EXPECT(2, 0, 0);
}

static void test_presses_that_do_not_count(void)
{
    // Put to sleep with Home still held down.
    start(true);
    home = true;
    run(300);
    awake = false;
    run(300);
    home = false;
    run(10000);
    EXPECT(0, 0, 0);

    // A long press switches the controller off. It ends when the controller goes.
    press(5000);
    run(10000);
    EXPECT(0, 0, 0);
    press(999);
    EXPECT(1, 0, 0);
}

static void test_controller_switched_on(void)
{
    start(true);
    on_count++;
    run(100);
    EXPECT(0, 0, 0);  // awake: nothing to do, and it is not saved for later
    awake = false;
    run(5000);
    EXPECT(0, 0, 0);
    on_count++;
    home = true;  // Home is what switched it on, and may still be down
    run(300);
    home = false;
    run(300);
    EXPECT(1, 0, 0);
}

static void test_reconnect(void)
{
    // The signal is allowed but does not help.
    start(true);
    awake = false;
    run(1000);
    uint32_t asked = now + 100;
    press(100);
    run(4000);
    EXPECT(1, 0, 0);
    press(100);  // impatient
    run(6000);
    EXPECT(1, 1, 1);
    CHECK_EQ(disconnected_at - asked, 5000);
    CHECK_EQ(connected_at - disconnected_at, 250);
    run(60000);
    EXPECT(1, 1, 1);

    // The host forbids the signal: reconnect at once, and again on the next press.
    start(false);
    awake = false;
    run(1000);
    press(100);
    run(1000);
    EXPECT(1, 1, 1);
    CHECK_EQ(disconnected_at - connected_at, (uint32_t)-250);
    press(100);
    run(1000);
    EXPECT(2, 2, 2);
}

static void test_always_comes_back(void)
{
    // The host may wake up at the very moment when we are off the bus.
    start(false);
    awake = false;
    run(1000);
    press(100);
    EXPECT(1, 1, 0);
    awake = true;
    run(1000);
    EXPECT(1, 1, 1);
}

static void test_no_host_yet(void)
{
    // Powered, but no host has ever used us: do not flap on the bus.
    start(true);
    switch_wake_init(&w, on_count);
    awake = false;
    run(1000);
    press(100);
    on_count++;
    run(10000);
    EXPECT(0, 0, 0);
}

int main(void)
{
    for (int i = 0; i < 2; i++) {
        test_short_press();
        test_home_taken();
        test_presses_that_do_not_count();
        test_controller_switched_on();
        test_reconnect();
        test_always_comes_back();
        test_no_host_yet();
        now = UINT32_MAX - 20000;  // again, while the millisecond clock wraps
        on_count = 254;
    }
    printf("switch_wake: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
