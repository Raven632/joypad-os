// test_pair_return.c - PC tests for src/usb/usbd/hub/pair_return.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "pair_return.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;
#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { \
        failures++; \
        printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
    } \
} while (0)

// A host that can be told what to do, and a clock that also runs over
static pair_return_t r;
static pair_return_now_t now;
static uint32_t ms;
static bool frames, ask[PAIR_HALVES];
static int left, came_back;
static uint32_t left_at, back_at;

static void begin(uint32_t start)
{
    pair_return_init(&r);
    memset(&now, 0, sizeof(now));
    ms = start;
    frames = ask[0] = ask[1] = true;
    now.ready[0] = now.ready[1] = true;
    left = came_back = 0;
}

static void run(uint32_t for_ms)
{
    for (uint32_t i = 0; i < for_ms; i++) {
        ms++;
        if (frames) now.frame = (uint16_t)((now.frame + 1) & 0x7FF);
        for (int h = 0; h < PAIR_HALVES; h++) if (ask[h] && ms % 4 == 0) now.tokens[h]++;
        switch (pair_return_update(&r, &now, ms)) {
            case PAIR_RETURN_LEAVE: left++; left_at = ms; CHECK(left == came_back + 1); break;
            case PAIR_RETURN_COME_BACK: came_back++; back_at = ms; CHECK(left == came_back); break;
            default: break;
        }
    }
}

static void press(void)
{
    now.buttons = 1;
    run(50);
    now.buttons = 0;
    run(50);
}

static void stop_asking(void)
{
    ask[0] = ask[1] = false;
}

static void test_game(uint32_t start)
{
    begin(start);
    pair_return_command(&r, 0x0C, 0x02);
    for (int i = 0; i < 100; i++) press();
    CHECK(!left && !r.lost);

    // The console stops: nothing happens until somebody presses a button
    stop_asking();
    run(1900);
    CHECK(!r.lost);
    press();
    CHECK(!left);
    run(200);
    CHECK(r.lost && !left);
    run(60000);
    CHECK(r.lost && !left);
    press();
    CHECK(left == 1 && !came_back);
    run(400);
    CHECK(came_back == 1 && back_at - left_at == 250);
    ask[0] = ask[1] = true;
    for (int i = 0; i < 100; i++) press();
    CHECK(left == 1 && !r.lost);
}

// It does not come: again with the next press, but not too often
static void test_again(void)
{
    begin(0);
    pair_return_command(&r, 0x0C, 0x02);
    stop_asking();
    now.ready[0] = now.ready[1] = false;
    run(3000);
    for (int i = 0; i < 200; i++) press();  // 20 s
    CHECK(left == 4 && came_back == 4);
    // A button that is held is one press
    begin(0);
    pair_return_command(&r, 0x0C, 0x02);
    stop_asking();
    now.buttons = 1;
    run(20000);
    CHECK(!left && r.lost);
    now.buttons = 3;
    run(20000);
    CHECK(left == 1 && came_back == 1);
}

static void test_one_half(void)
{
    begin(0);
    pair_return_command(&r, 0x0C, 0x02);
    ask[0] = false;
    run(5000);
    press();
    CHECK(!r.lost && !left);  // the other one works
    now.ready[1] = false;     // asked, but it may not say anything
    run(5000);
    CHECK(r.lost);
    press();
    CHECK(left == 1);
}

static void test_others(void)
{
    // A PC sends no commands
    begin(0);
    stop_asking();
    run(5000);
    press();
    CHECK(!r.lost && !left);

    // The bus sleeps: that is a matter of switch_wake
    begin(0);
    pair_return_command(&r, 0x0C, 0x02);
    stop_asking();
    frames = false;
    run(60000);
    press();
    CHECK(!r.lost && !left);
    frames = true;  // it wakes up and has time to set us up
    run(1400);
    press();
    CHECK(!left);

    // The console says that it goes to sleep, and the bus stays awake
    begin(0);
    pair_return_command(&r, 0x0C, 0x02);
    pair_return_command(&r, 0x06, 0x02);
    stop_asking();
    run(5000);
    press();
    CHECK(r.lost && r.shut_down && !left);
    pair_return_command(&r, 0x06, 0x03);  // something else
    CHECK(!r.shut_down);
}

int main(void)
{
    test_game(0);
    test_game(UINT32_MAX - 3000);
    test_game(UINT32_MAX - 73000);
    test_again();
    test_one_half();
    test_others();
    printf("pair_return: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
