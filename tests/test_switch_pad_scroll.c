// test_switch_pad_scroll.c - PC tests for src/usb/usbd/switch_pro/switch_pad_scroll.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_pad_scroll.h"
#include "core/buttons.h"
#include "pad_recording.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

static const uint32_t directions[4] = { JP_BUTTON_DU, JP_BUTTON_DR, JP_BUTTON_DD, JP_BUTTON_DL };
enum { UP, RIGHT, DOWN, LEFT };

static switch_pad_scroll_t pad;
static uint32_t now;        // microseconds
static double fx, fy;       // the finger
static uint32_t real;       // buttons of the controller
static uint32_t out;        // what the host sees
static int steps[4], total;
static uint32_t changed;    // when the D-pad changed last

static void start(void)
{
    memset(&pad, 0, sizeof(pad));
    memset(steps, 0, sizeof(steps));
    total = 0;
    real = out = 0;
    now += 1000000;
    changed = now - 1000000;  // the D-pad has been quiet for long
}

static void report(void)
{
    uint32_t before = out;
    out = switch_pad_scroll_apply(&pad, now, real);
    for (int i = 0; i < 4; i++) {
        bool is = out & directions[i], was = before & directions[i];
        if (is == was || real) continue;
        // A menu at 60 frames per second has to see every press and every pause.
        CHECK(now - changed >= 24000);
        changed = now;
        if (is) steps[i]++, total++;
    }
}

// The finger moves in a line for ms; events every 4 ms, reports every 8 ms.
static void move(double dx, double dy, int ms, bool clicked)
{
    double x0 = fx, y0 = fy;
    for (int t = 4; t <= ms; t += 4) {
        now += 4000;
        fx = x0 + dx * t / ms;
        fy = y0 + dy * t / ms;
        switch_pad_scroll_touch(&pad, true, clicked, (uint16_t)fx, (uint16_t)fy);
        if (t % 8 == 0) report();
    }
}

static void land(double x, double y)
{
    fx = x, fy = y;
    switch_pad_scroll_touch(&pad, true, false, (uint16_t)x, (uint16_t)y);
}

static void lift(int ms)
{
    switch_pad_scroll_touch(&pad, false, false, 0, 0);
    for (int t = 0; t < ms; t += 8) now += 8000, report();
}

static void test_steps(void)
{
    static const struct { int dx, dy, direction; } ways[] = {
        { 1, 0, RIGHT }, { -1, 0, LEFT }, { 0, -1, UP }, { 0, 1, DOWN },
    };
    static const struct { int distance, steps; } cases[] = {
        { 1900, 0 }, { 4800, 0 }, { 5200, 1 }, { 12800, 1 }, { 13200, 2 }, { 29200, 4 }, { 61200, 8 },
    };
    static const int times[] = { 80, 160, 400, 1000 };
    for (int w = 0; w < 4; w++) for (int c = 0; c < 7; c++) for (int t = 0; t < 4; t++) for (int drift = -1; drift <= 1; drift++) {
        double d = cases[c].distance, side = drift * d * 0.4;  // not quite straight
        start();
        land(32768 - ways[w].dx * d / 2 - ways[w].dy * side / 2, 32768 - ways[w].dy * d / 2 - ways[w].dx * side / 2);
        move(ways[w].dx * d + ways[w].dy * side, ways[w].dy * d + ways[w].dx * side, times[t], false);
        lift(800);
        CHECK(steps[ways[w].direction] == cases[c].steps);
        CHECK(total == cases[c].steps);
        CHECK(out == 0);
    }
}

static void test_turn_and_stop(void)
{
    // There and back again
    start();
    land(10000, 30000);
    move(22000, 0, 600, false);
    CHECK(steps[RIGHT] == 3 && total == 3);
    move(-17500, 0, 600, false);
    CHECK(steps[LEFT] == 2 && total == 5);

    // Steps of a quick swipe still run after it, until the finger comes down again.
    start();
    land(2000, 30000);
    move(61200, 0, 80, false);
    lift(80);
    int before = total;
    CHECK(before >= 1 && before <= 3);
    land(30000, 30000);
    move(0, 0, 800, false);
    CHECK(total <= before + 1);

    // The same place reached by several swipes; an unseen lift is no swipe back.
    start();
    for (int i = 0; i < 3; i++) {
        land(10000, 30000);
        move(30000, 0, 400, false);
        move(0, 0, 200, false);
    }
    CHECK(steps[RIGHT] == 12 && total == 12);
}

static void test_real_finger(void)
{
    // 12.4 s at rest, then a slow movement over half of the pad
    for (int scale = 10; scale <= 15; scale += 5) {
        start();
        int length = sizeof(rest_then_slow) / sizeof(rest_then_slow[0]);
        double x = 32768 + rest_then_slow[0][0], y = 32767 - rest_then_slow[0][1];
        for (int i = 0; i < length && (scale == 10 || i < 1550); i++) {
            if (i) x += rest_then_slow[i][0] * scale / 10.0, y -= rest_then_slow[i][1] * scale / 10.0;
            now += 8000;
            switch_pad_scroll_touch(&pad, true, false, (uint16_t)x, (uint16_t)y);
            report();
            if (i == 1550) CHECK(total == 0);
        }
        lift(400);
        CHECK(steps[RIGHT] == (scale == 10 ? 4 : 0) && total == steps[RIGHT]);
    }
    start();
    double x = 32768 + landing[0][0], y = 32767 - landing[0][1];
    for (unsigned i = 0; i < sizeof(landing) / sizeof(landing[0]); i++) {
        if (i) x += landing[i][0], y -= landing[i][1];
        now += 8000;
        switch_pad_scroll_touch(&pad, true, false, (uint16_t)x, (uint16_t)y);
        report();
    }
    CHECK(total == 0);
}

static void test_click(void)
{
    // Pressing is A for as long as it lasts, however much the finger rolls.
    start();
    land(30000, 30000);
    move(1000, 0, 40, false);
    CHECK(out == 0);
    move(9000, 0, 200, true);
    CHECK(out == JP_BUTTON_B2 && total == 0);
    move(1000, 0, 80, false);
    CHECK(out == 0 && total == 0);
    move(6000, 0, 200, false);
    lift(200);
    CHECK(steps[RIGHT] == 1 && total == 1);

    // Pressing chooses what is selected now: no step may follow or go along with it.
    start();
    land(2000, 30000);
    move(61200, 0, 80, false);
    int before = total;
    changed = now - 1000000;  // the press may be cut short here
    move(0, 0, 200, true);
    CHECK(total == before && out == JP_BUTTON_B2);
    move(0, 0, 400, false);
    CHECK(total == before && out == 0);
}

static void test_real_buttons(void)
{
    // Without a finger every button passes unchanged.
    start();
    for (int i = 0; i < 26; i++) {
        real = 1u << i;
        now += 8000;
        report();
        CHECK(out == real);
    }
    // The real D-pad wins, other buttons go along with the steps.
    start();
    land(2000, 30000);
    real = JP_BUTTON_DU;
    move(30000, 0, 200, false);
    CHECK(out == JP_BUTTON_DU);
    start();
    land(2000, 30000);
    real = JP_BUTTON_L1;
    bool both = false;
    for (int i = 0; i < 10; i++) {
        move(1000, 0, 16, false);
        CHECK(out & JP_BUTTON_L1);
        both = both || (out == (JP_BUTTON_L1 | JP_BUTTON_DR));
    }
    CHECK(both);
}

int main(void)
{
    for (int i = 0; i < 2; i++) {
        test_steps();
        test_turn_and_stop();
        test_real_finger();
        test_click();
        test_real_buttons();
        now = UINT32_MAX - 1100000;  // again, while the microsecond clock wraps
    }
    printf("switch_pad_scroll: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
