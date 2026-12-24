// test_switch_pad_mouse.c - PC tests for src/usb/usbd/joycon2/switch_pad_mouse.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_pad_mouse.h"
#include "pad_recording.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

static switch_pad_mouse_t pad;
static uint32_t now = 0xFFF00000u;  // the clock turns over during the tests
static double fx, fy;               // the finger
static int cx, cy, path;            // the cursor and how far it went
static bool in_use;

static void start(void)
{
    memset(&pad, 0, sizeof(pad));
    now += 1000000;
    cx = cy = path = 0;
}

static void report(void)
{
    int16_t dx, dy;
    in_use = switch_pad_mouse_take(&pad, now, &dx, &dy);
    cx += dx;
    cy += dy;
    path += abs(dx) + abs(dy);
}

static void finger(bool touching, bool clicked)
{
    now += 4000;
    switch_pad_mouse_touch(&pad, now, touching, clicked, (uint16_t)fx, (uint16_t)fy);
    report();
}

static void move(double dx, double dy, int ms, bool clicked)
{
    double x0 = fx, y0 = fy;
    for (int t = 4; t <= ms; t += 4) {
        fx = x0 + dx * t / ms;
        fy = y0 + dy * t / ms;
        finger(true, clicked);
    }
}

static void put(double x, double y)
{
    fx = x;
    fy = y;
    finger(true, false);
}

static void test_way(void)
{
    // Any direction and speed: 16 units are a step, a little is lost at the start
    static const int ways[][2] = { { 20000, 0 }, { -20000, 0 }, { 0, 20000 }, { 0, -20000 }, { 12000, -9000 } };
    for (int ms = 80; ms <= 4000; ms *= 2) {
        for (int i = 0; i < 5; i++) {
            start();
            put(32768, 32768);
            move(0, 0, 200, false);
            CHECK(path == 0 && in_use);
            move(ways[i][0], ways[i][1], ms, false);
            int lost = ms <= 1280 ? 65 : 115;  // very slow: noticed at the second look only
            CHECK(abs(cx - ways[i][0] / 16) <= lost && abs(cy - ways[i][1] / 16) <= lost);
            int x = cx, y = cy;
            finger(false, false);
            for (int k = 0; k < 10; k++) report();
            CHECK(cx == x && cy == y);
        }
    }

    // Lifted and put down elsewhere: the cursor stays. Also when the events in between are lost.
    start();
    put(10000, 10000);
    move(0, 0, 200, false);
    finger(false, false);
    put(50000, 50000);
    move(0, 0, 200, false);
    put(9000, 40000);
    move(0, 0, 200, false);
    CHECK(path == 0);

    // Slow steps add up, nothing gets lost between two reports
    start();
    put(10000, 20000);
    move(0, 0, 200, false);
    move(3000, 0, 400, false);
    int before = cx;
    for (int i = 0; i < 2000; i++) {
        fx += 20;  // a third of the slow movement in the recording
        finger(true, false);
    }
    CHECK(abs(cx - before - 40000 / 16) <= 1);
}

static void test_rest(void)
{
    // A real finger: 12 s of rest, then a slow movement to the right
    int length = sizeof(rest_then_slow) / sizeof(rest_then_slow[0]);
    start();
    fx = 32768;
    fy = 32767;
    int resting = 0;
    for (int i = 0; i < length; i++) {
        fx += rest_then_slow[i][0];
        fy -= rest_then_slow[i][1];
        now += 4000;
        finger(true, false);
        if (i * 8 < 12000) resting = path;
        if (i * 8 == 14000) cx = 0;
    }
    printf("  rest of 12 s: the cursor goes %d steps, then %d to the right\n", resting, cx);
    CHECK(resting == 0);
    CHECK(cx > 300);

    // A real landing: the finger rolls while it comes down
    start();
    fx = 32768;
    fy = 32767;
    for (unsigned i = 0; i < sizeof(landing) / sizeof(landing[0]); i++) {
        fx += landing[i][0];
        fy -= landing[i][1];
        now += 4000;
        finger(true, false);
    }
    printf("  a landing: %d steps\n", path);
    CHECK(path == 0);
}

static void test_press(void)
{
    // Pressing shakes the finger, the click has to stay where the cursor is
    start();
    put(30000, 30000);
    move(0, 0, 300, false);
    move(900, 1500, 60, true);
    move(-300, 200, 200, true);
    move(-600, -1200, 80, false);
    CHECK(path == 0);

    // Farther is dragging
    move(0, 0, 300, false);
    move(0, 0, 100, true);
    move(16000, 0, 500, true);
    CHECK(cx > 780 && cx <= 1000 && abs(cy) <= 1);

    // Pressed in the middle of a movement: it goes on
    start();
    put(10000, 30000);
    move(0, 0, 200, false);
    move(8000, 0, 200, false);
    int before = cx;
    move(8000, 0, 200, true);
    CHECK(abs(cx - before - 500) <= 1);
}

static void test_in_use(void)
{
    start();
    report();
    CHECK(!in_use);
    put(30000, 30000);
    CHECK(in_use);
    finger(false, false);
    for (int i = 0; i < 2490; i++) {
        now += 4000;
        report();
        CHECK(in_use);
    }
    for (int i = 0; i < 20; i++) {
        now += 4000;
        report();
    }
    CHECK(!in_use);
    // It stays so, also when the clock turns over
    for (int i = 0; i < 10000; i++) {
        now += 1000000;
        report();
        CHECK(!in_use);
    }
    put(30000, 30000);
    CHECK(in_use);
}

int main(void)
{
    test_way();
    test_rest();
    test_press();
    test_in_use();
    printf("switch_pad_mouse: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
