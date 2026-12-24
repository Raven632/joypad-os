// test_switch_pad_camera.c - PC tests for src/usb/usbd/switch_pro/switch_pad_camera.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_pad_camera.h"
#include "pad_recording.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)
#define CHECK_NEAR(actual, expected, allowed) do { \
    double a_ = (actual), e_ = (expected); \
    checks++; \
    if (fabs(a_ - e_) > (allowed)) { \
        failures++; \
        printf("%s:%d: %s = %.2f, expected %.2f\n", __FILE__, __LINE__, #actual, a_, e_); \
    } \
} while (0)

static switch_pad_camera_t pad;
static uint32_t now;           // microseconds
static uint32_t event_us;      // time between two input events
static uint8_t stick_x, stick_y;  // the real stick
static int out_x, out_y;       // what the host got last, from the center
static double sum_x, sum_y;    // tilt x milliseconds since start()
static int reports_with_tilt;

static void start(uint32_t event_every_us)
{
    memset(&pad, 0, sizeof(pad));
    event_us = event_every_us;
    stick_x = stick_y = 128;
    sum_x = sum_y = 0;
    reports_with_tilt = 0;
}

// The finger moves in a line at a speed in units per ms; reports leave every 8 ms.
static void finger(double* x, double* y, double vx, double vy, uint32_t ms, int tremble)
{
    for (uint32_t t = 0; t < ms * 1000; t += 250, now += 250) {
        *x += vx / 4;
        *y += vy / 4;
        if (t % event_us == 0) {
            int nx = tremble ? rand() % (2 * tremble + 1) - tremble : 0;
            int ny = tremble ? rand() % (2 * tremble + 1) - tremble : 0;
            switch_pad_camera_touch(&pad, true, (uint16_t)(*x + nx), (uint16_t)(*y + ny));
        }
        if (t % 8000 == 0) {
            uint8_t rx = stick_x, ry = stick_y;
            switch_pad_camera_apply(&pad, now, &rx, &ry);
            out_x = rx - 128;
            out_y = ry - 128;
            sum_x += out_x * 8.0;
            sum_y += out_y * 8.0;
            if (out_x || out_y) reports_with_tilt++;
        }
    }
}

static void lift(void)
{
    switch_pad_camera_touch(&pad, false, 0, 0);
    uint8_t rx = stick_x, ry = stick_y;
    switch_pad_camera_apply(&pad, now += 8000, &rx, &ry);
    out_x = rx - 128;
    out_y = ry - 128;
}

static double expected_tilt(double speed) { return 23 + 104 * fmin(1, speed / 200); }

static void test_stick_alone(void)
{
    start(4000);
    for (int x = 0; x < 256; x++) {
        for (int y = 0; y < 256; y += 5) {
            uint8_t rx = (uint8_t)x, ry = (uint8_t)y;
            switch_pad_camera_apply(&pad, now += 8000, &rx, &ry);
            CHECK(rx == x && ry == y);
        }
    }
}

static void test_directions_and_speeds(void)
{
    static const double speeds[] = { 10, 15, 20, 50, 100, 150, 199, 260 };
    static const uint32_t rates[] = { 1000, 2000, 4000, 8000 };
    for (int r = 0; r < 4; r++) {
        for (int s = 0; s < 8; s++) {
            for (int angle = 0; angle < 360; angle += 15) {
                double a = angle * M_PI / 180, v = speeds[s];
                uint32_t ms = (uint32_t)fmin(400, 28000 / v);
                double x = 32768 - cos(a) * v * ms / 2, y = 32768 - sin(a) * v * ms / 2;
                start(rates[r]);
                finger(&x, &y, cos(a) * v, sin(a) * v, ms, 0);
                CHECK_NEAR(hypot(out_x, out_y), expected_tilt(v), 2.5);
                double off = atan2(out_y, out_x) - a;
                CHECK_NEAR(remainder(off, 2 * M_PI) * 180 / M_PI, 0, 2);
                CHECK(abs(out_x) <= 127 && abs(out_y) <= 127);
            }
        }
    }
    // Finger to the right and up: the stick to the right and up (Y grows downwards).
    double x = 20000, y = 40000;
    start(4000);
    finger(&x, &y, 60, -30, 200, 0);
    CHECK(out_x > 0 && out_y < 0);
}

static void test_uneven_events(void)
{
    // The controller and the host keep different time. The camera must not shake.
    for (uint32_t rate = 3000; rate <= 11000; rate += 250) {
        double x = 5000, y = 32768;
        start(rate);
        finger(&x, &y, 60, 0, 100, 0);
        int lowest = 999, highest = 0;
        for (int i = 0; i < 80; i++) {
            finger(&x, &y, 60, 0, 8, 0);
            if (out_x < lowest) lowest = out_x;
            if (out_x > highest) highest = out_x;
        }
        CHECK(lowest >= 30 && highest <= 80);
    }
}

static void test_resting_finger(void)
{
    static const int places[] = { 500, 9000, 32768, 65000 };
    for (int i = 0; i < 4; i++) {
        double x = places[i], y = places[3 - i];
        start(4000);
        finger(&x, &y, 0, 0, 5000, 250);
        CHECK(reports_with_tilt == 0);
    }

    // After a move it comes to rest: only a short tail, then nothing.
    double x = 10000, y = 32768;
    start(4000);
    finger(&x, &y, 80, 0, 300, 100);
    CHECK(out_x > 40);
    finger(&x, &y, 0, 0, 200, 100);
    reports_with_tilt = 0;
    finger(&x, &y, 0, 0, 5000, 100);
    CHECK(reports_with_tilt == 0);
}

// Plays a recording, with its movements made larger or smaller. Counts only from from_ms on.
static void play(const int16_t steps[][2], int count, double scale, int from_ms, int to_ms)
{
    start(8000);
    double x = steps[0][0], y = steps[0][1];
    for (int i = 0; i < count && i * 8 < to_ms; i++) {
        if (i) x += steps[i][0] * scale, y += steps[i][1] * scale;
        if (i * 8 == from_ms) sum_x = sum_y = reports_with_tilt = 0;
        switch_pad_camera_touch(&pad, true, (uint16_t)(32768 + x), (uint16_t)(32767 - y));
        uint8_t rx = stick_x, ry = stick_y;
        switch_pad_camera_apply(&pad, now += 8000, &rx, &ry);
        sum_x += (rx - 128) * 8.0;
        sum_y += (ry - 128) * 8.0;
        if (rx != 128 || ry != 128) reports_with_tilt++;
    }
}

static void test_real_finger(void)
{
    int length = sizeof(rest_then_slow) / sizeof(rest_then_slow[0]);
    // 12 s at rest, even if it trembles one and a half times as much
    for (double scale = 0.5; scale <= 1.5; scale += 0.25) {
        play(rest_then_slow, length, scale, 0, 12000);
        CHECK(reports_with_tilt == 0);
    }
    play(landing, sizeof(landing) / sizeof(landing[0]), 1, 0, 9999);
    CHECK(reports_with_tilt == 0);

    // Then it moves slowly to the right, here for 1.4 s without a pause: so does the camera.
    play(rest_then_slow, length, 1, 14080, 15480);
    CHECK(reports_with_tilt > 175 * 9 / 10);
    CHECK(sum_x > 0 && fabs(sum_y) < sum_x / 4);
}

static void test_quick_start(void)
{
    // From rest the camera follows a normal stroke within 50 ms and a slow one within 150.
    static const struct { double speed; uint32_t ms; } cases[] = { { 15, 150 }, { 50, 50 }, { 150, 24 } };
    for (int i = 0; i < 3; i++) {
        double x = 20000, y = 32768;
        start(4000);
        finger(&x, &y, 0, 0, 1000, 60);
        CHECK(reports_with_tilt == 0);
        finger(&x, &y, cases[i].speed, 0, cases[i].ms, 60);
        CHECK(reports_with_tilt > 0 && out_x > 0);
    }
}

static void test_lift_and_land(void)
{
    double x = 10000, y = 32768;
    start(4000);
    finger(&x, &y, 100, 0, 300, 0);
    CHECK(out_x > 60);
    lift();
    CHECK(out_x == 0 && out_y == 0);

    // Several strokes in one direction, as with a mouse: coming back in the air
    // must not turn the camera back.
    start(4000);
    for (int i = 0; i < 5; i++) {
        double from = 10000, height = 32768;
        finger(&from, &height, 100, 0, 300, 0);
        CHECK(out_x > 60);
        lift();
        now += 100000;
    }
    CHECK(sum_x > 0 && sum_y == 0);

    // The same when the event of the lifted finger was lost.
    start(4000);
    double from = 10000, height = 32768;
    finger(&from, &height, 100, 0, 300, 0);
    from = 10000;
    finger(&from, &height, 0, 0, 200, 0);
    CHECK(out_x == 0);
    CHECK(sum_x > 0);
}

static void test_stick_and_pad(void)
{
    double x = 10000, y = 32768;
    start(4000);
    stick_x = 128 + 100;
    finger(&x, &y, 0, 40, 300, 0);  // tilt 44, down
    CHECK(out_x == 100 && out_y == 0);
    x = 10000, y = 32768;
    start(4000);
    stick_x = 128 + 6;  // a stick that is not quite centered
    finger(&x, &y, 0, 40, 300, 0);
    CHECK(out_x == 0);
    CHECK_NEAR(out_y, 44, 2);
}

int main(void)
{
    for (int i = 0; i < 2; i++) {
        test_stick_alone();
        test_directions_and_speeds();
        test_uneven_events();
        test_resting_finger();
        test_real_finger();
        test_quick_start();
        test_lift_and_land();
        test_stick_and_pad();
        now = UINT32_MAX - 150000;  // again, while the microsecond clock wraps
    }
    printf("switch_pad_camera: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
