// test_switch_motion.c - PC tests for src/usb/usbd/switch_pro/switch_motion.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_motion.h"
#include "usb/usbd/motion_source.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition, ...) do { \
    checks++; \
    if (!(condition) && failures++ < 20) { \
        printf("%s:%d: %s: ", __FILE__, __LINE__, #condition); \
        printf(__VA_ARGS__); \
        printf("\n"); \
    } \
} while (0)
#define CHECK_EQ(actual, expected) do { \
    long a_ = (long)(actual), e_ = (long)(expected); \
    CHECK(a_ == e_, "%s = %ld, expected %ld", #actual, a_, e_); \
} while (0)

static uint8_t out[SWITCH_MOTION_LEN];
static uint32_t now_us;

static int s16(int at) { return (int16_t)(out[at] | out[at + 1] << 8); }
static int accel(int axis) { return s16(2 * axis); }
static int gyro(int axis) { return s16(6 + 2 * axis); }

static switch_motion_t fresh(void)
{
    switch_motion_t m;
    switch_motion_reset(&m);
    m.last_us = now_us;
    return m;
}

// A sample as the Steam Controller 2 sends it: 2 g and 2000 deg/s full scale.
static void sc2_sample(switch_motion_t* m, int ax, int ay, int az, int gx, int gy, int gz)
{
    int16_t a[3] = { (int16_t)ax, (int16_t)ay, (int16_t)az }, g[3] = { (int16_t)gx, (int16_t)gy, (int16_t)gz };
    motion_sc2_to_ds4_frame(a);
    motion_sc2_to_ds4_frame(g);
    now_us += 4000;
    switch_motion_add(m, a, g, 2000, 2000, now_us);
}

static void test_axes_and_units(void)
{
    // Lying flat: 1 g along Z, which points up.
    switch_motion_t m = fresh();
    sc2_sample(&m, 0, 0, 16384, 0, 0, 0);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(accel(0), 0);
    CHECK_EQ(accel(1), 0);
    CHECK_EQ(accel(2), 4096);

    // Switch X = SC2 Y, Switch Y = -SC2 X, Switch Z = SC2 Z, the same for both sensors.
    // 1638 = 99.98 deg/s, which is 1428 in Switch units.
    m = fresh();
    sc2_sample(&m, 4000, 8000, 12000, 1638, 3277, 6554);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(accel(0), 2000);
    CHECK_EQ(accel(1), -1000);
    CHECK_EQ(accel(2), 3000);
    CHECK_EQ(gyro(0), 2857);
    CHECK_EQ(gyro(1), -1428);
    CHECK_EQ(gyro(2), 5714);
    CHECK_EQ(memcmp(&out[0], &out[12], 12), 0);
    CHECK_EQ(memcmp(&out[0], &out[24], 12), 0);

    // Ends of the scale do not wrap around.
    m = fresh();
    sc2_sample(&m, -32768, -32768, 32767, -32768, -32768, 32767);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(accel(0), -8192);
    CHECK_EQ(accel(1), 8192);
    CHECK_EQ(accel(2), 8192);
    CHECK_EQ(gyro(0), -28570);
    CHECK_EQ(gyro(1), 28571);
    CHECK_EQ(gyro(2), 28570);

    // DualShock 4 frame and its default ranges (0 = not given).
    m = fresh();
    const int16_t a[3] = { 0, 8192, 0 }, g[3] = { 164, 328, 492 };
    switch_motion_add(&m, a, g, 0, 0, now_us);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(accel(2), 4096);
    CHECK_EQ(gyro(0), -429);
    CHECK_EQ(gyro(1), -143);
    CHECK_EQ(gyro(2), 286);
}

static void test_sensitivity(void)
{
    static const int gyro_expected[4] = { 11424, 5712, 2856, 1428 }, accel_expected[4] = { 4096, 8192, 16384, 2048 };
    for (int i = 0; i < 4; i++) {
        switch_motion_t m = fresh();
        switch_motion_set_sensitivity(&m, (uint8_t)i, (uint8_t)i);
        sc2_sample(&m, 0, 0, 16384, 0, 0, 1638);
        switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
        CHECK(abs(gyro(2) - gyro_expected[i]) <= 4, "sensitivity %d: %d", i, gyro(2));
        CHECK_EQ(accel(2), accel_expected[i]);
    }
    switch_motion_t m = fresh();
    switch_motion_set_sensitivity(&m, 0, 0);
    sc2_sample(&m, 0, 0, 0, 0, 0, -32000);  // far beyond 250 deg/s
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(gyro(2), -32768);
}

static void test_samples_between_reports(void)
{
    switch_motion_t m = fresh();
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    for (int i = 0; i < SWITCH_MOTION_LEN; i++) CHECK_EQ(out[i], 0);  // no sensor yet

    sc2_sample(&m, 0, 0, 16000, 0, 0, 1000);
    sc2_sample(&m, 0, 0, 16800, 0, 0, 3000);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(accel(2), 4100);
    CHECK_EQ(gyro(2), 1744);  // the average, 2000 = 122.07 deg/s

    // Hold for a short while, then stop turning but keep gravity.
    for (int i = 0; i < 12; i++) {
        switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
        CHECK_EQ(gyro(2), 1744);
    }
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(gyro(2), 0);
    CHECK_EQ(accel(2), 4100);

    sc2_sample(&m, 0, 0, 16384, 0, 0, 2000);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(gyro(2), 1744);
    sc2_sample(&m, 0, 0, 16384, 0, 0, 2000);
    switch_motion_stop(&m);  // powered off
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(gyro(2), 0);

    // Nobody reads: the average must not overflow.
    for (int i = 0; i < 1000; i++) sc2_sample(&m, 0, 0, 16384, 0, 0, 2000);
    switch_motion_fill(&m, SWITCH_MOTION_PLAIN, out);
    CHECK_EQ(gyro(2), 1744);

    switch_motion_fill(&m, SWITCH_MOTION_OFF, out);
    for (int i = 0; i < SWITCH_MOTION_LEN; i++) CHECK_EQ(out[i], 0);
}

// ---------------------------------------------------------------------------
// Quaternion format, unpacked the way a host does it
// ---------------------------------------------------------------------------

static uint32_t bits(int at, int width)
{
    uint8_t joined[18];
    for (int i = 0; i < 3; i++) memcpy(&joined[6 * i], &out[12 * i + 6], 6);
    uint32_t v = 0;
    for (int i = 0; i < width; i++) v |= (uint32_t)(joined[(at + i) / 8] >> ((at + i) % 8) & 1) << i;
    return v;
}

static void unpack(double q[4])
{
    CHECK_EQ(bits(0, 2), 2);
    int largest = (int)bits(2, 2);
    double rest = 1;
    for (int i = 0; i < 3; i++) {
        int32_t v = (int32_t)(bits(4 + 21 * i, 21) << 11) >> 11;
        q[(largest + 1 + i) & 3] = v / 1048576.0;
        rest -= (v / 1048576.0) * (v / 1048576.0);
    }
    q[largest] = sqrt(rest);
    for (int at = 67; at < 127; at += 20) CHECK_EQ(bits(at, 20), 0);  // no older samples
    CHECK_EQ(bits(138, 6), 3);
}

static void product(const double a[4], const double b[4], double r[4])
{
    double t[4] = {
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    };
    memcpy(r, t, sizeof(t));
}

// Angle between two orientations, in degrees.
static double apart(const double a[4], const double b[4])
{
    double conjugate[4] = { -a[0], -a[1], -a[2], a[3] }, d[4];
    product(conjugate, b, d);
    return 2 * asin(fmin(1, sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]))) * 180 / M_PI;
}

static void test_quaternion_turns(void)
{
    // A quarter turn around each SC2 axis: 90 deg/s for a second.
    static const double expected[3][4] = {
        { 0, -M_SQRT1_2, 0, M_SQRT1_2 }, { M_SQRT1_2, 0, 0, M_SQRT1_2 }, { 0, 0, M_SQRT1_2, M_SQRT1_2 },
    };
    for (int axis = 0; axis < 3; axis++) {
        switch_motion_t m = fresh();
        int g[3] = { 0 };
        g[axis] = 14746;  // 900 deg/s, for a tenth of a second
        for (int i = 0; i < 25; i++) sc2_sample(&m, 0, 0, 16384, g[0], g[1], g[2]);
        switch_motion_fill(&m, SWITCH_MOTION_QUATERNION, out);
        double q[4];
        unpack(q);
        CHECK(apart(q, expected[axis]) < 0.05, "axis %d: %.3f %.3f %.3f %.3f", axis, q[0], q[1], q[2], q[3]);
        CHECK_EQ(accel(2), 4096);  // the accelerometer stays where it was
        CHECK_EQ(s16(12 + 4), 4096);
        CHECK_EQ(s16(24 + 4), 4096);
    }
}

static void test_quaternion_against_exact_maths(void)
{
    // A minute of random swings. The model turns with sines in double precision,
    // and gravity as seen by the controller must agree with the orientation.
    switch_motion_t m = fresh();
    double model[4] = { 0, 0, 0, 1 }, rate[3] = { 0 }, worst = 0, worst_up = 0;
    unsigned seed = 1, seen = 0;
    uint32_t begin = now_us;
    m.clock_us = 0;
    for (int i = 1; i <= 15000; i++) {
        int raw[3];
        double angle = 0, turn[4];
        for (int k = 0; k < 3; k++) {
            seed = seed * 1103515245u + 12345u;
            rate[k] = rate[k] * 0.995 + ((double)(seed >> 16 & 0x7FFF) - 16383.5) * 0.1;
            if (fabs(rate[k]) > 32000) rate[k] = 0;
            raw[k] = (int)rate[k];
        }
        double body[3] = { raw[1], -raw[0], raw[2] };  // Switch axes
        for (int k = 0; k < 3; k++) {
            body[k] *= 2000.0 / 32768 * M_PI / 180 * 0.004;
            angle += body[k] * body[k];
        }
        angle = sqrt(angle);
        for (int k = 0; k < 3; k++) turn[k] = angle > 0 ? body[k] / angle * sin(angle / 2) : 0;
        turn[3] = cos(angle / 2);
        product(model, turn, model);

        // World "up" in the controller's axes: the third row of the rotation matrix.
        const double* q = model;
        double up[3] = { 2 * (q[0] * q[2] - q[3] * q[1]), 2 * (q[1] * q[2] + q[3] * q[0]),
                         1 - 2 * (q[0] * q[0] + q[1] * q[1]) };
        sc2_sample(&m, (int)lrint(-up[1] * 16383), (int)lrint(up[0] * 16383), (int)lrint(up[2] * 16383),
                   raw[0], raw[1], raw[2]);
        if (i % 2) continue;

        switch_motion_fill(&m, SWITCH_MOTION_QUATERNION, out);
        double sent[4];
        unpack(sent);
        seen |= 1u << bits(2, 2);
        worst = fmax(worst, apart(sent, model));
        CHECK_EQ(bits(127, 11), (now_us - begin) / 1250 % 2048);

        // What a host does to correct drift: turn the accelerometer into the world.
        double a[4] = { accel(0) / 4096.0, accel(1) / 4096.0, accel(2) / 4096.0, 0 };
        double back[4] = { -sent[0], -sent[1], -sent[2], sent[3] };
        product(sent, a, a);
        product(a, back, a);
        // The accelerometer is averaged over two samples, so it lags a little.
        worst_up = fmax(worst_up, hypot(a[0], a[1]));
    }
    CHECK(worst < 0.2, "%.3f degrees off after a minute", worst);
    CHECK(worst_up < 0.15, "gravity is %.3f off", worst_up);
    CHECK_EQ(seen, 15);  // each component was the largest one at some point
    printf("switch_motion: a minute of swings, orientation off by at most %.3f degrees\n", worst);
}

static void test_gaps(void)
{
    switch_motion_t m = fresh();
    sc2_sample(&m, 0, 0, 16384, 0, 0, 32000);
    float before = m.rotation[2];
    now_us += 60000;  // a lost link: nothing is known about the turn
    sc2_sample(&m, 0, 0, 16384, 0, 0, 32000);
    CHECK(m.rotation[2] == before, "%f", (double)m.rotation[2]);
    sc2_sample(&m, 0, 0, 16384, 0, 0, 32000);
    CHECK(m.rotation[2] > before, "%f", (double)m.rotation[2]);

    // The microsecond clock wraps every 71 minutes.
    now_us = UINT32_MAX - 1999;
    m = fresh();
    uint32_t clock = m.clock_us;
    sc2_sample(&m, 0, 0, 16384, 0, 0, 32000);
    CHECK_EQ(now_us, 2000);
    CHECK_EQ(m.clock_us, clock + 4000);
    CHECK(m.rotation[2] > 0, "%f", (double)m.rotation[2]);
}

int main(void)
{
    test_axes_and_units();
    test_sensitivity();
    test_samples_between_reports();
    test_quaternion_turns();
    test_quaternion_against_exact_maths();
    test_gaps();
    printf("switch_motion: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
