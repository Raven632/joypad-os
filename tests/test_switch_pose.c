// test_switch_pose.c - PC tests for src/usb/usbd/switch_pro/switch_pose.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_pose.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition, ...) do { \
    checks++; \
    if (!(condition) && failures++ < 20) { printf("%s:%d: %s: ", __FILE__, __LINE__, #condition); printf(__VA_ARGS__); printf("\n"); } \
} while (0)

#define DEGREE (3.14159265358979 / 180)

typedef struct { double m[3][3]; } matrix_t;  // axes of the controller in the room, one per column
static const matrix_t flat = { { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };
static uint32_t now;

static matrix_t times(matrix_t a, matrix_t b)
{
    matrix_t r;
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) {
        r.m[i][k] = a.m[i][0] * b.m[0][k] + a.m[i][1] * b.m[1][k] + a.m[i][2] * b.m[2][k];
    }
    return r;
}

// Right-hand turn around an axis, exact (Rodrigues)
static matrix_t around(double x, double y, double z, double degrees)
{
    double n = sqrt(x * x + y * y + z * z), s = sin(degrees * DEGREE), c = cos(degrees * DEGREE);
    if (n == 0) return flat;
    x /= n, y /= n, z /= n;
    matrix_t r = { {
        { c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s },
        { y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s },
        { z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c) },
    } };
    return r;
}

static matrix_t seen(const switch_pose_t* p)
{
    double x = p->q[0], y = p->q[1], z = p->q[2], w = p->q[3];
    matrix_t r = { {
        { 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) },
        { 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) },
        { 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) },
    } };
    return r;
}

static double apart(matrix_t a, matrix_t b)  // degrees
{
    double trace = 0;
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) trace += a.m[k][i] * b.m[k][i];
    return acos(fmax(-1, fmin(1, (trace - 1) / 2))) / DEGREE;
}

static double tilt_apart(matrix_t a, matrix_t b)  // of "up" alone
{
    double c = 0;
    for (int i = 0; i < 3; i++) c += a.m[2][i] * b.m[2][i];
    return acos(fmax(-1, fmin(1, c))) / DEGREE;
}

// A sample of a Steam Controller: 2 g and 2000 degrees a second. push: other acceleration in the room, in g
static void sample(switch_pose_t* p, matrix_t held, const double turn[3], const double push[3], uint32_t gap)
{
    int16_t accel[3], gyro[3];
    for (int i = 0; i < 3; i++) {
        double a = held.m[2][i];
        for (int k = 0; k < 3; k++) a += held.m[k][i] * push[k];
        accel[i] = (int16_t)lrint(fmax(-32768, fmin(32767, a * 16384)));
        gyro[i] = (int16_t)lrint(fmax(-32768, fmin(32767, turn[i] * 16.384)));
    }
    now += gap;
    switch_pose_add(p, accel, gyro, 2000, 2000, now);
}

static const double none[3];

static void test_start(void)
{
    // The first sample is enough, in every position. The heading is 0 then: no turn that is not needed
    for (int x = -180; x < 180; x += 15) for (int y = -90; y <= 90; y += 15) {
        matrix_t held = times(around(1, 0, 0, x), around(0, 1, 0, y));
        switch_pose_t p = { 0 };
        sample(&p, held, none, none, 4000);
        CHECK(p.known, "%d %d", x, y);
        for (int i = 0; i < 1000; i++) sample(&p, held, none, none, 4000);
        CHECK(tilt_apart(seen(&p), held) < 0.5, "%d %d: %f", x, y, tilt_apart(seen(&p), held));
        if (y == 0 && abs(x) < 179) CHECK(apart(seen(&p), held) < 0.3, "%d: %f", x, apart(seen(&p), held));
    }
    switch_pose_t p = { 0 };
    sample(&p, flat, none, (double[]){ 0, 0, 0.5 }, 4000);
    CHECK(!p.known, "it moves");
}

static void test_directions(void)
{
    // Turned by hand: X the upper edge comes up, Y the left grip comes up, Z to the left on the table
    for (int axis = 0; axis < 3; axis++) for (int way = -1; way <= 1; way += 2) {
        double turn[3] = { 0 };
        turn[axis] = way * 90;
        switch_pose_t p = { 0 };
        matrix_t held = flat;
        sample(&p, held, none, none, 4000);
        for (int i = 0; i < 250; i++) {
            held = times(held, around(axis == 0, axis == 1, axis == 2, way * 0.36));
            sample(&p, held, turn, none, 4000);
        }
        CHECK(apart(held, around(axis == 0, axis == 1, axis == 2, way * 90)) < 0.01, "the test itself");
        CHECK(apart(seen(&p), held) < 0.2, "axis %d, %d: %f", axis, way, apart(seen(&p), held));
    }
}

static void test_no_end(void)
{
    // Ten turns around each axis without a stop
    for (int axis = 0; axis < 3; axis++) {
        double turn[3] = { 0 }, most = 0;
        turn[axis] = 360;
        switch_pose_t p = { 0 };
        matrix_t held = flat;
        sample(&p, held, none, none, 4000);
        for (int i = 0; i < 2500; i++) {
            held = times(held, around(axis == 0, axis == 1, axis == 2, 1.44));
            sample(&p, held, turn, none, 4000);
            most = fmax(most, apart(seen(&p), held));
        }
        CHECK(most < 1, "axis %d: %f", axis, most);
    }
}

static void test_played_with(void)
{
    // A minute of turns in all directions with hands that also push it about
    srand(1);
    switch_pose_t p = { 0 };
    matrix_t held = flat;
    sample(&p, held, none, none, 4000);
    double turn[3] = { 0 }, most = 0;
    for (int i = 0; i < 15000; i++) {
        double t = i * 0.004, push[3];
        for (int k = 0; k < 3; k++) {
            turn[k] = 200 * sin(t * (1.1 + 0.7 * k) + k) + 80 * sin(t * (5.3 - k));
            push[k] = 0.4 * sin(t * (9 + 2 * k)) + 0.02 * (rand() % 201 - 100) / 100.0;
        }
        double speed = sqrt(turn[0] * turn[0] + turn[1] * turn[1] + turn[2] * turn[2]);
        held = times(held, around(turn[0], turn[1], turn[2], speed * 0.004));
        sample(&p, held, turn, push, 4000);
        most = fmax(most, apart(seen(&p), held));
        CHECK(fabs(p.q[0] * p.q[0] + p.q[1] * p.q[1] + p.q[2] * p.q[2] + p.q[3] * p.q[3] - 1) < 1e-3, "length");
    }
    printf("switch_pose: a minute of play, off by at most %.2f degrees\n", most);
    CHECK(most < 5, "%f", most);
}

static void test_lost(void)
{
    // Turned over while the link was down: gravity shows it at once. The heading stays
    switch_pose_t p = { 0 };
    sample(&p, flat, none, none, 4000);
    matrix_t held = flat;
    for (int i = 0; i < 125; i++) {
        held = times(held, around(0, 0, 1, 0.36));
        sample(&p, held, (double[]){ 0, 0, 90 }, none, 4000);
    }
    CHECK(apart(seen(&p), around(0, 0, 1, 45)) < 0.2, "%f", apart(seen(&p), around(0, 0, 1, 45)));
    held = times(held, around(1, 0, 0, 70));
    sample(&p, held, (double[]){ 900, 0, 0 }, none, 700000);
    CHECK(apart(seen(&p), held) < 0.5, "%f", apart(seen(&p), held));

    // The controller has gone and is another one now
    p.known = false;
    sample(&p, flat, none, none, 4000);
    CHECK(apart(seen(&p), flat) < 0.1, "%f", apart(seen(&p), flat));

    // A wrong pose rights itself
    p.q[0] = 0.5f, p.q[1] = 0, p.q[2] = 0, p.q[3] = 0.8660254f;  // 60 degrees
    for (int i = 0; i < 3000; i++) sample(&p, flat, none, none, 4000);
    CHECK(tilt_apart(seen(&p), flat) < 1, "%f", tilt_apart(seen(&p), flat));
}

int main(void)
{
    test_start();
    test_directions();
    test_no_end();
    test_played_with();
    now = UINT32_MAX - 100000;  // while the clock wraps
    test_lost();
    test_directions();
    printf("switch_pose: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
