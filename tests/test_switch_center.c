// test_switch_center.c - PC tests for src/usb/usbd/switch_pro/switch_center.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_center.h"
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
#define GAP 4000  // us between two samples

typedef struct { double m[3][3]; } matrix_t;  // axes of a controller in the room, one per column
static const matrix_t flat = { { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } };

static matrix_t times(matrix_t a, matrix_t b)
{
    matrix_t r;
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) {
        r.m[i][k] = a.m[i][0] * b.m[0][k] + a.m[i][1] * b.m[1][k] + a.m[i][2] * b.m[2][k];
    }
    return r;
}

static matrix_t inverse(matrix_t a)
{
    matrix_t r;
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) r.m[i][k] = a.m[k][i];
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

static double apart(matrix_t a, matrix_t b)  // degrees
{
    double trace = 0;
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) trace += a.m[k][i] * b.m[k][i];
    return acos(fmax(-1, fmin(1, (trace - 1) / 2))) / DEGREE;
}

// ---- A person with a controller, and a host that knows nothing of all this: it adds up the gyroscope

static switch_center_t center;
static matrix_t hand, host;
static uint32_t now;
static double fastest;      // turn that the host was told of, degrees per second
static double tilted;       // the most that gravity and the added up turns disagreed for the host
static bool untouched;      // no sample has been changed
static double accel_unit, gyro_unit;
static uint16_t accel_range, gyro_range;

static matrix_t usual(void) { return around(1, 0, 0, 40); }

static void begin(matrix_t held, bool steam_controller)
{
    switch_center_forget(&center);
    accel_range = steam_controller ? 2000 : 0;
    gyro_range = steam_controller ? 2000 : 0;
    accel_unit = steam_controller ? 16384 : 8192;
    gyro_unit = 16.384;
    hand = host = held;
    fastest = tilted = 0;
    untouched = true;
}

static int16_t raw(double v) { return (int16_t)lrint(fmax(-32768, fmin(32767, v))); }

// Turns the hand for one sample: around the axes of the controller, degrees per second
static void sample(double x, double y, double z, bool pressed)
{
    double turn[3] = { x, y, z }, speed = sqrt(x * x + y * y + z * z);
    hand = times(hand, around(x, y, z, speed * GAP * 1e-6));
    const double* up = hand.m[2];
    // DualShock 4: Y is up out of the face, Z to the player
    int16_t accel[3] = { raw(up[0] * accel_unit), raw(up[2] * accel_unit), raw(-up[1] * accel_unit) };
    int16_t gyro[3] = { raw(turn[0] * gyro_unit), raw(turn[2] * gyro_unit), raw(-turn[1] * gyro_unit) };
    int16_t a[3], g[3];
    memcpy(a, accel, sizeof(a));
    memcpy(g, gyro, sizeof(g));
    now += GAP;
    switch_center_apply(&center, a, g, accel_range, gyro_range, now, pressed);
    if (memcmp(a, accel, sizeof(a)) || memcmp(g, gyro, sizeof(g))) untouched = false;

    double told[3] = { g[0] / gyro_unit, -g[2] / gyro_unit, g[1] / gyro_unit };
    double told_speed = sqrt(told[0] * told[0] + told[1] * told[1] + told[2] * told[2]);
    fastest = fmax(fastest, told_speed);
    host = times(host, around(told[0], told[1], told[2], told_speed * GAP * 1e-6));
    double seen[3] = { a[0] / accel_unit, -a[2] / accel_unit, a[1] / accel_unit }, along = 0, size = 0;
    for (int i = 0; i < 3; i++) along += seen[i] * host.m[2][i], size += seen[i] * seen[i];
    CHECK(fabs(sqrt(size) - 1) < 0.01, "gravity is %f g", sqrt(size));
    tilted = fmax(tilted, acos(fmax(-1, fmin(1, along / sqrt(size)))) / DEGREE);
}

static void rest(int samples, bool pressed) { while (samples--) sample(0, 0, 0, pressed); }

static void move(double x, double y, double z, int samples, bool pressed)  // degrees in all
{
    double per_second = 1e6 / GAP / samples;
    for (int i = 0; i < samples; i++) sample(x * per_second, y * per_second, z * per_second, pressed);
}

// Where a person with this in the hands looks to, in degrees: across the line from grip to grip
static double looks(matrix_t held)
{
    double x = held.m[0][0], y = held.m[1][0];
    if (x * x + y * y > 0.1) return atan2(y, x) / DEGREE;
    return atan2(-held.m[0][1], held.m[1][1]) / DEGREE;
}

// Whatever the hand does, the host sees the same, from where it thinks that the person sits: to nod
// stays to nod, and to look to the left stays to look to the left
static void check_follows(void)
{
    const double ways[][3] = { { 30, 0, 0 }, { 0, 25, 0 }, { 0, 0, -50 }, { 20, -30, 40 } };
    matrix_t seat = around(0, 0, 1, looks(host) - looks(hand));
    for (unsigned i = 0; i < sizeof(ways) / sizeof(ways[0]); i++) {
        matrix_t hand0 = hand, host0 = host;
        move(ways[i][0], ways[i][1], ways[i][2], 100, false);
        matrix_t of_hand = times(hand, inverse(hand0)), of_host = times(host, inverse(host0));
        matrix_t expected = times(seat, times(of_hand, inverse(seat)));
        CHECK(apart(of_host, expected) < 1, "%u: %f", i, apart(of_host, expected));
        move(-ways[i][0], -ways[i][1], -ways[i][2], 100, false);
        CHECK(apart(host, host0) < 0.4, "%u: back again, %f", i, apart(host, host0));
    }
}

static void test_not_used(void)
{
    // Whoever never uses it has the plain samples
    for (int kind = 0; kind < 2; kind++) {
        begin(usual(), kind);
        rest(10, false);
        move(300, -500, 700, 1000, false);
        CHECK(untouched && apart(host, hand) < 0.5, "%f", apart(host, hand));
        float pose[4];
        switch_center_pose(&center, pose);
        CHECK(fabsf(pose[0] * pose[0] + pose[1] * pose[1] + pose[2] * pose[2] + pose[3] * pose[3] - 1) < 1e-3f, "known");
        switch_center_forget(&center);
        switch_center_pose(&center, pose);
        CHECK(!pose[0] && !pose[1] && !pose[2] && !pose[3], "not known");
    }
}

static void test_short(void)
{
    // From every position back to the center, fast but not at once, and it goes on from there
    for (int kind = 0; kind < 2; kind++) for (int x = -170; x <= 170; x += 34) for (int y = -80; y <= 80; y += 40) for (int z = -150; z <= 180; z += 66) {
        begin(usual(), kind);
        rest(10, false);
        move(x, 0, 0, 200, false);
        move(0, y, 0, 200, false);
        move(0, 0, z, 200, false);
        double way = apart(host, usual());
        CHECK(untouched, "nothing yet");
        fastest = tilted = 0;
        rest(30, true);  // 0.12 s
        CHECK(fastest < 0.1 && apart(host, hand) < 0.6, "waits, %f", apart(host, hand));
        rest((int)(way / 600 * 1e6 / GAP) + 3, false);
        CHECK(apart(host, usual()) < 1, "%d %d %d: off by %f", x, y, z, apart(host, usual()));
        CHECK(fastest < 601, "%f", fastest);
        rest(250, false);
        CHECK(apart(host, usual()) < 1 && center.state == SWITCH_CENTER_FOLLOWS, "%d %d %d: stays, %f", x, y, z, apart(host, usual()));
        if (z == 48) check_follows();
        CHECK(tilted < 1.5, "%d %d %d: gravity off by %f", x, y, z, tilted);
    }
}

static void test_vertical(void)
{
    // Lying on a sofa: held 70 degrees higher and to the side. To look to the left is to look to the left
    begin(usual(), true);
    rest(10, false);
    hand = times(around(0, 0, 1, 65), around(1, 0, 0, 110));
    host = hand;
    switch_center_forget(&center);
    rest(10, false);
    rest(20, true);
    rest(300, false);
    matrix_t from = host;
    for (int i = 0; i < 200; i++) {
        const double* up = hand.m[2];  // around the vertical of the room
        sample(up[0] * 50, up[1] * 50, up[2] * 50, false);
    }
    CHECK(apart(times(host, inverse(from)), around(0, 0, 1, 40)) < 0.5, "%f", apart(times(host, inverse(from)), around(0, 0, 1, 40)));
}

static void test_held(void)
{
    // Aim at something, hold the button, sit down in another way, let go: the aim has not moved
    srand(2);
    for (int round = 0; round < 60; round++) {
        begin(usual(), round & 1);
        rest(10, false);
        move(rand() % 100 - 50, rand() % 60 - 30, rand() % 100 - 50, 200, false);
        matrix_t aim = host;
        rest(1, true);
        fastest = 0;
        for (int i = 0; i < 4; i++) move(rand() % 160 - 80, rand() % 160 - 80, rand() % 160 - 80, 100, true);
        CHECK(fastest < 0.1 && apart(host, aim) < 0.1, "moved by %f", apart(host, aim));
        rest(100, false);
        CHECK(apart(host, aim) < 0.7, "after letting go: %f", apart(host, aim));
        check_follows();
        // That is the center now
        move(40, -30, 80, 200, false);
        rest(20, true);
        rest(200, false);
        CHECK(apart(host, aim) < 1.5, "back to the new center: %f", apart(host, aim));
        CHECK(tilted < 2, "gravity off by %f", tilted);

        // The page wants the usual one
        switch_center_ask(&center);
        rest(200, false);
        CHECK(apart(host, usual()) < 1.5, "the usual center: %f", apart(host, usual()));
    }
}

static void test_limits(void)
{
    // 0.3 s is the border
    for (int ms = 200; ms <= 400; ms += 20) {
        begin(usual(), true);
        rest(10, false);
        move(0, 0, 50, 100, false);
        matrix_t aim = host;
        rest(ms * 1000 / GAP, true);
        rest(200, false);
        CHECK(apart(host, ms < 300 ? usual() : aim) < 1, "%d ms", ms);
    }
    // Pressed again on its way: a short one goes on, a long one stops there
    for (int again = 20; again <= 200; again += 180) {
        begin(usual(), true);
        rest(10, false);
        move(0, 0, 150, 200, false);
        rest(20, true);
        rest(20, false);  // 48 of 150 degrees
        matrix_t there = host;
        CHECK(apart(there, usual()) > 90 && apart(there, usual()) < 115, "%f", apart(there, usual()));
        rest(again, true);
        rest(200, false);
        CHECK(apart(host, again == 20 ? usual() : there) < 1.5, "%d: %f", again, apart(host, again == 20 ? usual() : there));
    }
    // Moves while it returns: does not count
    begin(usual(), true);
    rest(10, false);
    move(0, 0, 170, 200, false);
    rest(20, true);
    move(30, 20, 0, 50, false);
    rest(100, false);
    CHECK(apart(host, usual()) < 1.5, "%f", apart(host, usual()));

    // The link is lost in the middle of the way, and the controller is another one after forget()
    begin(usual(), true);
    rest(10, false);
    move(0, 0, 170, 200, false);
    rest(20, true);
    rest(20, false);
    now += 900000;
    fastest = 0;
    rest(300, false);
    CHECK(apart(host, usual()) < 1.5 && fastest < 601, "%f, %f", apart(host, usual()), fastest);
    begin(flat, true);
    rest(10, false);
    move(10, 20, 30, 100, false);
    CHECK(untouched, "forgotten");

    // Pressed or asked for before anything is known: no harm
    switch_center_forget(&center);
    int16_t accel[3] = { 0, 0, 0 }, gyro[3] = { 1, 2, 3 };
    switch_center_ask(&center);
    switch_center_apply(&center, accel, gyro, 2000, 2000, now += GAP, true);
    CHECK(gyro[0] == 1 && gyro[1] == 2 && gyro[2] == 3 && !accel[1], "passes");
}

static matrix_t matrix_of(const float q[4])
{
    double x = q[0], y = q[1], z = q[2], w = q[3];
    matrix_t r = { {
        { 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w) },
        { 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w) },
        { 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y) },
    } };
    return r;
}

static matrix_t picture(void)
{
    float pose[4];
    switch_center_pose(&center, pose);
    return matrix_of(pose);
}

static void test_picture(void)
{
    // Reset while it lies flat, then the left grip goes to the floor and the right one up. The grips still
    // point to the player, in the picture downwards. The left side of the picture is the face then
    begin(flat, true);
    rest(10, false);
    CHECK(apart(picture(), flat) < 0.1, "%f", apart(picture(), flat));
    rest(20, true);
    rest(200, false);
    CHECK(apart(picture(), usual()) < 1, "straight: %f", apart(picture(), usual()));
    move(0, -90, 0, 250, false);
    CHECK(apart(picture(), times(usual(), around(0, 1, 0, -90))) < 1, "%f", apart(picture(), times(usual(), around(0, 1, 0, -90))));
    CHECK(fabs(picture().m[0][1]) < 0.03, "the grips point to the side: %f", picture().m[0][1]);

    // In every position: never a jump, and it turns as the hands do, however the button was used
    srand(3);
    for (int round = 0; round < 60; round++) {
        begin(flat, round & 1);
        rest(10, false);
        matrix_t straight = usual();
        for (int press = 0; press < 4; press++) {
            for (int i = 0; i < 3; i++) move(rand() % 200 - 100, rand() % 200 - 100, rand() % 200 - 100, 200, false);
            matrix_t before = picture();
            rest(1, true);
            CHECK(apart(picture(), before) < 0.1, "jumps by %f", apart(picture(), before));
            if (rand() & 1) {
                move(rand() % 200 - 100, rand() % 200 - 100, rand() % 200 - 100, 200, true);
                CHECK(apart(picture(), before) < 0.1, "waits: %f", apart(picture(), before));
                straight = picture();
            } else {
                rest(20, true);
            }
            for (int i = 0; i < 100; i++) {
                before = picture();
                rest(1, false);
                CHECK(apart(picture(), before) < 2.5, "jumps by %f", apart(picture(), before));  // 600 degrees a second
            }
            CHECK(apart(picture(), straight) < 0.5, "%d: in the center, %f", round, apart(picture(), straight));
            matrix_t from = picture(), hand0 = hand;
            for (int i = 0; i < 3; i++) move(rand() % 300 - 150, rand() % 300 - 150, rand() % 300 - 150, 200, false);
            matrix_t expected = times(from, times(inverse(hand0), hand));
            CHECK(apart(picture(), expected) < 1.5, "%d: %f", round, apart(picture(), expected));
        }
    }
}

static void test_long_play(void)
{
    // A minute with resets in it: the host is still where it is thought to be
    begin(usual(), true);
    rest(10, false);
    double most = 0;
    for (int i = 0; i < 15000; i++) {
        double t = i * GAP * 1e-6;
        int phase = i % 2500;
        sample(120 * sin(t * 1.3), 90 * sin(t * 1.9 + 1), 150 * sin(t * 0.8 + 2), phase > 2000 && phase < (i / 2500 % 2 ? 2030 : 2200));
        most = fmax(most, apart(host, matrix_of(center.shown)));
    }
    printf("switch_center: a minute with six resets, off by at most %.2f degrees\n", most);
    CHECK(most < 3, "%f", most);
}

int main(void)
{
    test_not_used();
    test_short();
    test_vertical();
    test_held();
    test_picture();
    now = UINT32_MAX - 1000000;  // while the clock wraps
    test_limits();
    test_long_play();
    printf("switch_center: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
