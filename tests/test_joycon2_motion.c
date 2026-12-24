// test_joycon2_motion.c - PC tests for src/usb/usbd/joycon2/joycon2_motion.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "joycon2_motion.h"
#include "usb/usbd/motion_source.h"
#include <math.h>
#include <stdio.h>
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
#define NEAR(actual, expected, allowed) \
    CHECK(fabs((double)(actual) - (double)(expected)) <= (allowed), "%s = %g, expected %g", #actual, (double)(actual), (double)(expected))

#define RAD (3.14159265358979 / 180)

static uint8_t out[JOYCON2_MOTION_LEN];
static double q[4], accel[3];  // unpacked: w, x, y, z and g

static uint32_t bits(unsigned at, unsigned width)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < width; i++) v |= (uint32_t)(out[(at + i) / 8] >> ((at + i) % 8) & 1) << i;
    return v;
}

// The layout SDL reads, whose numbering of bits starts 4 bytes earlier
static void unpack(void)
{
    unsigned largest = bits(0, 2);
    double sum = 1;
    q[largest] = 1;
    for (unsigned i = 0; i < 3; i++) {
        static const unsigned at[3] = { 9, 40, 71 };
        double v = bits(at[i], 25) / (double)0x1FFFFFF * 2 - 1;
        q[(largest + 1 + i) & 3] = v;
        sum += v * v;
    }
    for (int i = 0; i < 4; i++) q[i] /= sqrt(sum);
    for (int i = 0; i < 3; i++) accel[i] = (int32_t)bits(96 + 32 * i, 32) / 268435456.0;
    CHECK(bits(2, 7) == 0 && bits(34, 6) == 0 && bits(65, 6) == 0, "spare bits");
}

// Speed between two positions in the controller's own axes, degrees per second
static void speed(const double before[4], double seconds, double dps[3])
{
    const double w = before[0], x = -before[1], y = -before[2], z = -before[3];
    double d[4] = {
        w * q[0] - x * q[1] - y * q[2] - z * q[3],
        w * q[1] + x * q[0] + y * q[3] - z * q[2],
        w * q[2] - x * q[3] + y * q[0] + z * q[1],
        w * q[3] + x * q[2] - y * q[1] + z * q[0],
    };
    double length = sqrt(d[1] * d[1] + d[2] * d[2] + d[3] * d[3]), angle = 2 * atan2(length, d[0]);
    if (angle > 180 * RAD) angle -= 360 * RAD;
    for (int i = 0; i < 3; i++) dps[i] = length < 1e-12 ? 0 : d[i + 1] / length * angle / RAD / seconds;
}

// A vector in the controller's axes, seen from the room
static void to_room(const double v[3], double r[3])
{
    double w = q[0], x = q[1], y = q[2], z = q[3];
    r[0] = (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2];
    r[1] = 2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2];
    r[2] = 2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2];
}

static joycon2_motion_t fresh(void)
{
    joycon2_motion_t m;
    joycon2_motion_reset(&m);
    return m;
}

static int16_t raw(double v, double range)
{
    return (int16_t)lround(v / range * 32768);
}

// A sample as the Steam Controller 2 sends it. Its axes are those of a Joy-Con 2: X to
// the right, Y to the triggers, Z up.
static void sc2_sample(joycon2_motion_t* m, const double g[3], const double dps[3])
{
    int16_t a[3], w[3];
    for (int i = 0; i < 3; i++) {
        a[i] = raw(g[i], 2);
        w[i] = raw(dps[i], 2000);
    }
    motion_sc2_to_ds4_frame(a);
    motion_sc2_to_ds4_frame(w);
    joycon2_motion_add(m, a, w, 2000, 2000);
}

static void fill(joycon2_motion_t* m, uint32_t ticks, bool as_mouse)
{
    joycon2_motion_fill(m, ticks, as_mouse, out);
    unpack();
}

static void test_start(void)
{
    // Nobody there: flat and still, the position is where it starts
    joycon2_motion_t m = fresh();
    for (int i = 0; i < 200; i++) fill(&m, 3, false);
    CHECK(bits(0, 2) == 0 && bits(9, 25) == 0x1000000 && bits(40, 25) == 0x1000000 && bits(71, 25) == 0x1000000, "no turn");
    NEAR(accel[0], 0, 0);
    NEAR(accel[1], 0, 0);
    NEAR(accel[2], 1, 0);
    CHECK(out[24] == 0xE0 && out[25] == 0x03, "temperature");
}

static void test_axes_and_units(void)
{
    static const double still[3] = { 0, 0, 0 }, flat[3] = { 0, 0, 1 };
    for (int axis = 0; axis < 3; axis++) {
        for (int sign = -1; sign <= 1; sign += 2) {
            joycon2_motion_t m = fresh();
            double g[3] = { 0 }, w[3] = { 0 }, seen[3];
            g[axis] = sign;
            sc2_sample(&m, g, still);
            fill(&m, 3, false);
            for (int i = 0; i < 3; i++) NEAR(accel[i], g[i], 0.0001);

            w[axis] = sign * 90;
            double before[4] = { q[0], q[1], q[2], q[3] };
            sc2_sample(&m, flat, w);
            fill(&m, 4, false);
            speed(before, 0.005, seen);
            for (int i = 0; i < 3; i++) NEAR(seen[i], w[i], 0.1);
        }
    }
    // A quarter of a turn to the left while it lies on the table, 90 degrees per second
    joycon2_motion_t m = fresh();
    for (int i = 0; i < 200; i++) {
        sc2_sample(&m, flat, (const double[3]){ 0, 0, 90 });
        fill(&m, 4, false);
    }
    NEAR(q[0], sqrt(0.5), 0.001);
    NEAR(q[3], sqrt(0.5), 0.001);

    // Other full scales: a DualShock 4
    m = fresh();
    joycon2_motion_add(&m, (const int16_t[3]){ 0, 8192, 0 }, (const int16_t[3]){ 0, 0, 0 }, 0, 0);
    fill(&m, 3, false);
    NEAR(accel[2], 1, 0.0001);
    m = fresh();
    joycon2_motion_add(&m, (const int16_t[3]){ -32768, 32767, 32767 }, (const int16_t[3]){ 0, 0, 0 }, 16000, 0);
    fill(&m, 3, false);
    NEAR(accel[0], -7.99, 0.0001);  // never wraps round
    NEAR(accel[1], -7.99, 0.0001);
    NEAR(accel[2], 7.99, 0.0001);
}

// Any way of turning, any position: the speed comes out as it went in, and down stays down
static void test_all_positions(void)
{
    joycon2_motion_t m = fresh();
    uint32_t seed = 7;
    double w[3] = { 0, 0, 0 }, down[3] = { 0, 0, 1 }, error = 0, tilt = 0;
    unsigned used = 0;
    fill(&m, 3, false);
    for (int i = 0; i < 200000; i++) {
        if (i % 50 == 0) {
            for (int k = 0; k < 3; k++) {
                seed = seed * 1103515245u + 12345u;
                w[k] = (double)((seed >> 16) % 3000) - 1500;
                if (i % 200 == 0) w[k] /= 50;
            }
        }
        // Gravity as the controller feels it when it has turned with our position
        double before[4] = { q[0], q[1], q[2], q[3] }, seen[3], room[3];
        uint32_t ticks = 1 + i % 5;
        q[1] = -q[1], q[2] = -q[2], q[3] = -q[3];
        to_room((const double[3]){ 0, 0, 1 }, down);
        sc2_sample(&m, down, w);
        fill(&m, ticks, false);
        used |= 1u << bits(0, 2);
        speed(before, ticks * 0.00125, seen);
        for (int k = 0; k < 3; k++) {
            double e = fabs(seen[k] - w[k]);
            if (e > error) error = e;
        }
        double after[4];
        memcpy(after, q, sizeof(q));
        memcpy(q, before, sizeof(q));
        to_room(accel, room);
        memcpy(q, after, sizeof(q));
        tilt = fmax(tilt, hypot(room[0], room[1]));
        NEAR(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1, 1e-6);
    }
    CHECK(used == 15, "every part was the largest one once: %x", used);
    CHECK(error < 0.2, "speed off by %g degrees per second", error);
    CHECK(tilt < 0.001, "gravity off by %g g", tilt);
}

// The controller measures at its own pace, and not evenly
static void test_pace(void)
{
    static const double flat[3] = { 0, 0, 1 };
    joycon2_motion_t m = fresh();
    fill(&m, 3, false);
    double turned = 0, wanted = 0, next = 0, seen[3], worst = 0;
    for (int i = 0; i < 25000; i++) {  // reports every 4 ms, samples every 3.7 to 4.5
        double t = i * 0.004, w = 200 * sin(t * 6);
        while (next <= t) {
            sc2_sample(&m, flat, (const double[3]){ 0, 0, 200 * sin(next * 6) });
            next += i % 1000 < 500 ? 0.0037 : 0.0045;
        }
        double before[4] = { q[0], q[1], q[2], q[3] };
        fill(&m, 3 + (i % 5 == 0), false);
        speed(before, (3 + (i % 5 == 0)) * 0.00125, seen);
        turned += seen[2] * 0.004;
        wanted += w * 0.004;
        worst = fmax(worst, fabs(seen[2] - w));
    }
    CHECK(worst < 12, "a movement of 200 degrees per second is off by %g", worst);  // no gaps, no doubled steps
    CHECK(fabs(turned - wanted) < 2, "turned %g degrees instead of %g", turned, wanted);

    // Many samples, one report
    m = fresh();
    fill(&m, 3, false);
    for (int i = 0; i < 1000; i++) sc2_sample(&m, flat, (const double[3]){ 50, 0, 0 });
    double before[4] = { q[0], q[1], q[2], q[3] };
    fill(&m, 4, false);
    speed(before, 0.005, seen);
    NEAR(seen[0], 50, 0.1);
    NEAR(accel[2], 1, 0.001);
}

static void test_link_lost(void)
{
    joycon2_motion_t m = fresh();
    sc2_sample(&m, (const double[3]){ 0, 1, 0 }, (const double[3]){ 0, 0, 1000 });
    double at_most = 0;
    uint8_t last[JOYCON2_MOTION_LEN];
    for (int i = 0; i < 500; i++) {
        memcpy(last, out, sizeof(out));
        fill(&m, 4, false);
        at_most = 2 * atan2(q[3], q[0]) / RAD;
    }
    CHECK(at_most > 90 && at_most < 115, "turned by %g degrees", at_most);
    CHECK(!memcmp(last, out, sizeof(out)), "stands still in the end");
    NEAR(accel[1], 1, 0.0001);
}

static void test_mouse(void)
{
    static const double flat[3] = { 0, 0, 1 };
    joycon2_motion_t m = fresh();
    for (int i = 0; i < 100; i++) {
        sc2_sample(&m, flat, (const double[3]){ 30, -80, 200 });
        fill(&m, 3, false);
    }
    double before[4] = { q[0], q[1], q[2], q[3] }, seen[3];
    uint8_t first[JOYCON2_MOTION_LEN];
    for (int i = 0; i < 1000; i++) {  // the hands go on moving it
        sc2_sample(&m, flat, (const double[3]){ 300, 100, -200 });
        fill(&m, 3, true);
        if (i == 0) memcpy(first, out, sizeof(out));
        CHECK(!memcmp(first, out, sizeof(out)), "a mouse does not turn");
    }
    for (int i = 0; i < 4; i++) NEAR(q[i], before[i], 1e-7);
    NEAR(accel[0], 0.984, 0.0001);  // on its side
    CHECK(fabs(accel[1]) < 0.1 && fabs(accel[2]) < 0.1, "%g %g", accel[1], accel[2]);

    // Lifted: goes on from there, at the speed of this moment
    sc2_sample(&m, flat, (const double[3]){ 0, 0, 20 });
    fill(&m, 4, false);
    speed(before, 0.005, seen);
    NEAR(seen[0], 0, 0.1);
    NEAR(seen[1], 0, 0.1);
    NEAR(seen[2], 20, 0.1);
    NEAR(accel[2], 1, 0.0001);
}

static void test_hold(void)
{
    // Turning and shaken, then the player switches the gyroscope off
    static const int16_t still[3] = { 0, 0, 0 };
    for (int round = 0; round < 60; round++) {
        joycon2_motion_t m = fresh();
        int16_t a[3] = { (int16_t)(9000 - round * 300), (int16_t)(17000 + round * 90), (int16_t)(round * 250 - 7000) };
        int16_t g[3] = { (int16_t)(round * 400 - 12000), (int16_t)(9000 - round * 320), (int16_t)(round * 211 - 5000) };
        for (int i = 0; i < 50; i++) {
            joycon2_motion_add(&m, a, g, 2000, 2000);
            joycon2_motion_fill(&m, 3, false, out);
        }
        unpack();
        double before[4], was[3], length = sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]), dps[3];
        memcpy(before, q, sizeof(before));
        memcpy(was, accel, sizeof(was));
        joycon2_motion_add(&m, a, g, 2000, 2000);  // came in between and must not count
        joycon2_motion_hold(&m);
        for (int i = 0; i < 400; i++) {
            joycon2_motion_fill(&m, 3, false, out);
            unpack();
            for (int k = 0; k < 4; k++) NEAR(q[k], before[k], 1e-6);
            for (int k = 0; k < 3; k++) NEAR(accel[k], was[k] / length, 1e-6);
        }
        // On again: it goes on from the same position, without a jump
        joycon2_motion_add(&m, a, still, 2000, 2000);
        joycon2_motion_fill(&m, 3, false, out);
        unpack();
        for (int k = 0; k < 4; k++) NEAR(q[k], before[k], 1e-6);
        for (int k = 0; k < 3; k++) NEAR(accel[k], was[k], 1e-6);
        joycon2_motion_add(&m, a, g, 2000, 2000);
        joycon2_motion_fill(&m, 4, false, out);
        unpack();
        speed(before, 0.005, dps);
        NEAR(dps[0], g[0] * 2000 / 32768.0, 0.5);
    }
    // Nothing measured yet, or in free fall: it lies flat
    joycon2_motion_t m = fresh();
    joycon2_motion_hold(&m);
    joycon2_motion_fill(&m, 3, false, out);
    unpack();
    NEAR(accel[0], 0, 1e-6); NEAR(accel[1], 0, 1e-6); NEAR(accel[2], 1, 1e-6); NEAR(q[0], 1, 1e-6);
    joycon2_motion_add(&m, still, still, 2000, 2000);
    joycon2_motion_fill(&m, 3, false, out);
    joycon2_motion_hold(&m);
    joycon2_motion_fill(&m, 3, false, out);
    unpack();
    NEAR(accel[0], 0, 1e-6); NEAR(accel[1], 0, 1e-6); NEAR(accel[2], 1, 1e-6);
}

int main(void)
{
    test_start();
    test_axes_and_units();
    test_all_positions();
    test_pace();
    test_link_lost();
    test_mouse();
    test_hold();
    printf("test_joycon2_motion: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
