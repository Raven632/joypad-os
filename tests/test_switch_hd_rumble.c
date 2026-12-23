// test_switch_hd_rumble.c - PC tests for src/usb/usbd/switch_pro/switch_hd_rumble.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_hd_rumble.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

static int failures, checks;

#define CHECK_EQ(actual, expected) do { \
    long a_ = (long)(actual), e_ = (long)(expected); \
    checks++; \
    if (a_ != e_ && failures++ < 20) { \
        printf("%s:%d: %s = %ld, expected %ld\n", __FILE__, __LINE__, #actual, a_, e_); \
    } \
} while (0)

static uint8_t decode(switch_hd_rumble_t* s, uint32_t word)
{
    const uint8_t data[4] = { (uint8_t)word, (uint8_t)(word >> 8), (uint8_t)(word >> 16), (uint8_t)(word >> 24) };
    return switch_hd_rumble_decode(s, data);
}

static uint8_t decode_new(uint32_t word)
{
    switch_hd_rumble_t s;
    switch_hd_rumble_reset(&s);
    return decode(&s, word);
}

// ---------------------------------------------------------------------------
// A second decoder, written field by field with plain fractions: slow and
// simple, to compare with. Amplitudes are powers of two, -8 .. 0.
// ---------------------------------------------------------------------------

typedef struct { double low, high; } model_t;

static unsigned field(uint32_t word, int first_bit, int width) { return (word >> first_bit) & ((1u << width) - 1); }

static double model_absolute(unsigned code)
{
    if (code == 0) return -8.0;
    if (code <= 15) return 0.25 * code - 7.75;
    if (code <= 31) return 0.0625 * code - 4.9375;
    return 0.03125 * code - 3.96875;
}

static double model_command(double now, unsigned code)
{
    static const struct { char action; double value; } table[32] = {
        { '=', -8.0 }, { '=', 0.0 }, { '=', -0.5 }, { '=', -1.0 }, { '=', -1.5 }, { '=', -2.0 },
        { '=', -2.5 }, { '=', -3.0 }, { '=', -3.5 }, { '=', -4.0 }, { '=', -4.5 }, { '=', -5.0 },
        { ' ', 0 }, { ' ', 0 }, { ' ', 0 }, { ' ', 0 }, { ' ', 0 },
        { '+', 0.125 }, { '+', 0.125 }, { '+', 0.125 }, { '+', 0.03125 }, { '+', 0.03125 }, { '+', 0.03125 },
        { ' ', 0 }, { ' ', 0 }, { ' ', 0 },
        { '+', -0.03125 }, { '+', -0.03125 }, { '+', -0.03125 }, { '+', -0.125 }, { '+', -0.125 }, { '+', -0.125 },
    };
    if (table[code].action == '=') return table[code].value;
    if (table[code].action == '+') now += table[code].value;
    return now > 0 ? 0 : now < -8.0 ? -8.0 : now;
}

static double model_peak;
static void model_sample(const model_t* m) { model_peak = fmax(model_peak, fmax(m->low, m->high)); }

static void model_step(model_t* m, uint32_t w, int low_bit, int high_bit)
{
    m->low = model_command(m->low, field(w, low_bit, 5));
    m->high = model_command(m->high, field(w, high_bit, 5));
    model_sample(m);
}

static uint8_t model_decode(model_t* m, uint32_t w)
{
    model_peak = -8.0;
    switch (field(w, 30, 2)) {
        case 0:
            model_sample(m);
            break;
        case 1:
            if (field(w, 0, 20) == 0) {
                model_step(m, w, 25, 20);
            } else if (field(w, 0, 2) == 0) {
                m->high = model_absolute(field(w, 9, 7));
                m->low = model_absolute(field(w, 23, 7));
                model_sample(m);
            } else {
                if (field(w, 2, 1) == 0) *(field(w, 0, 1) ? &m->high : &m->low) = model_absolute(field(w, 23, 7));
                model_sample(m);
                model_step(m, w, 18, 13);
                model_step(m, w, 8, 3);
            }
            break;
        case 2:
            if (field(w, 0, 10) == 0) {
                model_step(m, w, 25, 20);
                model_step(m, w, 15, 10);
            } else {
                if (field(w, 0, 1)) {
                    m->high = model_absolute(field(w, 23, 7));
                    m->low = model_command(m->low, field(w, 18, 5));
                } else {
                    m->low = model_absolute(field(w, 23, 7));
                    m->high = model_command(m->high, field(w, 18, 5));
                }
                model_sample(m);
                model_step(m, w, 13, 8);
            }
            break;
        case 3:
            model_step(m, w, 25, 20);
            model_step(m, w, 15, 10);
            model_step(m, w, 5, 0);
            break;
    }
    if (model_peak < -7.9375 + 1e-9) return 0;
    double strength = exp2(model_peak - model_absolute(100));  // code 100 is full strength
    return (uint8_t)lround(255.0 * fmin(strength, 1.0));
}

// ---------------------------------------------------------------------------

static void test_silence(void)
{
    CHECK_EQ(decode_new(0x40400100), 0);  // bytes 00 01 40 40, what an idle host sends
    CHECK_EQ(decode_new(0x00000000), 0);  // nothing at all
    CHECK_EQ(decode_new(0x40000000), 0);  // the shortest form: both bands off
    CHECK_EQ(decode_new(0xC0000000), 0);

    // The neutral word stops whatever was running.
    switch_hd_rumble_t s = { 0, 0 };
    CHECK_EQ(decode(&s, 0x40400100), 0);
    CHECK_EQ(decode(&s, 0), 0);
}

static void test_absolute(void)
{
    // SDL at full strength, bytes 74 C8 3D 72, and at codes above it
    CHECK_EQ(decode_new(0x723DC874), 255);
    CHECK_EQ(decode_new(0x40400100 | 127u << 23), 255);
    CHECK_EQ(decode_new(0x40400100 | 99u << 23), 250);
    // 32 codes down is half: 127.5, rounded down
    CHECK_EQ(decode_new(0x40400100 | 68u << 23), 127);
    CHECK_EQ(decode_new(0x40400100 | 68u << 9), 127);
    int before = 0;
    for (unsigned code = 1; code < 128; code++) {
        int strength = decode_new(0x40400100 | code << 23);
        CHECK_EQ(strength >= before && strength > 0, true);
        CHECK_EQ(decode_new(0x40400100 | code << 9), strength);  // both bands alike
        before = strength;
    }
}

static void test_hold_and_steps(void)
{
    switch_hd_rumble_t s;
    switch_hd_rumble_reset(&s);
    int start = decode(&s, 0x40400100 | 68u << 23);
    CHECK_EQ(decode(&s, 0), start);                                // hold
    CHECK_EQ(decode(&s, 0x40000000 | 24u << 25 | 24u << 20), start);  // no change
    CHECK_EQ(decode(&s, 0x40000000 | 18u << 25 | 24u << 20) > start, true);
    CHECK_EQ(decode(&s, 0x40000000 | 30u << 25 | 24u << 20), start);  // one up, one down
    CHECK_EQ(decode(&s, 0x40000000), 0);

    // Three steps in one word: a pulse in the middle is reported, then it is over.
    switch_hd_rumble_reset(&s);
    CHECK_EQ(decode(&s, 0xC0000000 | 1u << 15), 255);
    CHECK_EQ(decode(&s, 0), 0);
}

static void test_against_the_model(void)
{
    // Naive reading of these packed words sees vibration where there is none.
    model_t m = { -8.0, -8.0 };
    switch_hd_rumble_t s;
    switch_hd_rumble_reset(&s);
    uint64_t seed = 88172645463325252ull;
    static int seen[4][4];
    for (int i = 0; i < 3000000; i++) {
        seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17;  // xorshift64
        uint32_t word = (uint32_t)(seed >> 16);
        // The short forms need runs of zero bits, too rare in random words.
        unsigned form = (unsigned)(seed >> 60) & 3;
        if (form == 1) word &= 0xFFF00000;
        if (form == 2) word &= 0xFFFFFC00;
        if (form == 3) word &= 0xFFFFFFFC;
        seen[word >> 30][form]++;
        int expected = model_decode(&m, word), actual = decode(&s, word);
        if (abs(actual - expected) > 1) {  // rounding may differ by one
            printf("word %08x: %d, the model says %d\n", (unsigned)word, actual, expected);
            failures++;
            break;
        }
        if (fabs(m.low * 32 - s.low) > 1e-6 || fabs(m.high * 32 - s.high) > 1e-6) {
            printf("word %08x: state %d %d, the model says %f %f\n", (unsigned)word, s.low, s.high, m.low * 32, m.high * 32);
            failures++;
            break;
        }
        checks++;
    }
    for (int type = 0; type < 4; type++) for (int form = 0; form < 4; form++) CHECK_EQ(seen[type][form] > 100000, true);
}

int main(void)
{
    test_silence();
    test_absolute();
    test_hold_and_steps();
    test_against_the_model();
    printf("switch_hd_rumble: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
