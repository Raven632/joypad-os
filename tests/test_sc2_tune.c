// test_sc2_tune.c - PC tests for src/usb/usbh/hid/devices/vendors/valve/sc2_tune.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "usb/usbh/hid/devices/vendors/valve/sc2_tune.h"
#include <stdio.h>
#include <string.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition) && failures++ < 20) printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
} while (0)

static void test_payload(void)
{
    // MsgHapticLfoTone: side, gain_db, frequency, duration_ms, lfo_freq, lfo_depth. SDL counts 10 bytes with the ID
    uint8_t p[SC2_TONE_PAYLOAD_LEN];
    memset(p, 0xAA, sizeof(p));
    sc2_tone_payload(4, -6, 0x0310, 0x0122, p);
    CHECK(!memcmp(p, "\x04\xFA\x10\x03\x22\x01\x00\x00\x00", 9) && 1 + sizeof(p) == 10);
}

// Plays a tune with a driver that can send only now and then, and notes what each motor does
static void play(sc2_tune_id_t id, uint32_t start, uint32_t busy_ms)
{
    sc2_tune_t t;
    uint32_t ends[5] = { 0 }, first = 0, last_end = 0, length = sc2_tune_length(id);
    bool used[5] = { false };
    int sent = 0;
    memset(&t, 0, sizeof(t));
    CHECK(!sc2_tune_playing(&t, start));
    sc2_tune_start(&t, id, -6, start + 300);
    for (uint32_t ms = 0; ms < 4000; ms++) {
        uint8_t p[SC2_TONE_PAYLOAD_LEN];
        uint32_t now = start + ms;
        if (!sc2_tune_due(&t, now, p) || (busy_ms && ms % busy_ms)) continue;
        sc2_tune_sent(&t);
        CHECK(sc2_tune_playing(&t, now));  // vibration has to wait
        uint32_t hz = p[2] | (uint32_t)p[3] << 8, note = p[4] | (uint32_t)p[5] << 8;
        CHECK((p[0] == 3 || p[0] == 4) && (int8_t)p[1] == -6 && !p[6] && !p[7] && !p[8]);
        CHECK(hz >= 60 && hz <= 1300 && note >= 50 && note <= 600);
        if (used[p[0]]) CHECK(ms >= ends[p[0]] + (busy_ms ? 1 : 20));  // a rest between two notes of a motor
        used[p[0]] = true;
        ends[p[0]] = ms + note;
        if (!sent++) first = ms;
        if (ms + note > last_end) last_end = ms + note;
    }
    CHECK(!sc2_tune_playing(&t, start + 4000) && t.id == SC2_TUNE_NONE);
    if (id == SC2_TUNE_NONE || id >= SC2_TUNES) {
        CHECK(!sent && !length);
        return;
    }
    CHECK(sent >= 2 && used[3] && used[4] && first >= 300 && first <= 300 + busy_ms);
    // Two notes at once go out one after the other
    CHECK(last_end >= 300 + length && last_end <= 301 + length + 2 * busy_ms && length < 1700);
}

static void test_tunes(void)
{
    static const uint32_t starts[] = { 0, 5000, 0xFFFFFF00u, 0xFFFFFFFFu, 0x7FFFFFFFu };
    for (unsigned i = 0; i < sizeof(starts) / sizeof(starts[0]); i++) {
        for (uint32_t busy = 0; busy <= 10; busy += 5) {
            for (int id = SC2_TUNE_NONE; id <= SC2_TUNES; id++) play((sc2_tune_id_t)id, starts[i], busy);
        }
    }
}

// Steam + Y while the controller still plays its welcome: no motor gets two notes without a rest
static void test_interrupted(void)
{
    for (int first = 1; first < SC2_TUNES; first++) {
        for (int then = 1; then < SC2_TUNES; then++) {
            for (uint32_t cut = 0; cut < 1800; cut += 7) {
                sc2_tune_t t = { 0 };
                uint32_t ends[5] = { 0 }, start = 0xFFFFFC00u;
                bool used[5] = { false };
                int notes = 0;
                sc2_tune_start(&t, (sc2_tune_id_t)first, 0, start);
                for (uint32_t ms = 0; ms < cut + 2500; ms++) {
                    uint8_t p[SC2_TONE_PAYLOAD_LEN];
                    if (ms == cut) {
                        uint32_t rest = sc2_tune_rest(&t, start + ms);
                        CHECK(rest == (cut < sc2_tune_length((sc2_tune_id_t)first) ? 660 : 60));
                        sc2_tune_start(&t, (sc2_tune_id_t)then, 0, start + ms + rest);
                        notes = 0;
                    }
                    while (sc2_tune_due(&t, start + ms, p)) {
                        sc2_tune_sent(&t);
                        notes++;
                        if (used[p[0]]) CHECK(ms >= ends[p[0]] + 20);
                        used[p[0]] = true;
                        ends[p[0]] = ms + (p[4] | (uint32_t)p[5] << 8);
                    }
                }
                CHECK(notes >= 2);  // the second one was played
            }
        }
    }
}

// Nothing can be sent for long: no late notes, and vibration is not held up
static void test_blocked(void)
{
    for (int id = SC2_TUNE_NONE + 1; id < SC2_TUNES; id++) {
        sc2_tune_t t = { 0 };
        uint8_t p[SC2_TONE_PAYLOAD_LEN];
        sc2_tune_start(&t, (sc2_tune_id_t)id, 0, 1300);
        CHECK(!sc2_tune_due(&t, 1299, p) && !sc2_tune_playing(&t, 1239));
        CHECK(sc2_tune_playing(&t, 1240));  // vibration has to end before the first note
        CHECK(sc2_tune_due(&t, 1320, p) && sc2_tune_due(&t, 1330, p));
        CHECK(!sc2_tune_due(&t, 1600, p) && !sc2_tune_playing(&t, 1600) && !sc2_tune_due(&t, 1601, p));
    }
}

static void set(uint8_t field, uint8_t value)
{
    for (int twice = 0; twice < 2; twice++) sc2_tune_probe(0xD8 + field, 0);
    for (int twice = 0; twice < 2; twice++) sc2_tune_probe(0xF0 + value, 0);
}

static bool choose(uint8_t pair, uint8_t pro, uint8_t goodbye, uint8_t loud, uint8_t search, uint32_t now, uint8_t saved[SC2_TUNES_SAVED])
{
    uint8_t v[SC2_CHOICES] = { pair, pro, goodbye, loud, search };
    for (uint8_t i = 0; i < SC2_CHOICES; i++) set(i, v[i]);
    sc2_tune_probe(0xED, now);
    sc2_tune_probe(0xED, now + 2);
    return sc2_tunes_chosen(saved);
}

static void test_choice(void)
{
    CHECK(sc2_tune_welcome() == SC2_TUNE_NONE && sc2_tune_goodbye() == SC2_TUNE_NONE);  // no mode yet
    static const uint8_t nothing[SC2_TUNES_SAVED];
    sc2_tunes_load(nothing);
    sc2_tunes_mode(SC2_WITH_PAIR, false);
    CHECK(sc2_tune_welcome() == SC2_TUNE_TWO_NOTES && sc2_tune_goodbye() == SC2_TUNE_NONE && sc2_tune_gain() == -6);
    sc2_tunes_mode(SC2_WITH_PRO, false);
    CHECK(sc2_tune_welcome() == SC2_TUNE_THREE_NOTES && sc2_tune_search() == SC2_TUNE_DOORBELL);

    uint8_t saved[SC2_TUNES_SAVED];
    CHECK(!sc2_tunes_chosen(saved));
    CHECK(choose(SC2_TUNE_ROCKET, 15, SC2_TUNE_GOOD_NIGHT, 2, SC2_TUNE_CUCKOO, 1000, saved) && !sc2_tunes_chosen(saved));
    CHECK(!strcmp(sc2_tunes_text(), "tunes 3fa2d"));
    CHECK(!choose(SC2_TUNE_ROCKET, 15, SC2_TUNE_GOOD_NIGHT, 2, SC2_TUNE_CUCKOO, 2000, saved));  // the same: nothing to save
    for (int restart = 0; restart < 2; restart++) {
        sc2_tunes_mode(SC2_WITH_PAIR, false);
        CHECK(sc2_tune_welcome() == SC2_TUNE_ROCKET && sc2_tune_goodbye() == SC2_TUNE_GOOD_NIGHT && sc2_tune_gain() == 0);
        sc2_tunes_mode(SC2_WITH_PRO, false);
        CHECK(sc2_tune_welcome() == SC2_TUNE_NONE);
        sc2_tunes_mode(SC2_WITH_PAIR, true);  // vibration is off
        CHECK(sc2_tune_welcome() == SC2_TUNE_NONE && sc2_tune_goodbye() == SC2_TUNE_NONE);
        CHECK(sc2_tune_search() == SC2_TUNE_CUCKOO);  // it has been asked for
        sc2_tunes_load(nothing);
        sc2_tunes_load(saved);
    }
    // Saved by the version before, without the search
    static const uint8_t old[SC2_TUNES_SAVED] = { 0x36, 0x2A };
    sc2_tunes_load(old);
    CHECK(!strcmp(sc2_tunes_text(), "tunes 63a20") && sc2_tune_search() == SC2_TUNE_DOORBELL);
    CHECK(choose(1, 2, 3, 0, 15, 3000, saved) && sc2_tune_search() == SC2_TUNE_NONE);
    // Whatever is in the flash, only a real tune can come out
    for (unsigned v = 0; v < 0x10000; v++) {
        uint8_t any[SC2_TUNES_SAVED] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v * 7) };
        sc2_tunes_load(any);
        sc2_tunes_mode(v & 1 ? SC2_WITH_PAIR : SC2_WITH_PRO, false);
        CHECK(sc2_tune_welcome() < SC2_TUNES && sc2_tune_goodbye() < SC2_TUNES && sc2_tune_search() < SC2_TUNES && sc2_tune_gain() <= 0 && sc2_tune_gain() >= -12);
    }
}

static void test_call(void)
{
    static const uint32_t starts[] = { 0, 5000, 0xFFFFFF00u };
    sc2_tune_id_t id;
    int8_t gain;
    CHECK(!sc2_tune_called(&id, &gain, 0) && !sc2_tune_called(&id, &gain, 5000));
    sc2_tunes_mode(SC2_WITH_PAIR, true);  // vibration is off
    for (unsigned i = 0; i < 3; i++) {
        uint32_t t = starts[i];
        sc2_tune_call(SC2_TUNE_DOORBELL, 0, t);
        CHECK(sc2_tune_called(&id, &gain, t) && id == SC2_TUNE_DOORBELL && gain == 0 && !sc2_tune_called(&id, &gain, t));
        sc2_tune_call(SC2_TUNE_DOORBELL, 0, t);
        sc2_tune_call(SC2_TUNE_FATE, -6, t + 5);  // somebody asks again and again: the last one counts
        CHECK(sc2_tune_called(&id, &gain, t + 2000) && id == SC2_TUNE_FATE && gain == -6 && !sc2_tune_called(&id, &gain, t + 2001));
        sc2_tune_call(SC2_TUNE_FATE, 0, t);       // the controller comes much later
        CHECK(!sc2_tune_called(&id, &gain, t + 3000) && !sc2_tune_called(&id, &gain, t + 10));
    }
    // Whatever a PC asks for, only a real tune can come out, and never louder than usual
    for (int any = 0; any < 256; any++) {
        sc2_tune_call((sc2_tune_id_t)any, sc2_tune_gain_of((uint8_t)any), 0);
        CHECK(sc2_tune_called(&id, &gain, 0) == (any > 0 && any < SC2_TUNES) && gain <= 0 && gain >= -12);
        CHECK(id == (any < SC2_TUNES ? (sc2_tune_id_t)any : SC2_TUNE_NONE));
    }
}

static void test_asked(void)
{
    uint8_t p[SC2_TONE_PAYLOAD_LEN];
    sc2_tune_id_t id;
    int8_t gain;
    CHECK(!sc2_tune_probe_due(p) && !sc2_tune_probe_tune(&id, &gain));
    static const uint8_t tone[6] = { 4, 3, 1, 8, 8, 2 };  // right, -6 dB, 0x188 Hz, 200 ms
    for (uint8_t i = 0; i < 6; i++) set(i, tone[i]);
    sc2_tune_probe(0xEB, 5000);
    CHECK(sc2_tune_probe_due(p) && !memcmp(p, "\x04\xFA\x88\x01\xC8\x00\x00\x00\x00", 9));
    sc2_tune_probe_sent();
    sc2_tune_probe(0xEB, 5003);  // the host has asked twice
    CHECK(!sc2_tune_probe_due(p));
    set(0, SC2_TUNE_FATE);
    set(1, 1);
    sc2_tune_probe(0xEC, 6000);
    CHECK(!sc2_tune_probe_due(p) && sc2_tune_probe_tune(&id, &gain) && id == SC2_TUNE_FATE && gain == -12);
    CHECK(!sc2_tune_probe_tune(&id, &gain));
    uint8_t level = 0;
    set(0, 20 >> 4);
    set(1, 20 & 15);
    sc2_tune_probe(0xDE, 7000);
    sc2_tune_probe(0xDE, 7003);
    CHECK(sc2_tune_probe_battery(&level) && level == 20 && !sc2_tune_probe_battery(&level));
}

int main(void)
{
    test_payload();
    test_tunes();
    test_blocked();
    test_interrupted();
    test_choice();
    test_call();
    test_asked();
    printf("sc2 tune: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
