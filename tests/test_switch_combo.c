// test_switch_combo.c - PC tests for src/usb/usbd/switch_pro/switch_combo.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "switch_combo.h"
#include "core/buttons.h"
#include <stdio.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { failures++; printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); } \
} while (0)

static switch_combo_t combo;
static uint32_t seen;  // by the host

static bool press(uint32_t buttons)
{
    bool fired = switch_combo_update(&combo, buttons);
    seen = switch_combo_filter(&combo, buttons);
    return fired;
}

int main(void)
{
    static const uint32_t back[] = { JP_BUTTON_L4, JP_BUTTON_R4, JP_BUTTON_L5, JP_BUTTON_R5 };
    const uint32_t capture = JP_BUTTON_A2, other = JP_BUTTON_B1 | JP_BUTTON_L1;
    switch_combo_init(&combo);
    CHECK(!press(0));

    for (int i = 0; i < 4; i++) {
        // Once per press, however long it is held, and the host sees no Capture
        CHECK(!press(back[i]));
        CHECK(press(back[i] | capture | other));
        CHECK((seen & (capture | other)) == other);
        for (int k = 0; k < 100; k++) CHECK(!press(back[i] | capture) && !(seen & capture));
        // The back button is let go first: still no Capture
        CHECK(!press(capture) && !(seen & capture));
        CHECK(!press(0));
        // Again
        CHECK(press(back[i] | capture));
        CHECK(!press(back[i]));
        CHECK(press(back[i] | capture));
        CHECK(!press(0));
    }

    // Capture alone is an ordinary button, also when a back button follows
    CHECK(!press(capture) && (seen & capture));
    CHECK(!press(capture | JP_BUTTON_R4) && (seen & capture));
    CHECK(!press(0));
    for (int i = 0; i < 26; i++) {
        uint32_t button = 1u << i;
        if (button == capture) continue;
        CHECK(!press(button) && seen == button);
        CHECK(!press(button | JP_BUTTON_L5));
    }

    // The new mode begins with the button still down
    switch_combo_init(&combo);
    CHECK(!press(capture | JP_BUTTON_R4) && !(seen & capture));
    CHECK(!press(capture) && !(seen & capture));
    CHECK(!press(0));
    CHECK(!press(capture) && (seen & capture));

    printf("switch_combo: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
