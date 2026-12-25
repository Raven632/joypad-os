// test_sc2_battery.c - PC tests for src/usb/usbh/hid/devices/vendors/valve/sc2_battery.h
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "usb/usbh/hid/devices/vendors/valve/sc2_battery.h"
#include <stdio.h>

static int failures, checks;

#define CHECK(condition) do { \
    checks++; \
    if (!(condition) && failures++ < 20) printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
} while (0)

// Reports as the driver gets them. Returns whether the controller plays the signal
static bool hears(sc2_battery_t* b, uint8_t state, uint8_t level)
{
    uint8_t report[15] = { 0x43, state, level, 0x10, 0x0E };  // 3600 mV
    sc2_battery_report(b, report, sizeof(report));
    if (!sc2_battery_due(b)) return false;
    sc2_battery_told(b);
    return true;
}

int main(void)
{
    sc2_battery_t b = { 0 };
    CHECK(!sc2_battery_due(&b));  // before the first report

    // Down to nothing: three signals, also when the level goes up and down by one
    for (int level = 100; level >= 0; level--) {
        bool expected = level == 20 || level == 10 || level == 5;
        CHECK(hears(&b, SC2_DISCHARGING, (uint8_t)level) == expected);
        CHECK(!hears(&b, SC2_DISCHARGING, (uint8_t)(level + 1 <= 100 ? level + 1 : 100)));
        for (int i = 0; i < 100; i++) CHECK(!hears(&b, SC2_DISCHARGING, (uint8_t)level));
    }
    CHECK(b.mv == 3600);

    // Charged for a while: anew. Checking the source (3) and reset (0) are no charging
    b = (sc2_battery_t){ 0 };
    CHECK(hears(&b, SC2_DISCHARGING, 15) && !hears(&b, 3, 15) && !hears(&b, 0, 15) && !hears(&b, SC2_DISCHARGING, 15));
    CHECK(!hears(&b, SC2_CHARGING, 15) && !hears(&b, SC2_CHARGING, 3) && hears(&b, SC2_DISCHARGING, 18));
    CHECK(!hears(&b, SC2_CHARGING_DONE, 100) && !hears(&b, SC2_DISCHARGING, 100) && hears(&b, SC2_DISCHARGING, 20));

    // Comes with a nearly empty battery: one signal, not three
    b = (sc2_battery_t){ 0 };
    CHECK(hears(&b, SC2_DISCHARGING, 4) && !hears(&b, SC2_DISCHARGING, 4) && !hears(&b, SC2_DISCHARGING, 1));

    // Not played yet, for vibration is off or a tune is on: it waits, unless it is charged
    b = (sc2_battery_t){ 0 };
    uint8_t low[5] = { 0x43, SC2_DISCHARGING, 9, 0, 0 }, charging[5] = { 0x43, SC2_CHARGING, 9, 0, 0 };
    sc2_battery_report(&b, low, 5);
    CHECK(sc2_battery_due(&b) && sc2_battery_due(&b));
    sc2_battery_report(&b, charging, 5);
    CHECK(!sc2_battery_due(&b));

    // Nonsense: impossible levels, cut short
    b = (sc2_battery_t){ 0 };
    for (int level = 101; level < 256; level++) CHECK(!hears(&b, SC2_DISCHARGING, (uint8_t)level));
    CHECK(!hears(&b, SC2_DISCHARGING, 0));
    for (uint16_t len = 0; len < 5; len++) {
        sc2_battery_report(&b, low, len);
        CHECK(!sc2_battery_due(&b));
    }
    printf("sc2 battery: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
