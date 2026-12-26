// sc2_battery.h - says when the battery of a Steam Controller 2 (2026) is getting low
// SPDX-License-Identifier: Apache-2.0
//
// The controller reports its battery by itself (0x43, TritonBatteryStatus_t in SDL's
// controller_structs.h: state, level 0-100, voltage in mV). The console cannot show it in every
// mode: as a pair of Joy-Con 2 the board always says that it has power from outside. So the
// controller plays a signal at 20, 10 and 5 %, each of them once until it is charged or comes
// anew. What it plays is in sc2_tune.c.
//
// Tested on a PC: tests/test_sc2_battery.c.

#ifndef SC2_BATTERY_H
#define SC2_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

// EChargeState. The other two, reset and checking the source, say nothing about the battery
#define SC2_DISCHARGING   1
#define SC2_CHARGING      2
#define SC2_CHARGING_DONE 4

typedef struct {
    uint8_t  state, level;  // 0 = nothing known yet
    uint8_t  told;          // how many of the three have been signalled
    uint16_t mv;
} sc2_battery_t;

// A report with its ID in front
static inline void sc2_battery_report(sc2_battery_t* b, const uint8_t* report, uint16_t len)
{
    if (len < 5) return;
    b->state = report[1];
    b->level = report[2] <= 100 ? report[2] : 0;
    b->mv = (uint16_t)(report[3] | report[4] << 8);
    if (b->state == SC2_CHARGING || b->state == SC2_CHARGING_DONE) b->told = 0;
}

static inline uint8_t sc2_battery_step(const sc2_battery_t* b)
{
    if (b->state != SC2_DISCHARGING || b->level == 0) return 0;
    return b->level <= 5 ? 3 : b->level <= 10 ? 2 : b->level <= 20 ? 1 : 0;
}

// Whether a signal has to be played. Call sc2_battery_told() when it is.
static inline bool sc2_battery_due(const sc2_battery_t* b)
{
    return sc2_battery_step(b) > b->told;
}

static inline void sc2_battery_told(sc2_battery_t* b)
{
    b->told = sc2_battery_step(b);
}

sc2_battery_t sc2_battery_now(void);  // by the driver, state 0 = there is no controller

#ifdef CONFIG_JOYCON2_PAIR_DIARY
const char* sc2_battery_text(void);  // for a PC: state, level, mV, reports, how old in ms
const char* sc2_state_text(void);    // state reports, how old in ms, acceleration and turning as they come
#endif

#endif // SC2_BATTERY_H
