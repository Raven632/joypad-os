// switch_wake.h - when and how to wake a sleeping console
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_wake.c.
//
// A console sleeps next to a controller that people still handle: they put it
// down, bump a stick, or hold the Home button to switch the controller off. So
// only two things wake the console: a short press of Home that began while it was
// asleep, and a wireless controller that has just been switched on.
//
// First comes the USB resume signal. Hosts may forbid it, then the board leaves
// the bus for a moment: a new device on a port wakes some hosts as well.

#ifndef SWITCH_WAKE_H
#define SWITCH_WAKE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SWITCH_WAKE_NOTHING,
    SWITCH_WAKE_RESUME,      // send the resume signal, or call switch_wake_refused()
    SWITCH_WAKE_DISCONNECT,  // leave the bus
    SWITCH_WAKE_CONNECT,     // and come back
} switch_wake_action_t;

typedef struct {
    bool     host_seen;      // the host has used us, so it can be asleep now
    bool     home_down;
    bool     press_counts;   // Home went down while the host was asleep
    uint32_t home_since_ms;
    uint8_t  controllers_on;
    uint8_t  step;
    uint32_t step_ms;
} switch_wake_t;

void switch_wake_init(switch_wake_t* w, uint8_t controllers_on);

// Call often. host_active: the host has configured us and has not suspended the
// bus. controllers_on: a counter that changes when a controller is switched on.
switch_wake_action_t switch_wake_update(switch_wake_t* w, bool host_active, bool home_down,
                                        uint8_t controllers_on, uint32_t now_ms);

// The press of Home that is going on belongs to a combination, or the controller has gone: when
// Home comes up now, nobody has pressed it shortly.
void switch_wake_home_taken(switch_wake_t* w);

// The host does not allow the resume signal.
void switch_wake_refused(switch_wake_t* w, uint32_t now_ms);

#endif // SWITCH_WAKE_H
