// pair_return.h - when the console has given the pair up: how to get back
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_pair_return.c.
//
// A console may stop asking a controller while the bus goes on. It does so with everything
// behind a hub that has missed some questions, and a real one is plugged in again then. This one
// leaves the bus for a moment and comes back, which is the same for the console. It waits for a
// button: somebody wants to play, and a console that does not want us is left alone.
//
// Only a console sends commands. Before the first one nothing happens here, so a PC never sees it.

#ifndef PAIR_RETURN_H
#define PAIR_RETURN_H

#include <stdbool.h>
#include <stdint.h>

#define PAIR_HALVES 2

typedef struct {
    uint16_t frame;                // the last one on the bus: while it is awake, one every millisecond
    uint32_t tokens[PAIR_HALVES];  // how often the host has asked each half
    bool     ready[PAIR_HALVES];   // set up, and the host wants to hear from it
    uint32_t buttons;
} pair_return_now_t;

typedef struct {
    bool     console;
    bool     shut_down;   // the last command said so: the console goes to sleep. Then only Home
                          // may wake it (switch_pro/switch_wake.h)
    bool     lost;        // the bus is awake, but nobody uses either half
    bool     away;        // not on the bus
    bool     left_before;
    uint16_t frame;
    uint32_t frame_ms;
    uint32_t tokens[PAIR_HALVES], asked_ms[PAIR_HALVES];
    uint32_t used_ms, left_ms;
    uint32_t buttons;
} pair_return_t;

typedef enum {
    PAIR_RETURN_NOTHING,
    PAIR_RETURN_LEAVE,      // leave the bus
    PAIR_RETURN_COME_BACK,  // and come back
} pair_return_action_t;

void pair_return_init(pair_return_t* r);

// The host has sent a command to a half
void pair_return_command(pair_return_t* r, uint8_t command, uint8_t sub);

// Call often
pair_return_action_t pair_return_update(pair_return_t* r, const pair_return_now_t* now, uint32_t now_ms);

#endif // PAIR_RETURN_H
