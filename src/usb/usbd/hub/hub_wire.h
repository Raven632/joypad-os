// hub_wire.h - which device a packet on the USB wire is for
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_hub.c.
//
// A token starts with a sync pattern, then come its kind (8 bits) and the address (7 bits).
// Full speed sends a 0 as a change of the level and a 1 as none, and puts an extra change
// after six ones. So kind and address always look the same: they are compared as levels of
// D+, the first one in the highest bit.

#ifndef HUB_WIRE_H
#define HUB_WIRE_H

#include <stdint.h>

enum { HUB_SLOT_HUB, HUB_SLOT_RIGHT, HUB_SLOT_LEFT, HUB_SLOTS };
#define HUB_NO_SLOT    0xFF
#define HUB_NO_ADDRESS 0xFF

// Levels after the sync pattern
#define HUB_WIRE_OUT   0x50
#define HUB_WIRE_IN    0x4E
#define HUB_WIRE_SETUP 0x72
#define HUB_WIRE_SOF   0x6C
#define HUB_WIRE_DATA0 0x28
#define HUB_WIRE_DATA1 0x36
#define HUB_WIRE_ACK   0xD8
#define HUB_WIRE_NAK   0xC6
#define HUB_WIRE_STALL 0xFA

#define HUB_WIRE_ADDRESS_LEVELS 7

static inline __attribute__((always_inline)) int hub_wire_known(uint32_t kind)
{
    return kind == HUB_WIRE_ACK || kind == HUB_WIRE_NAK || kind == HUB_WIRE_DATA0 || kind == HUB_WIRE_DATA1 ||
           kind == HUB_WIRE_STALL || kind == HUB_WIRE_SOF;
}

typedef struct {
    uint8_t slot[2][1 << HUB_WIRE_ADDRESS_LEVELS];  // [0] after OUT, [1] after IN and SETUP
    uint8_t address[HUB_SLOTS];
    uint8_t levels;  // so many tell them apart: the index of slot[] has no more
} hub_route_t;

// The levels that follow one another when these bits are sent, lowest bit first. level and
// ones describe what was before: the last level and how many ones in a row.
uint32_t hub_wire_levels(uint32_t bits, int count, int level, int ones, int levels);

// Time is short, so only as much of an address is used as tells the devices apart. The address
// of somebody else can look the same: the controller compares all of it and stays silent.
// Devices whose levels cannot be told apart get no entry. That needs addresses like 7 and 71.
void hub_route_build(hub_route_t* route, const uint8_t address[HUB_SLOTS]);

#endif // HUB_WIRE_H
