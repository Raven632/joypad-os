// hub_wire.c - which device a packet on the USB wire is for (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "hub_wire.h"
#include <stdbool.h>
#include <string.h>

uint32_t hub_wire_levels(uint32_t bits, int count, int level, int ones, int levels)
{
    uint32_t out = 0;
    int bit = 0;
    for (int i = 0; i < levels; i++) {
        if (ones == 6) {
            level = !level;
            ones = 0;
        } else {
            // After the known bits anything may follow. The caller asks for no more.
            int one = bit < count ? (bits >> bit) & 1 : 0;
            bit++;
            if (one) {
                ones++;
            } else {
                level = !level;
                ones = 0;
            }
        }
        out = out << 1 | (uint32_t)level;
    }
    return out;
}

// 7 tries what happens with the least convenient addresses
#ifndef LEAST_LEVELS
#define LEAST_LEVELS 1
#endif

void hub_route_build(hub_route_t* route, const uint8_t address[HUB_SLOTS])
{
    memset(route->slot, HUB_NO_SLOT, sizeof(route->slot));
    memcpy(route->address, address, sizeof(route->address));

    uint8_t levels[2][HUB_SLOTS];
    bool same[2][HUB_SLOTS] = { 0 };  // as another one
    int needed = LEAST_LEVELS;
    for (int after = 0; after < 2; after++) {
        for (int s = 0; s < HUB_SLOTS; s++) {
            if (address[s] == HUB_NO_ADDRESS) continue;
            // All three kinds end low, OUT with three ones, the others with a zero
            levels[after][s] = (uint8_t)hub_wire_levels(address[s], 7, 0, after == 0 ? 3 : 0, HUB_WIRE_ADDRESS_LEVELS);
            for (int other = 0; other < s; other++) {
                if (address[other] == HUB_NO_ADDRESS) continue;
                uint32_t differ = levels[after][s] ^ levels[after][other];
                if (!differ) same[after][s] = same[after][other] = true;
                int until = 1;  // the first level that differs, the first one being the highest bit
                while (until < HUB_WIRE_ADDRESS_LEVELS && !(differ >> (HUB_WIRE_ADDRESS_LEVELS - until))) until++;
                if (until > needed) needed = until;
            }
        }
    }
    route->levels = (uint8_t)needed;
    for (int after = 0; after < 2; after++) {
        for (int s = 0; s < HUB_SLOTS; s++) {
            if (address[s] == HUB_NO_ADDRESS || same[after][s]) continue;
            route->slot[after][levels[after][s] >> (HUB_WIRE_ADDRESS_LEVELS - needed)] = (uint8_t)s;
        }
    }
}
