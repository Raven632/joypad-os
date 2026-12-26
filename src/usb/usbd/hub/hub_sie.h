// hub_sie.h - three USB devices on the one USB controller of an RP2350
// SPDX-License-Identifier: Apache-2.0 AND MIT
//
// The controller (SIE) answers for one address. Core 1 listens to the wire, sees during a
// token which address it is for, and gives the controller the address and the buffers of
// that device before the token ends. The idea and the way to read the wire while the
// controller works (USBPHY_AS_GPIO with SOFTCON, SIO, MTIME as a cycle counter) are from
// switch-pico, github.com/jyapayne/switch-pico, tools/pico_usb_address_probe and
// src/firmware/usb/native_hub, MIT, Copyright (c) 2025 Joey Yakimowich-Payne. Other than
// there core 1 serves the controller alone, without interrupts: core 0 is busy with the USB
// host and may answer late, the hosts only see "not ready yet" (NAK) meanwhile.

#ifndef HUB_SIE_H
#define HUB_SIE_H

#include "hub_wire.h"
#include <stdbool.h>
#include <stdint.h>

#define HUB_PACKET 64
// Bit of a configuration descriptor: we are able to wake the host (0x20). The real ones do not
// say so (ndeadly/switch2_controller_research), they use Bluetooth.
#ifndef HUB_CAN_WAKE
#define HUB_CAN_WAKE 0
#endif

#define HUB_CLOCK_KHZ 240000  // the system clock it needs: 20 cycles for a level

// The hub's own channel for changes takes the place of EP1 IN
enum { HUB_EP0_IN, HUB_EP0_OUT, HUB_EP1_IN, HUB_EP1_OUT, HUB_EP2_IN, HUB_EP2_OUT, HUB_CHANNELS };
#define HUB_CHANGE_ENDPOINT 15

typedef enum { HUB_EVENT_RESET, HUB_EVENT_SETUP, HUB_EVENT_DONE, HUB_EVENT_SUSPEND, HUB_EVENT_RESUME } hub_event_type_t;

typedef struct {
    hub_event_type_t type;
    uint8_t slot, channel;  // of SETUP (without channel) and DONE
    uint16_t len;
    uint8_t place;          // of DONE with data from the host: where they were
    const uint8_t* data;    // what came in, valid until the next event
} hub_event_t;

void hub_sie_init(void);
void hub_sie_core1(void);        // never returns
bool hub_sie_running(void);      // core 1 has begun. Everything below needs it.
void hub_sie_connect(void);      // the host may see us now
void hub_sie_disconnect(void);   // and now it does not. Afterwards hub_usb_init()
void hub_sie_resume(void);       // wakes a suspended bus, if the host cares
bool hub_sie_ready(void);        // the wire can be read, other devices than the hub may appear
bool hub_sie_failed(void);
uint16_t hub_sie_frame(void);    // number of the last frame: it stands still when the bus sleeps
bool hub_sie_event(hub_event_t* event);

// One packet. DONE follows, unless the host starts a new control transfer (EP0) or resets.
void hub_sie_send(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len, bool data1);
void hub_sie_receive(uint8_t slot, uint8_t channel, uint16_t len, bool data1);  // EP0
// EP1 OUT and EP2 OUT have several places that the host fills in turn. After hub_sie_open() and
// hub_sie_cancel() give all of them, and each one again after its DONE.
#define HUB_PLACES 4
void hub_sie_receive_at(uint8_t slot, uint8_t channel, uint8_t place);
void hub_sie_stall(uint8_t slot);                      // EP0, until the next SETUP
void hub_sie_halt(uint8_t slot, uint8_t channel);      // the others, until hub_sie_cancel()
bool hub_sie_cancel(uint8_t slot, uint8_t channel);    // false = there was nothing to cancel

// Switches the endpoints 1 and 2 of a device (the hub: its channel for changes) and empties them
void hub_sie_open(uint8_t slot, bool open);

// Who has which address. The devices in forget (bits) lose everything.
void hub_sie_route(const uint8_t address[HUB_SLOTS], uint8_t forget);

// The same, but later: when the host has got the confirmation of the SET_ADDRESS that slot is
// answering now. Call it before that is sent. The host may use the new address two milliseconds
// later, and core 0 can be busy for much longer. hub_sie_route() before that takes it back;
// it has to follow after DONE as well.
void hub_sie_route_after(uint8_t slot, const uint8_t address[HUB_SLOTS]);

// For tests with a PC: how well it goes
typedef struct {
    uint32_t tokens[HUB_SLOTS];
    uint32_t switches;
    uint32_t tight, late;    // switched when the token was nearly over, or could already be over
    uint32_t slowest;        // clock cycles from the last level read to the finished switch
    uint32_t blind;          // the work of a frame took too long to see the next packet
    uint32_t longest_token;  // clock cycles from the address to the end of all work after it
    uint32_t overtime;       // the shortest answer could be over by then
    uint32_t longest_frame;  // clock cycles since the kind of a frame packet, less than 480
    uint32_t unknown;        // packets that begin like nothing known
    uint8_t  unknown_kind;   // the last one
    uint8_t  phase, first_phase, last_phase;
    uint8_t  levels;         // of the address are read
    // Only counted with CONFIG_JOYCON2_PAIR_TRIAL or CONFIG_JOYCON2_PAIR_DIARY: the hub is asked
    // every 8 ms. A host gives it up when it gets no answer three times.
    uint32_t hub_asked_at;   // clock cycles
    uint32_t longest_pause;  // between two of these questions
    uint32_t pauses;         // longer than 12 ms
    // Only counted with CONFIG_JOYCON2_PAIR_TRIAL:
    uint32_t unknown_after[4];  // what was read before: a token, a frame, nothing, others
    uint32_t setup_tokens[HUB_SLOTS], setups[HUB_SLOTS];  // announced, and really received
    uint32_t nobody;         // tokens whose levels are nobody's
    uint32_t nobody_found;   // the last one: kind and levels
    uint32_t refused;        // control requests core 0 has answered with STALL
    uint32_t refused_setup[2];
    uint32_t longest_task;   // microseconds between two rounds of core 0
    uint32_t phase_wanted;   // not 0 = use this one
} hub_sie_stats_t;
extern volatile hub_sie_stats_t hub_sie_stats;

#ifdef CONFIG_JOYCON2_PAIR_TRACE
#define HUB_TRACE 4096
typedef struct {
    uint32_t time, letter, a, b;
} hub_sie_trace_t;
extern volatile hub_sie_trace_t hub_sie_trace[HUB_TRACE];
extern volatile uint32_t hub_sie_trace_at;
extern volatile bool hub_sie_trace_stop;
#endif

#endif // HUB_SIE_H
