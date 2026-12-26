// hub_usb.h - a USB hub with the two halves of a pair plugged in
// SPDX-License-Identifier: Apache-2.0 AND MIT
//
// Pure logic, tested on a PC: tests/test_hub.c. The hub looks like the one of switch-pico
// (MIT, Copyright (c) 2025 Joey Yakimowich-Payne), which a Switch 2 takes for a charging grip.

#ifndef HUB_USB_H
#define HUB_USB_H

#include "hub_sie.h"

#ifdef CONFIG_JOYCON2_PAIR_TRIAL
#define HUB_CONTROL_MAX 192  // trial_winusb.h needs more than the controllers
#else
#define HUB_CONTROL_MAX 128
#endif

void hub_usb_init(void);
void hub_usb_event(const hub_event_t* event, uint32_t now_us);
void hub_usb_task(uint32_t now_us);

bool hub_usb_configured(uint8_t slot);
bool hub_usb_suspended(void);
bool hub_usb_may_wake(uint8_t slot);  // the host has allowed this one to wake it
uint16_t hub_usb_port(uint8_t slot);  // the state of the port of a half, as the host reads it
uint16_t hub_usb_request_index(uint8_t slot);  // more about the request that is being answered

// EP1 IN and EP2 IN of a half. Longer data go out in several packets.
bool hub_usb_can_send(uint8_t slot, uint8_t channel);
bool hub_usb_send(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len);

// To be supplied: descriptors, what came in, and vendor requests of the halves
const uint8_t* hub_usb_descriptor_cb(uint8_t slot, uint8_t type, uint8_t index, uint16_t* len);  // NULL = there is none
void hub_usb_configured_cb(uint8_t slot);
void hub_usb_received_cb(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len);      // EP1 OUT, EP2 OUT
uint16_t hub_usb_request_cb(uint8_t slot, uint8_t request, uint8_t out[HUB_CONTROL_MAX]);        // 0 = unknown request
bool hub_usb_accept_cb(uint8_t slot, uint8_t request);                                           // host to device

#endif // HUB_USB_H
