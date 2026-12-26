// setup_channel.h - the settings of the board for a page in a browser, the same in both modes
// SPDX-License-Identifier: Apache-2.0
//
// Only for builds with CONFIG_JOYCON2_PAIR. What the reports look like: switch_pro/switch_setup.h

#ifndef SETUP_CHANNEL_H
#define SETUP_CHANNEL_H

#include "switch_pro/switch_setup.h"

// A report with its ID in front. Does what it says, back gets new settings at once. Answer the
// command it returns, and SWITCH_SETUP_CENTER is left to the mode as well; SWITCH_SETUP_NONE: the
// report is from a console.
switch_setup_command_t setup_channel_received(const uint8_t* report, uint16_t len, switch_back_t* back);

void setup_channel_answer(switch_setup_command_t command, const switch_live_t* live, uint8_t id,
                          uint8_t report[SWITCH_SETUP_LEN]);

#endif // SETUP_CHANNEL_H
