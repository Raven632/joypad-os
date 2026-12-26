// setup_channel.c - the settings of the board for a page in a browser, the same in both modes
// SPDX-License-Identifier: Apache-2.0

#include "setup_channel.h"
#include "core/services/storage/flash.h"
#include "platform/platform.h"
#ifdef CONFIG_SC2_TUNES
#include "usb/usbh/hid/devices/vendors/valve/sc2_tune.h"
#include "usb/usbh/hid/devices/vendors/valve/sc2_battery.h"
#endif
#include <string.h>

static bool save(flash_t* settings, const uint8_t* data)
{
    uint8_t* stored[] = { settings->back_buttons,
#ifdef CONFIG_SC2_TUNES
                          settings->tunes,
#endif
    };
    bool changed = false;
    for (unsigned i = 0; i < sizeof(stored) / sizeof(stored[0]); i++, data += 3) {
        if (memcmp(stored[i], data, 3)) changed = true;
        memcpy(stored[i], data, 3);
    }
    return changed;
}

switch_setup_command_t setup_channel_received(const uint8_t* report, uint16_t len, switch_back_t* back)
{
    const uint8_t* data;
    switch_setup_command_t command = switch_setup_command(report, len, &data);
    if (command == SWITCH_SETUP_NONE) return command;
    flash_t* settings = flash_get_settings();
    if (command == SWITCH_SETUP_SAVE && settings && save(settings, data)) {
        switch_back_load(back, settings->back_buttons);
#ifdef CONFIG_SC2_TUNES
        sc2_tunes_load(settings->tunes);
#endif
        flash_save_now(settings);  // the answer says that it is done
    }
#ifdef CONFIG_SC2_TUNES
    if (command == SWITCH_SETUP_PLAY) sc2_tune_call((sc2_tune_id_t)data[0], sc2_tune_gain_of(data[1]), platform_time_ms());
#endif
    return command;
}

void setup_channel_answer(switch_setup_command_t command, const switch_live_t* live, uint8_t id,
                          uint8_t report[SWITCH_SETUP_LEN])
{
    switch_setup_t s = { .has = SWITCH_SETUP_HAS_LIVE, .live = *live };
    const flash_t* settings = flash_get_settings();
    if (settings) memcpy(s.back, settings->back_buttons, sizeof(s.back));
#ifdef CONFIG_SC2_TUNES
    s.has |= SWITCH_SETUP_HAS_TUNES;
    if (settings) memcpy(s.tunes, settings->tunes, sizeof(s.tunes));
    sc2_battery_t battery = sc2_battery_now();
    s.battery_state = battery.state;
    s.battery_level = battery.level;
#endif
#ifdef CONFIG_JOYCON2_PAIR_SWAP
    s.has |= SWITCH_SETUP_HAS_PRO;
#endif
    switch_setup_answer(&s, command, id, report);
}
