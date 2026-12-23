// switch_pro_mode.c - Switch Pro Controller USB device mode
// SPDX-License-Identifier: Apache-2.0
//
// Connects the protocol logic (switch_pro/switch_pro_proto.c) to TinyUSB.
// Unlike the "Switch" mode (HORI pad), the host talks to this controller first
// and expects a steady stream of reports, so sending does not wait for input.

#include "tusb.h"
#include "../usbd_mode.h"
#include "../usbd.h"
#include "descriptors/switch_pro_descriptors.h"
#include "platform/platform.h"
#include "switch_pro/switch_pro_proto.h"

static switch_pro_t pro;
static switch_pro_input_t input;
static uint8_t report[SWITCH_PRO_REPORT_LEN];
static bool report_waiting;  // built but not accepted by the USB stack yet
static bool was_mounted;

static void switch_pro_mode_init(void)
{
    char serial[17];
    uint8_t mac[6];
    platform_get_serial(serial, sizeof(serial));
    switch_pro_mac_from_serial(serial, mac);
    switch_pro_init(&pro, mac);
    input = switch_pro_neutral;
    report_waiting = false;
    was_mounted = false;
}

static bool switch_pro_mode_is_ready(void)
{
    return tud_ready();
}

// Only remembers the state: switch_pro_mode_task() sends it.
static bool switch_pro_mode_send_report(uint8_t player_index,
                                        const input_event_t* event,
                                        const profile_output_t* profile_out,
                                        uint32_t buttons)
{
    (void)player_index;
    input.buttons = buttons;
    input.lx = profile_out->left_x;
    input.ly = profile_out->left_y;
    input.rx = profile_out->right_x;
    input.ry = profile_out->right_y;
    input.battery = event->battery_level;
    input.charging = event->battery_charging;
    return true;
}

static void switch_pro_mode_handle_output(uint8_t report_id, const uint8_t* data, uint16_t len)
{
    switch_pro_handle_output(&pro, report_id, data, len);
}

static void switch_pro_mode_task(void)
{
    bool mounted = tud_mounted();
    if (mounted && !was_mounted) {
        switch_pro_connect(&pro);
        report_waiting = false;
    }
    was_mounted = mounted;

    if (!tud_hid_ready()) return;
    if (!report_waiting) report_waiting = switch_pro_next_report(&pro, &input, report);
    if (report_waiting && tud_hid_report(0, report, sizeof(report))) report_waiting = false;
}

static const uint8_t* switch_pro_mode_get_device_descriptor(void)
{
    return (const uint8_t*)&switch_pro_device_descriptor;
}

static const uint8_t* switch_pro_mode_get_config_descriptor(void)
{
    return switch_pro_config_descriptor;
}

static const uint8_t* switch_pro_mode_get_report_descriptor(void)
{
    return switch_pro_report_descriptor;
}

const usbd_mode_t switch_pro_mode = {
    .name = "Switch Pro",
    .mode = USB_OUTPUT_MODE_SWITCH_PRO,

    .get_device_descriptor = switch_pro_mode_get_device_descriptor,
    .get_config_descriptor = switch_pro_mode_get_config_descriptor,
    .get_report_descriptor = switch_pro_mode_get_report_descriptor,

    .init = switch_pro_mode_init,
    .send_report = switch_pro_mode_send_report,
    .is_ready = switch_pro_mode_is_ready,

    .handle_output = switch_pro_mode_handle_output,
    .get_rumble = NULL,
    .get_feedback = NULL,
    .get_report = NULL,
    .get_class_driver = NULL,
    .task = switch_pro_mode_task,
};
