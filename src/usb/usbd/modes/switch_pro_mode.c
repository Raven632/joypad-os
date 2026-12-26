// switch_pro_mode.c - Switch Pro Controller USB device mode
// SPDX-License-Identifier: Apache-2.0
//
// Connects the protocol logic (switch_pro/switch_pro_proto.c) to TinyUSB.
// Unlike the "Switch" mode (HORI pad), the host talks to this controller first
// and expects a steady stream of reports, so sending does not wait for input.

#include "tusb.h"
#include "../usbd_mode.h"
#include "../usbd.h"
#include "../motion_source.h"
#include "descriptors/switch_pro_descriptors.h"
#include "platform/platform.h"
#include "switch_pro/switch_pro_proto.h"
#include "switch_pro/switch_pad_camera.h"
#include "switch_pro/switch_pad_scroll.h"
#include "switch_pro/switch_wake.h"
#include "switch_pro/switch_back.h"
#ifdef CONFIG_JOYCON2_PAIR
#include "setup_channel.h"
#include "switch_pro/switch_center.h"
#endif
#include "core/buttons.h"
#include "core/router/router.h"
#include "core/services/leds/leds.h"
#include "core/services/storage/flash.h"
#ifdef CONFIG_SC2_TUNES
#include "usb/usbh/hid/devices/vendors/valve/sc2_tune.h"
#endif
#include <string.h>

static switch_pro_t pro;
static switch_pro_input_t input;
static switch_pad_camera_t pad;  // the right trackpad turns the camera
static switch_pad_scroll_t scroll;  // the left one steps through menus
static uint8_t report[SWITCH_PRO_REPORT_LEN];
static bool report_waiting;  // built but not accepted by the USB stack yet
static bool was_mounted;

// Hosts repeat vibration all the time. If they stop, for example because the
// console went to sleep, the motors must not keep running.
#define RUMBLE_TIMEOUT_MS 1000
static uint8_t rumble_count;
static uint32_t last_rumble_ms;

static switch_wake_t wake;
static switch_back_t back;  // the back buttons, also change to the mouse
#ifdef CONFIG_JOYCON2_PAIR
static switch_center_t center;        // puts the gyroscope straight
static switch_live_t live;            // for the page with the settings
static switch_setup_command_t asked;  // waits for its answer
#endif

// The light says what happens while the host sleeps. A console shows nothing, so
// this is the only way to tell why it does not wake up.
typedef enum { LIGHT_MODE, LIGHT_ASLEEP, LIGHT_RESUME_SENT, LIGHT_RECONNECTED } light_t;
#define LIGHT_RESULT_MS 4000
static light_t light;
static uint32_t light_since_ms;

static void switch_pro_mode_init(void)
{
    char serial[17];
    uint8_t mac[6];
    platform_get_serial(serial, sizeof(serial));
    switch_pro_mac_from_serial(serial, mac);
    switch_pro_init(&pro, mac);
    input = switch_pro_neutral;
    memset(&pad, 0, sizeof(pad));
    memset(&scroll, 0, sizeof(scroll));
    report_waiting = false;
    was_mounted = false;
    rumble_count = pro.rumble_count;
    switch_wake_init(&wake, router_controllers_on_count());
#ifdef CONFIG_JOYCON2_PAIR
    const flash_t* settings = flash_get_settings();
    switch_back_init(&back, settings ? settings->back_buttons : NULL);
    switch_center_forget(&center);
    switch_live_init(&live);
    asked = SWITCH_SETUP_NONE;
#else
    switch_back_init(&back, NULL);
#endif
    light = LIGHT_MODE;
}

// Always: send_report() only stores the state, and the Home button must get
// through while the host sleeps.
static bool switch_pro_mode_is_ready(void)
{
    return true;
}

static void use_buttons(uint32_t buttons)
{
    if (switch_back_update(&back, buttons, platform_time_ms())) usbd_swap_mode(USB_OUTPUT_MODE_JOYCON2);
    input.buttons = switch_back_apply(&back, buttons);
}

static void controller_gone(void)
{
    switch_back_cancel(&back);
    switch_wake_home_taken(&wake);
}

// Only remembers the state: switch_pro_mode_task() sends it.
static bool switch_pro_mode_send_report(uint8_t player_index,
                                        const input_event_t* event,
                                        const profile_output_t* profile_out,
                                        uint32_t buttons)
{
    (void)player_index;
    if (event->type == INPUT_TYPE_NONE) controller_gone();
    use_buttons(buttons);
    bool sc2 = motion_source_is_sc2(event->dev_addr, event->instance);
#ifdef CONFIG_JOYCON2_PAIR
    switch_live_event(&live, event, buttons);
#endif
    input.lx = profile_out->left_x;
    input.ly = profile_out->left_y;
    input.rx = profile_out->right_x;
    input.ry = profile_out->right_y;
    input.battery = event->battery_level;
    input.charging = event->battery_charging;
    bool pads = sc2 && event->has_touch;  // others report fingers on one pad
    switch_pad_camera_touch(&pad, pads && event->touch[1].active && !(back.off & SWITCH_OFF_MOUSE),
                            event->touch[1].x, event->touch[1].y);
    switch_pad_scroll_touch(&scroll, pads && event->touch[0].active, pads && event->touch[0].clicked,
                            event->touch[0].x, event->touch[0].y);

    if (event->has_motion && !(back.off & SWITCH_OFF_GYRO)) {
        int16_t accel[3], gyro[3];
        memcpy(accel, event->accel, sizeof(accel));
        memcpy(gyro, event->gyro, sizeof(gyro));
        if (sc2) {
            motion_sc2_to_ds4_frame(accel);
            motion_sc2_to_ds4_frame(gyro);
        }
#ifdef CONFIG_JOYCON2_PAIR
        switch_center_apply(&center, accel, gyro, event->accel_range, event->gyro_range, platform_time_us(),
                            switch_back_center(&back, buttons));
#endif
        switch_motion_add(&pro.motion, accel, gyro, event->accel_range, event->gyro_range, platform_time_us());
    } else {
        switch_motion_stop(&pro.motion);
#ifdef CONFIG_JOYCON2_PAIR
        switch_center_forget(&center);
#endif
    }
#ifdef CONFIG_JOYCON2_PAIR
    switch_center_pose(&center, live.pose);
#endif
    return true;
}

static void switch_pro_mode_handle_output(uint8_t report_id, const uint8_t* data, uint16_t len)
{
#ifdef CONFIG_JOYCON2_PAIR
    uint8_t whole[SWITCH_SETUP_LEN] = { report_id };  // the ID comes in either way
    uint8_t before = back.off;
    if (report_id && len < sizeof(whole)) memcpy(&whole[1], data, len);
    switch_setup_command_t command = report_id ? setup_channel_received(whole, (uint16_t)(len + 1), &back)
                                               : setup_channel_received(data, len, &back);
    if (command != SWITCH_SETUP_NONE) {
        asked = command;
        if (command == SWITCH_SETUP_CENTER) switch_center_ask(&center);
        if (back.off & ~before & SWITCH_OFF_MOUSE) memset(&pad, 0, sizeof(pad));
        return;
    }
#endif
    switch_pro_handle_output(&pro, report_id, data, len);
}

static uint8_t switch_pro_mode_get_rumble(void)
{
    if (back.off & SWITCH_OFF_RUMBLE) return 0;
    return pro.rumble_strength[0] > pro.rumble_strength[1] ? pro.rumble_strength[0] : pro.rumble_strength[1];
}

// Reports the current strength every time, not only when it changes: a missed
// "stop" would leave a controller vibrating.
static bool switch_pro_mode_get_feedback(output_feedback_t* fb)
{
    bool off = back.off & SWITCH_OFF_RUMBLE;
    fb->rumble_left = off ? 0 : pro.rumble_strength[0];
    fb->rumble_right = off ? 0 : pro.rumble_strength[1];
    fb->dirty = true;
    return true;
}

static void stop_abandoned_rumble(void)
{
    uint32_t now = platform_time_ms();
    if (rumble_count != pro.rumble_count) {
        rumble_count = pro.rumble_count;
        last_rumble_ms = now;
    }
    if (!tud_ready() || now - last_rumble_ms > RUMBLE_TIMEOUT_MS) switch_pro_stop_rumble(&pro);
}

static void set_light(light_t next)
{
    light_since_ms = platform_time_ms();
    if (light == next) return;
    light = next;

    uint8_t r, g, b;
    switch (next) {
        case LIGHT_ASLEEP:      leds_set_color(0, 0, 24); break;  // blue
        case LIGHT_RESUME_SENT: leds_set_color(0, 48, 0); break;  // green
        case LIGHT_RECONNECTED: leds_set_color(48, 0, 0); break;  // red: the host forbids the signal or ignores it
        default:
            usbd_get_mode_color(USB_OUTPUT_MODE_SWITCH_PRO, &r, &g, &b);
            leds_set_color(r, g, b);
            break;
    }
}

static void wake_host(void)
{
    uint32_t now = platform_time_ms();
    bool host_active = tud_mounted() && !tud_suspended();
    if (!host_active) {  // nobody takes the ways of the fingers, and later they would be old
        memset(&pad, 0, sizeof(pad));
        memset(&scroll, 0, sizeof(scroll));
    }

    static uint8_t homes_taken;
    if (homes_taken != router_homes_taken_count() || back.holding) switch_wake_home_taken(&wake);
    homes_taken = router_homes_taken_count();
    switch (switch_wake_update(&wake, host_active, (input.buttons & JP_BUTTON_A1) != 0,
                               router_controllers_on_count(), now)) {
        case SWITCH_WAKE_RESUME:
            if (tud_remote_wakeup()) set_light(LIGHT_RESUME_SENT);
            else switch_wake_refused(&wake, now);
            return;
        case SWITCH_WAKE_DISCONNECT:
            tud_disconnect();
            set_light(LIGHT_RECONNECTED);
            return;
        case SWITCH_WAKE_CONNECT:
            tud_connect();
            return;
        default:
            break;
    }

    bool showing_result = (light == LIGHT_RESUME_SENT || light == LIGHT_RECONNECTED) &&
                          now - light_since_ms < LIGHT_RESULT_MS;
    if (showing_result) return;
    set_light(!host_active && wake.host_seen ? LIGHT_ASLEEP : LIGHT_MODE);
}

#ifdef CONFIG_JOYCON2_PAIR
static bool send_answer(void)
{
    if (asked == SWITCH_SETUP_NONE) return false;
    uint8_t answer[SWITCH_SETUP_LEN];
    setup_channel_answer(asked, &live, SWITCH_SETUP_REPORT_OUT_PRO, answer);
    if (tud_hid_report(0, answer, sizeof(answer))) asked = SWITCH_SETUP_NONE;
    return true;
}
#endif

static void switch_pro_mode_task(void)
{
    use_buttons(back.before);  // time passes, too
    wake_host();
#ifdef CONFIG_SC2_TUNES
    sc2_tunes_mode(SC2_WITH_PRO, back.off & SWITCH_OFF_RUMBLE);
#endif

    bool mounted = tud_mounted();
    if (mounted && !was_mounted) {
        switch_pro_connect(&pro);
        report_waiting = false;
#ifdef CONFIG_JOYCON2_PAIR
        asked = SWITCH_SETUP_NONE;
#endif
    }
    was_mounted = mounted;
    stop_abandoned_rumble();

    if (!tud_hid_ready()) return;
#ifdef CONFIG_JOYCON2_PAIR
    if (send_answer()) return;
#endif
    if (!report_waiting) {
        switch_pro_input_t now = input;
        switch_pad_camera_apply(&pad, platform_time_us(), &now.rx, &now.ry);
        now.buttons = switch_pad_scroll_apply(&scroll, platform_time_us(), now.buttons);
#ifdef CONFIG_JOYCON2_PAIR
        live.sent = now.buttons;
        live.sent_sticks[0] = now.lx;
        live.sent_sticks[1] = now.ly;
        live.sent_sticks[2] = now.rx;
        live.sent_sticks[3] = now.ry;
#endif
        report_waiting = switch_pro_next_report(&pro, &now, report);
    }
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
    .get_rumble = switch_pro_mode_get_rumble,
    .get_feedback = switch_pro_mode_get_feedback,
    .get_report = NULL,
    .get_class_driver = NULL,
    .task = switch_pro_mode_task,
};
