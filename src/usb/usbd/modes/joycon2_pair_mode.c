// joycon2_pair_mode.c - both halves of a pair of Joy-Con 2, the right one with its mouse
// SPDX-License-Identifier: Apache-2.0
//
// Only for builds with CONFIG_JOYCON2_PAIR. The console sees a hub with two controllers in it
// (hub/hub_usb.c). TinyUSB's device side does not run: core 1 has the USB controller
// (hub/hub_sie.c).

#include "../usbd_mode.h"
#include "../usbd.h"
#include "../motion_source.h"
#include "descriptors/joycon2_descriptors.h"
#include "hub/hub_usb.h"
#include "hub/hub_diary.h"
#include "hub/pair_return.h"
#include "joycon2/joycon2_pipe.h"
#include "joycon2/joycon2_proto.h"
#include "joycon2/switch_pad_mouse.h"
#include "switch_pro/switch_pro_proto.h"
#include "switch_pro/switch_pad_scroll.h"
#include "switch_pro/switch_back.h"
#include "switch_pro/switch_center.h"
#include "setup_channel.h"
#include "switch_pro/switch_wake.h"
#include "platform/platform.h"
#include "core/buttons.h"
#include "core/router/router.h"
#include "core/services/leds/leds.h"
#include "core/services/storage/flash.h"
#ifdef CONFIG_SC2_TUNES
#include "usb/usbh/hid/devices/vendors/valve/sc2_tune.h"
#include "usb/usbh/hid/devices/vendors/valve/sc2_battery.h"
#endif
#include <string.h>
#if defined(CONFIG_JOYCON2_PAIR_TRIAL) || defined(CONFIG_JOYCON2_PAIR_DIARY)
#include "pico/bootrom.h"
#include <stdio.h>
#endif
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
#include "hub/trial_winusb.h"
#endif

typedef struct {
    joycon2_t joycon;
    joycon2_pipe_t pipe;  // commands and what waits as a reply
} half_t;
static half_t halves[HUB_SLOTS];  // the one of the hub is not used

static uint32_t buttons_now;
static uint8_t  stick_x[HUB_SLOTS], stick_y[HUB_SLOTS];
static switch_pad_mouse_t mouse;    // the right trackpad
static switch_pad_scroll_t scroll;  // the left one steps through menus
static switch_back_t back;          // the back buttons
static switch_center_t center;      // puts the gyroscope straight
static switch_live_t live;          // for the page with the settings

// A mouse on the table does not turn, so the gyroscope of the right half rests as long.
// That must end soon after the finger has left the pad.
#define MOUSE_REST_US  1500000
#define STICK_MOVED    40

static uint8_t left_device[sizeof(joycon2_device_descriptor)];
static uint8_t left_report[sizeof(joycon2_report_descriptor)];

typedef enum {
    LIGHT_WAITING, LIGHT_ONE, LIGHT_BOTH, LIGHT_MOUSE, LIGHT_FAILED,
    LIGHT_ASLEEP, LIGHT_CALLING, LIGHT_PAUSE, LIGHT_NOT_HEARD,
} light_t;
static light_t light;
static bool connected;

static switch_wake_t wake;
static pair_return_t giving_up;  // the console, not we
static bool calling;           // trying to wake the host
static uint32_t calling_ms;
static uint32_t active_ms;     // when the host was last there
#define ASLEEP_MS    1000      // a reset of the bus is no sleep
#define BLINK_MS     150
#define NOT_HEARD_MS 10000     // the signal has 5 s, the return to the bus as well
#define RESULT_MS    4000

static void pair_init(void)
{
    char serial[17];
    uint8_t address[6];
    platform_get_serial(serial, sizeof(serial));
    switch_pro_mac_from_serial(serial, address);
    memset(halves, 0, sizeof(halves));
    for (int slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
        // The console remembers controllers by their address, so every one has its own
        uint8_t own[6];
        memcpy(own, address, sizeof(own));
        own[5] ^= slot == HUB_SLOT_LEFT ? 0x08 : 0x04;
        joycon2_init_half(&halves[slot].joycon, own, slot == HUB_SLOT_LEFT);
        stick_x[slot] = stick_y[slot] = 128;
    }
    joycon2_left_descriptors(left_device, left_report);
    memset(&mouse, 0, sizeof(mouse));
    memset(&scroll, 0, sizeof(scroll));
    switch_center_forget(&center);
    switch_live_init(&live);
    const flash_t* settings = flash_get_settings();
    switch_back_init(&back, settings ? settings->back_buttons : NULL);
    light = LIGHT_WAITING;
    switch_wake_init(&wake, router_controllers_on_count());
    pair_return_init(&giving_up);
    calling = false;
#ifdef CONFIG_JOYCON2_PAIR_DIARY
    hub_diary_init();
#endif
    hub_sie_init();
}

static bool pair_is_ready(void)
{
    return true;
}

// The Pro Controller comes. That does nothing in a firmware without one.
static void use_buttons(uint32_t buttons)
{
    if (switch_back_update(&back, buttons, platform_time_ms())) {
#ifdef CONFIG_JOYCON2_PAIR_DIARY
        hub_diary('M', 0, NULL, 0);
        hub_diary_save();
#endif
        usbd_swap_mode(USB_OUTPUT_MODE_SWITCH_PRO);
    }
    buttons_now = switch_back_apply(&back, buttons);
}

// Both halves are one controller here and turn together.
static bool with_sc2;

static void use_motion(const input_event_t* event, bool sc2, bool to_center)
{
    if (!event->has_motion || back.off & SWITCH_OFF_GYRO) {
        switch_center_forget(&center);
        return;
    }
    int16_t accel[3], gyro[3];
    memcpy(accel, event->accel, sizeof(accel));
    memcpy(gyro, event->gyro, sizeof(gyro));
    if (sc2) {
        motion_sc2_to_ds4_frame(accel);
        motion_sc2_to_ds4_frame(gyro);
    }
    switch_center_apply(&center, accel, gyro, event->accel_range, event->gyro_range, platform_time_us(), to_center);
    for (int slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
        joycon2_motion_add(&halves[slot].joycon.motion, accel, gyro, event->accel_range, event->gyro_range);
    }
}

static void controller_gone(void)
{
    switch_back_cancel(&back);
    switch_wake_home_taken(&wake);
}

// Only remembers the state: pair_task() sends it.
static bool pair_send_report(uint8_t player_index, const input_event_t* event,
                             const profile_output_t* profile_out, uint32_t buttons)
{
    (void)player_index;
    if (event->type == INPUT_TYPE_NONE) controller_gone();
    use_buttons(buttons);
    with_sc2 = motion_source_is_sc2(event->dev_addr, event->instance);
    switch_live_event(&live, event, buttons);
    stick_x[HUB_SLOT_LEFT] = profile_out->left_x;
    stick_y[HUB_SLOT_LEFT] = profile_out->left_y;
    stick_x[HUB_SLOT_RIGHT] = profile_out->right_x;
    stick_y[HUB_SLOT_RIGHT] = profile_out->right_y;
    bool pads = with_sc2 && event->has_touch;  // others report fingers on one pad
    bool right = pads && !(back.off & SWITCH_OFF_MOUSE);
    switch_pad_mouse_touch(&mouse, platform_time_us(), right && event->touch[1].active, right && event->touch[1].clicked,
                           event->touch[1].x, event->touch[1].y);
    switch_pad_scroll_touch(&scroll, pads && event->touch[0].active, pads && event->touch[0].clicked,
                            event->touch[0].x, event->touch[0].y);
    use_motion(event, with_sc2, switch_back_center(&back, buttons));
    switch_center_pose(&center, live.pose);
    return true;
}

static uint8_t rumble_of(uint8_t slot)
{
    uint8_t strength = joycon2_rumble_now(&halves[slot].joycon.rumble, platform_time_us());
    return back.off & SWITCH_OFF_RUMBLE ? 0 : strength;
}

// The strength at this moment, every time: a missed "stop" would leave a motor running.
static bool pair_get_feedback(output_feedback_t* fb)
{
    fb->rumble_left = rumble_of(HUB_SLOT_LEFT);
    fb->rumble_right = rumble_of(HUB_SLOT_RIGHT);
    fb->dirty = true;
    return true;
}

static bool host_active(void)
{
    uint32_t now = platform_time_ms();
    bool gone_to_sleep = giving_up.lost && giving_up.shut_down;
    if (hub_usb_configured(HUB_SLOT_HUB) && !hub_usb_suspended() && !gone_to_sleep) active_ms = now;
    return active_ms && now - active_ms < ASLEEP_MS;
}

static bool works(uint8_t slot)
{
    return hub_usb_configured(slot) && halves[slot].joycon.reports_on;
}

// The console is awake, but does not ask us any more: the next button brings us back
static void return_to_host(void)
{
    pair_return_now_t now = {
        .frame = hub_sie_frame(),
        .tokens = { hub_sie_stats.tokens[HUB_SLOT_RIGHT], hub_sie_stats.tokens[HUB_SLOT_LEFT] },
        .ready = { works(HUB_SLOT_RIGHT), works(HUB_SLOT_LEFT) },
        .buttons = buttons_now,
    };
    bool lost = giving_up.lost;
    pair_return_action_t action = pair_return_update(&giving_up, &now, platform_time_ms());
#ifdef CONFIG_JOYCON2_PAIR_DIARY
    if (giving_up.lost != lost) {
        uint8_t state[6] = { now.ready[0], now.ready[1], hub_usb_configured(HUB_SLOT_HUB), giving_up.shut_down,
                             (uint8_t)hub_usb_port(HUB_SLOT_RIGHT), (uint8_t)hub_usb_port(HUB_SLOT_LEFT) };
        hub_diary(giving_up.lost ? 'L' : 'A', 0, state, sizeof(state));
    }
#endif
    (void)lost;
    if (action == PAIR_RETURN_LEAVE) {
        hub_diary('d', 1, NULL, 0);
        hub_sie_disconnect();
        hub_usb_init();
    } else if (action == PAIR_RETURN_COME_BACK) {
        hub_diary('c', 1, NULL, 0);
        hub_sie_connect();
    }
}

// A short press of Home or a controller that has just been switched on wakes the host: first
// the signal for a sleeping bus, then the pair leaves the bus and comes back.
static void wake_host(void)
{
    uint32_t now = platform_time_ms();
    bool active = host_active(), home = (buttons_now & JP_BUTTON_A1) != 0;
    if (active) {
        calling = false;
    } else {  // nobody takes the ways of the fingers, and later they would be old
        memset(&mouse, 0, sizeof(mouse));
        memset(&scroll, 0, sizeof(scroll));
    }
    static uint8_t homes_taken;
    if (homes_taken != router_homes_taken_count() || back.holding) switch_wake_home_taken(&wake);
    homes_taken = router_homes_taken_count();
#ifdef CONFIG_JOYCON2_PAIR_DIARY
    static bool home_before;
    if (home != home_before) hub_diary('H', active, &home, 1);
    home_before = home;
#endif
    // A host that is awake needs no waking: return_to_host() is for that
    bool awake = active || giving_up.away || (giving_up.lost && !giving_up.shut_down);
    switch (switch_wake_update(&wake, awake, home, router_controllers_on_count(), now)) {
        case SWITCH_WAKE_RESUME:
            hub_diary('r', hub_usb_suspended(), (&(uint8_t[3]){ hub_usb_may_wake(0), hub_usb_may_wake(1), hub_usb_may_wake(2) }), 3);
            calling = true;
            calling_ms = now;
            if (hub_usb_suspended()) hub_sie_resume();
            else switch_wake_refused(&wake, now);
            break;
        case SWITCH_WAKE_DISCONNECT:
            hub_diary('d', 0, NULL, 0);
            hub_sie_disconnect();
            hub_usb_init();
            break;
        case SWITCH_WAKE_CONNECT:
            hub_diary('c', 0, NULL, 0);
            hub_sie_connect();
            break;
        default:
            break;
    }
}

static light_t light_of_sleep(void)
{
    uint32_t since = platform_time_ms() - calling_ms;
    if (!calling || since >= NOT_HEARD_MS + RESULT_MS) return LIGHT_ASLEEP;
    if (since >= NOT_HEARD_MS) return LIGHT_NOT_HEARD;
    return since / BLINK_MS & 1 ? LIGHT_PAUSE : LIGHT_CALLING;
}

static void update_light(void)
{
    bool right = works(HUB_SLOT_RIGHT), left = works(HUB_SLOT_LEFT);
    light_t next = LIGHT_WAITING;
    if (hub_sie_failed()) next = LIGHT_FAILED;
    else if (wake.host_seen && !host_active()) next = light_of_sleep();
    else if (giving_up.lost) next = LIGHT_ASLEEP;
    else if (right && left) next = joycon2_mouse_wanted(&halves[HUB_SLOT_RIGHT].joycon) ? LIGHT_MOUSE : LIGHT_BOTH;
    else if (right || left) next = LIGHT_ONE;
    if (next == light) return;
    light = next;

    uint8_t r, g, b;
    switch (next) {
        case LIGHT_ONE:    leds_set_color(64, 24, 0); break;  // orange: one half works
        case LIGHT_BOTH:   leds_set_color(0, 0, 64); break;   // blue: both work
        case LIGHT_MOUSE:  leds_set_color(0, 64, 0); break;   // green: with the mouse
        case LIGHT_FAILED:                                    // red: core 1 does not follow,
        case LIGHT_NOT_HEARD: leds_set_color(64, 0, 0); break;  // or the host does not wake up
        case LIGHT_ASLEEP:                                    // white: the host sleeps or has given us up,
        case LIGHT_CALLING: leds_set_color(24, 24, 24); break;  // blinking: we try to wake it
        case LIGHT_PAUSE:  leds_set_color(0, 0, 0); break;
        default:
            usbd_get_mode_color(USB_OUTPUT_MODE_JOYCON2, &r, &g, &b);
            leds_set_color(r, g, b);
            break;
    }
}

static void send_reply(uint8_t slot)
{
    const uint8_t* reply = NULL;
    uint16_t len = joycon2_pipe_next(&halves[slot].pipe, &reply);
    if (len && hub_usb_send(slot, HUB_EP2_IN, reply, len)) joycon2_pipe_sent(&halves[slot].pipe);
}

static bool stick_moved(uint8_t slot)
{
    int dx = stick_x[slot] - 128, dy = stick_y[slot] - 128;
    return dx > STICK_MOVED || dx < -STICK_MOVED || dy > STICK_MOVED || dy < -STICK_MOVED;
}

static void lift_mouse(uint32_t now_us)
{
    if (mouse.touching) return;
    if (stick_moved(HUB_SLOT_RIGHT) || now_us - mouse.used_us >= MOUSE_REST_US) mouse.in_use = false;
}

// Whether the report was for the settings and not from a console
static switch_setup_command_t asked[HUB_SLOTS];  // waits for its answer
static bool setup_received(uint8_t slot, const uint8_t* report, uint16_t len)
{
    uint8_t before = back.off;
    switch_setup_command_t command = setup_channel_received(report, len, &back);
    if (command == SWITCH_SETUP_NONE) return false;
    asked[slot] = command;
    if (command == SWITCH_SETUP_CENTER) switch_center_ask(&center);
    uint8_t now_off = back.off & ~before;
    if (now_off & SWITCH_OFF_GYRO) {
        joycon2_motion_hold(&halves[HUB_SLOT_RIGHT].joycon.motion);
        joycon2_motion_hold(&halves[HUB_SLOT_LEFT].joycon.motion);
    }
    if (now_off & SWITCH_OFF_MOUSE) memset(&mouse, 0, sizeof(mouse));
    return true;
}

// What a half says now. Takes the ways of the fingers with it.
static uint32_t sent[HUB_SLOTS];
static joycon2_input_t take_input(uint8_t slot, uint32_t now_us)
{
    joycon2_input_t now = { .buttons = buttons_now, .x = stick_x[slot], .y = stick_y[slot] };
    if (slot == HUB_SLOT_LEFT) {
        now.buttons = switch_pad_scroll_apply(&scroll, now_us, now.buttons);
    } else {
        lift_mouse(now_us);
        now.on_surface = switch_pad_mouse_take(&mouse, now_us, &now.dx, &now.dy);
        if (mouse.clicked) now.buttons |= JP_BUTTON_R1;   // the left button of the mouse
        if (scroll.clicked) now.buttons |= JP_BUTTON_B2;  // A for the left trackpad: only this half has one
        live.mouse = now.on_surface;
    }
    sent[slot] = now.buttons;
    return now;
}

static bool send_answer(uint8_t slot, uint32_t now_us)
{
    if (asked[slot] == SWITCH_SETUP_NONE) return false;
    for (int half = HUB_SLOT_RIGHT; half <= HUB_SLOT_LEFT; half++) {
        if (!halves[half].joycon.reports_on) take_input(half, now_us);  // nobody else does
    }
    live.sent = sent[HUB_SLOT_RIGHT] | sent[HUB_SLOT_LEFT];
    live.sent_sticks[0] = stick_x[HUB_SLOT_LEFT];
    live.sent_sticks[1] = stick_y[HUB_SLOT_LEFT];
    live.sent_sticks[2] = stick_x[HUB_SLOT_RIGHT];
    live.sent_sticks[3] = stick_y[HUB_SLOT_RIGHT];
    uint8_t report[SWITCH_SETUP_LEN];
    setup_channel_answer(asked[slot], &live, SWITCH_SETUP_REPORT_OUT, report);
    asked[slot] = SWITCH_SETUP_NONE;
    hub_usb_send(slot, HUB_EP1_IN, report, sizeof(report));
    return true;
}

static void send_report(uint8_t slot)
{
    uint32_t now_us = platform_time_us();
    if (!hub_usb_can_send(slot, HUB_EP1_IN) || send_answer(slot, now_us) || !halves[slot].joycon.reports_on) return;
    joycon2_input_t now = take_input(slot, now_us);
    uint8_t report[1 + JOYCON2_REPORT_LEN];
    report[0] = slot == HUB_SLOT_LEFT ? JOYCON2_REPORT_ID_LEFT : JOYCON2_REPORT_ID;
    joycon2_report(&halves[slot].joycon, &now, now_us, &report[1]);
    hub_usb_send(slot, HUB_EP1_IN, report, sizeof(report));
}

#ifdef CONFIG_JOYCON2_PAIR_TRIAL
// For the first tests at a PC: back to the bootloader when nobody talks to the board for long
#define TRIAL_MS 20000
static void trial_task(void)
{
    static uint32_t since_ms;
    uint32_t now_ms = platform_time_ms();
    if (!since_ms || hub_usb_configured(HUB_SLOT_RIGHT)) since_ms = now_ms;
    if (now_ms - since_ms > TRIAL_MS) reset_usb_boot(0, 0);
    static uint32_t last_us;
    uint32_t now_us = platform_time_us();
    if (last_us && now_us - last_us > hub_sie_stats.longest_task) hub_sie_stats.longest_task = now_us - last_us;
    last_us = now_us;
}
#endif

#ifdef CONFIG_JOYCON2_PAIR_DIARY
// Asked by a PC: the way that waking a host can take, without a sleeping host
#define OFF_BUS_MS 250
static bool leave_once;
static void leave_task(void)
{
    static bool off;
    static uint32_t since_ms;
    uint32_t now = platform_time_ms();
    if (leave_once) {
        leave_once = false;
        off = true;
        since_ms = now;
        hub_sie_disconnect();
        hub_usb_init();
    }
    if (!off || now - since_ms < OFF_BUS_MS) return;
    off = false;
    hub_sie_connect();
}
#endif

// Core 1 has lost something and will not get it back. The red light can be seen for a moment.
#define FAILED_MS 1000
static void restart_if_failed(void)
{
    static uint32_t well_ms;
    uint32_t now = platform_time_ms();
    if (!hub_sie_failed()) {
        well_ms = now;
    } else if (now - well_ms >= FAILED_MS) {
#ifdef CONFIG_JOYCON2_PAIR_DIARY
        hub_diary('F', 0, NULL, 0);
        hub_diary_save();
#endif
        platform_reboot();
    }
}

#define MOST_EVENTS 32  // at once: without a host the bus can look like one reset after the other

static void pair_task(void)
{
    if (!connected) {
        if (!hub_sie_running()) return;
        hub_usb_init();
        hub_sie_connect();
        connected = true;
    }
    use_buttons(back.before);  // time passes, too
    return_to_host();
    wake_host();
    update_light();
    restart_if_failed();
#ifdef CONFIG_SC2_TUNES
    sc2_tunes_mode(SC2_WITH_PAIR, back.off & SWITCH_OFF_RUMBLE);
#endif
#ifdef CONFIG_JOYCON2_PAIR_DIARY
    hub_diary_task(host_active());
    leave_task();
#endif
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
    trial_task();
#endif

    uint32_t now_us = platform_time_us();
#ifdef CONFIG_JOYCON2_PAIR_TRACE
    // The second packet of a command comes at once. If not, the last steps of core 1 are worth reading
    static uint32_t begun_us[HUB_SLOTS];
    for (uint8_t slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
        if (!halves[slot].pipe.have) begun_us[slot] = now_us;
        else if (now_us - begun_us[slot] > 4000) hub_sie_trace_stop = true;
    }
#endif
    hub_event_t event;
    for (int i = 0; i < MOST_EVENTS && hub_sie_event(&event); i++) hub_usb_event(&event, now_us);
    hub_usb_task(now_us);
    for (uint8_t slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
        send_reply(slot);
        send_report(slot);
    }
}

// ============================================================================
// WHAT THE HUB ASKS FOR
// ============================================================================

void hub_usb_configured_cb(uint8_t slot)
{
    joycon2_connect(&halves[slot].joycon);
    joycon2_pipe_reset(&halves[slot].pipe);
    asked[slot] = SWITCH_SETUP_NONE;
}

void hub_usb_received_cb(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len)
{
    half_t* h = &halves[slot];
    if (channel == HUB_EP1_OUT && !setup_received(slot, data, len)) joycon2_output(&h->joycon, data, len, platform_time_us());
    if (channel != HUB_EP2_OUT) return;
    uint16_t all = joycon2_pipe_packet(&h->pipe, data, len);
    if (!all) return;  // more is to come
    const uint8_t* command = h->pipe.command;
    hub_diary('C', slot, command, command[0] == 0x15 ? 4 : (uint8_t)(all < HUB_DIARY_DATA ? all : HUB_DIARY_DATA));  // 0x15 has keys
    if (all >= 4) pair_return_command(&giving_up, command[0], command[3]);
    uint8_t* reply = joycon2_pipe_reply(&h->pipe);
    if (!reply) {  // the host does not fetch them: the oldest one makes room
        joycon2_pipe_sent(&h->pipe);
        reply = joycon2_pipe_reply(&h->pipe);
    }
    joycon2_pipe_replied(&h->pipe, joycon2_command(&h->joycon, command, all, reply));
#ifdef CONFIG_SC2_TUNES
    // A Steam Controller plays a tune, others vibrate. It is not known here before its first
    // button, but it can be looked for already
    if (joycon2_rumble_searched(&h->joycon.rumble) && sc2_tune_search()) {
        if (with_sc2) joycon2_rumble_sample(&h->joycon.rumble, 0);
        sc2_tune_call(sc2_tune_search(), 0, platform_time_ms());  // as loud as it can
    }
#endif
}

uint16_t hub_usb_request_cb(uint8_t slot, uint8_t request, uint8_t out[HUB_CONTROL_MAX])
{
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
    if (request == TRIAL_WINUSB_REQUEST) return trial_winusb(hub_usb_request_index(slot), JOYCON2_ITF_VENDOR, out);
#endif
    return joycon2_request(&halves[slot].joycon, request, out);
}

bool hub_usb_accept_cb(uint8_t slot, uint8_t request)
{
    (void)slot;
    return request == JOYCON2_REQUEST_SET_MAX_LEN;
}

static const char* text_of(uint8_t slot, uint8_t index)
{
#ifdef CONFIG_JOYCON2_PAIR_TRACE
    static char box[64];
    static uint32_t page;
    if (index == 0xDF) hub_sie_trace_stop = false;
    if (index >= 0x20 && index < 0x20 + HUB_TRACE / 32) {  // which page to read, 0xDF goes on
        hub_sie_trace_stop = true;
        page = index - 0x20u;
        return "page";
    }
    if (index >= 0xB0 && index < 0xC0) {  // two lines of it, the oldest first
        uint32_t at = hub_sie_trace_at + page * 32 + 2 * (index - 0xB0u);
        const volatile hub_sie_trace_t* a = &hub_sie_trace[at % HUB_TRACE];
        const volatile hub_sie_trace_t* b = &hub_sie_trace[(at + 1) % HUB_TRACE];
        snprintf(box, sizeof(box), "%c%08lx%08lx%08lx%c%08lx%08lx%08lx", (char)a->letter, (unsigned long)a->time, (unsigned long)a->a,
                 (unsigned long)a->b, (char)b->letter, (unsigned long)b->time, (unsigned long)b->a, (unsigned long)b->b);
        return box;
    }
#endif
#ifdef CONFIG_JOYCON2_PAIR_DIARY
    if (index == 0xE1) reset_usb_boot(0, 0);
    if (index == 0xE6) leave_once = true;
    if (index == 0xE7) usbd_swap_mode(USB_OUTPUT_MODE_SWITCH_PRO);
#ifdef CONFIG_SC2_TUNES
    sc2_tune_probe(index, platform_time_ms());
    if (index == 0xEF) return sc2_tunes_text();
    if (index == 0xE8) return sc2_battery_text();
    if (index == 0xE4) return sc2_state_text();
    if (index == 0xE5) {
        static char text[8];
        snprintf(text, sizeof(text), "off%u", back.off);
        return text;
    }
    if (index == 0xDF) {  // what a console sends to find a controller, over USB
        static const uint8_t find[] = { 0x0A, 0x91, 0x00, 0x02, 0x00, 0x04, 0x00, 0x00, JOYCON2_SAMPLE_FIND, 0x00, 0x00, 0x00 };
        hub_usb_received_cb(slot, HUB_EP2_OUT, find, sizeof(find));
    }
#endif
    if (index == 0xE9) while (true) {}  // hangs: does the board come back?
    if (index == 0xEA) ((void (*)(void))0)();  // and after a crash?
    const char* line = hub_diary_text(index);
    if (line) return line;
#endif
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
    if (index == 0xE1) reset_usb_boot(0, 0);
    const volatile hub_sie_stats_t* s = &hub_sie_stats;
    static char text[64];
    if (index == 0xE0) {
        snprintf(text, sizeof(text), "%sp%u:%u-%u a%u sw%lu tight%lu late%lu max%lu blind%lu", hub_sie_failed() ? "FAILED " : "",
                 s->phase, s->first_phase, s->last_phase, s->levels, (unsigned long)s->switches, (unsigned long)s->tight,
                 (unsigned long)s->late, (unsigned long)s->slowest, (unsigned long)s->blind);
        return text;
    }
    if (index == 0xDE) {
        snprintf(text, sizeof(text), "pause%lu,%lu ?after%lu,%lu,%lu,%lu", (unsigned long)s->pauses, (unsigned long)(s->longest_pause / HUB_CLOCK_KHZ),
                 (unsigned long)s->unknown_after[0], (unsigned long)s->unknown_after[1], (unsigned long)s->unknown_after[2],
                 (unsigned long)s->unknown_after[3]);
        return text;
    }
    if (index >= 0xC0 && index < 0xDE) {  // 0xC0 + the phase to use, 0xC0 = the one that was found
        hub_sie_stats.phase_wanted = index == 0xC0 ? s->phase : index - 0xC0u;
        snprintf(text, sizeof(text), "phase %lu", (unsigned long)s->phase_wanted);
        return text;
    }
    if (index == 0xE3) {
        snprintf(text, sizeof(text), "S%lu,%lu,%lu/%lu,%lu,%lu none%lu,%lx", (unsigned long)s->setup_tokens[0], (unsigned long)s->setup_tokens[1],
                 (unsigned long)s->setup_tokens[2], (unsigned long)s->setups[0], (unsigned long)s->setups[1], (unsigned long)s->setups[2],
                 (unsigned long)s->nobody, (unsigned long)s->nobody_found);
        return text;
    }
    if (index == 0xE5) {
        snprintf(text, sizeof(text), "off%u", back.off);
        return text;
    }
    if (index == 0xE4) {
        snprintf(text, sizeof(text), "refused%lu,%08lx%08lx task%lu", (unsigned long)s->refused, (unsigned long)s->refused_setup[0],
                 (unsigned long)s->refused_setup[1], (unsigned long)s->longest_task);
        hub_sie_stats.longest_task = 0;
        return text;
    }
    if (index == 0xE2) {
        snprintf(text, sizeof(text), "t%lu,%lu,%lu over%lu,%lu fr%lu ?%lu,%02x", (unsigned long)s->tokens[0],
                 (unsigned long)s->tokens[1], (unsigned long)s->tokens[2], (unsigned long)s->overtime,
                 (unsigned long)s->longest_token, (unsigned long)s->longest_frame, (unsigned long)s->unknown, s->unknown_kind);
        return text;
    }
#endif
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
    if (index == 3) return "T1";  // Windows remembers a device by it, and that this one had no driver
#endif
    if (index == 0xEE) return "MSFT100\x01";
    if (index < 1 || index > sizeof(joycon2_strings) / sizeof(joycon2_strings[0])) return NULL;
    if (slot == HUB_SLOT_LEFT && index == JOYCON2_NAME_STRING) return JOYCON2_NAME_LEFT;
    return joycon2_strings[index - 1];
}

const uint8_t* hub_usb_descriptor_cb(uint8_t slot, uint8_t type, uint8_t index, uint16_t* len)
{
    static uint8_t desc[HUB_CONTROL_MAX];
    bool left = slot == HUB_SLOT_LEFT;
    if (type == 3) {
        uint8_t size = 2;
        if (index == 0) {
            for (unsigned i = 0; i < sizeof(joycon2_languages) / sizeof(joycon2_languages[0]); i++) {
                desc[size++] = (uint8_t)joycon2_languages[i];
                desc[size++] = (uint8_t)(joycon2_languages[i] >> 8);
            }
        } else {
            const char* text = text_of(slot, index);
            if (!text) return NULL;
            for (; *text && size + 2u <= sizeof(desc); text++) {
                desc[size++] = (uint8_t)*text;
                desc[size++] = 0;
            }
        }
        desc[0] = size;
        desc[1] = 3;
        *len = size;
        return desc;
    }
    if (type != 0x22 && index != 0) return NULL;
    switch (type) {
        case 1:
            *len = sizeof(joycon2_device_descriptor);
            return left ? left_device : joycon2_device_descriptor;
        case 2:
            *len = sizeof(joycon2_config_descriptor);
            memcpy(desc, joycon2_config_descriptor, sizeof(joycon2_config_descriptor));
            desc[7] |= HUB_CAN_WAKE;
            return desc;
        case 6:
            *len = sizeof(joycon2_device_qualifier);
            return joycon2_device_qualifier;
        case 0x22:
            *len = sizeof(joycon2_report_descriptor);
            return left ? left_report : joycon2_report_descriptor;
        default:
            return NULL;
    }
}

// ============================================================================
// MODE
// ============================================================================

static const uint8_t* pair_get_device_descriptor(void)
{
    return joycon2_device_descriptor;
}

static const uint8_t* pair_get_config_descriptor(void)
{
    return joycon2_config_descriptor;
}

static const uint8_t* pair_get_report_descriptor(void)
{
    return joycon2_report_descriptor;
}

const usbd_mode_t joycon2_pair_mode = {
    .name = "Joy-Con 2 pair",
    .mode = USB_OUTPUT_MODE_JOYCON2,
    .get_device_descriptor = pair_get_device_descriptor,
    .get_config_descriptor = pair_get_config_descriptor,
    .get_report_descriptor = pair_get_report_descriptor,
    .init = pair_init,
    .send_report = pair_send_report,
    .is_ready = pair_is_ready,
    .get_feedback = pair_get_feedback,
    .task = pair_task,
};
