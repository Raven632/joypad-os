// joycon2_mode.c - right Joy-Con 2 USB device mode: a mouse for the Switch 2
// SPDX-License-Identifier: Apache-2.0
//
// Connects the protocol logic (joycon2/joycon2_proto.c) to TinyUSB. The right trackpad is
// the mouse. TinyUSB's own HID driver sends the reports; the class driver here serves the
// bulk interface, where the console sends its commands.
//
// The board can be only one half of a pair, so this is a guest of Switch Pro mode: a
// combination of buttons leads here and back (switch_pro/switch_back.h).

#include "tusb.h"
#include "device/usbd_pvt.h"
#include "../tusb_compat.h"
#include "../usbd_mode.h"
#include "../motion_source.h"
#include "../usbd.h"
#include "descriptors/joycon2_descriptors.h"
#include "joycon2/joycon2_proto.h"
#include "joycon2/switch_pad_mouse.h"
#include "switch_pro/switch_pro_proto.h"
#include "switch_pro/switch_pad_scroll.h"
#include "switch_pro/switch_back.h"
#include "platform/platform.h"
#include "core/buttons.h"
#include "core/services/leds/leds.h"
#include "core/services/storage/flash.h"
#include <string.h>

static joycon2_t joycon;
static joycon2_input_t input;
static switch_pad_mouse_t mouse;    // the right trackpad
static switch_pad_scroll_t scroll;  // the left one steps through menus
static switch_back_t back;          // the back buttons, also change back to the Pro Controller
#define BACK_BUZZ_STRENGTH 180

CFG_TUD_MEM_SECTION CFG_TUD_MEM_ALIGN static uint8_t command[JOYCON2_COMMAND_LEN];
CFG_TUD_MEM_SECTION CFG_TUD_MEM_ALIGN static uint8_t sending[JOYCON2_REPLY_MAX];
static uint8_t reply[JOYCON2_REPLY_MAX];
static uint16_t reply_len;  // 0 = nothing to send

// The console shows nothing when it dislikes a controller. The light tells how far it got.
typedef enum { LIGHT_WAITING, LIGHT_TALKED, LIGHT_MOUSE } light_t;
static light_t light;
static bool talked;

static void joycon2_mode_init(void)
{
    char serial[17];
    uint8_t address[6];
    platform_get_serial(serial, sizeof(serial));
    switch_pro_mac_from_serial(serial, address);
    address[5] ^= 0x02;  // not the one of the Pro Controller: the console remembers both
    joycon2_init(&joycon, address);
    memset(&input, 0, sizeof(input));
    input.x = input.y = 128;
    memset(&mouse, 0, sizeof(mouse));
    memset(&scroll, 0, sizeof(scroll));
    flash_t* settings = flash_get_settings();
    switch_back_init(&back, settings ? settings->back_buttons : NULL);
    reply_len = 0;
    talked = false;
    light = LIGHT_WAITING;
}

// Always: send_report() only stores the state.
static bool joycon2_mode_is_ready(void)
{
    return true;
}

static void use_buttons(uint32_t buttons)
{
    switch (switch_back_update(&back, buttons, platform_time_ms())) {
        case SWITCH_BACK_SWAP:
            usbd_swap_mode(USB_OUTPUT_MODE_SWITCH_PRO);
            break;
        case SWITCH_BACK_CHANGED: {
            flash_t* settings = flash_get_settings();
            if (!settings) break;
            switch_back_store(&back, settings->back_buttons);
            flash_save(settings);
            break;
        }
        default:
            break;
    }
    input.buttons = switch_back_apply(&back, buttons);
}

// Only remembers the state: joycon2_mode_task() sends it.
static bool joycon2_mode_send_report(uint8_t player_index,
                                     const input_event_t* event,
                                     const profile_output_t* profile_out,
                                     uint32_t buttons)
{
    (void)player_index;
    if (event->type == INPUT_TYPE_NONE) switch_back_cancel(&back);  // the controller has gone
    use_buttons(buttons);
    input.x = profile_out->left_x;
    input.y = profile_out->left_y;
    // Other controllers report two fingers on one pad
    bool pads = event->has_touch && back.state != SWITCH_BACK_CHOOSING &&
                motion_source_is_sc2(event->dev_addr, event->instance);
    switch_pad_mouse_touch(&mouse, platform_time_us(), pads && event->touch[1].active, pads && event->touch[1].clicked,
                           event->touch[1].x, event->touch[1].y);
    switch_pad_scroll_touch(&scroll, pads && event->touch[0].active, pads && event->touch[0].clicked,
                            event->touch[0].x, event->touch[0].y);
    return true;
}

// Only the answers to the back buttons: the console's vibration is not passed on yet.
static bool joycon2_mode_get_feedback(output_feedback_t* fb)
{
    fb->rumble_left = fb->rumble_right = switch_back_buzzing(&back, platform_time_ms()) ? BACK_BUZZ_STRENGTH : 0;
    fb->dirty = true;
    return true;
}

static void update_light(void)
{
    light_t next = joycon2_mouse_wanted(&joycon) ? LIGHT_MOUSE : talked ? LIGHT_TALKED : LIGHT_WAITING;
    if (next == light) return;
    light = next;

    uint8_t r, g, b;
    switch (next) {
        case LIGHT_TALKED: leds_set_color(64, 24, 0); break;  // orange: known, but no mouse
        case LIGHT_MOUSE:  leds_set_color(0, 64, 0); break;   // green: it wants the mouse
        default:
            usbd_get_mode_color(USB_OUTPUT_MODE_JOYCON2, &r, &g, &b);
            leds_set_color(r, g, b);
            break;
    }
}

static void joycon2_mode_task(void)
{
    use_buttons(back.before);  // time passes, too
    update_light();
    if (!tud_ready()) {  // nobody takes the ways of the fingers, and later they would be old
        memset(&mouse, 0, sizeof(mouse));
        memset(&scroll, 0, sizeof(scroll));
    }
    if (!joycon.reports_on || !tud_hid_ready()) return;

    uint32_t now_us = platform_time_us();
    joycon2_input_t now = input;
    now.buttons = switch_pad_scroll_apply(&scroll, now_us, now.buttons);
    now.on_surface = switch_pad_mouse_take(&mouse, now_us, &now.dx, &now.dy);
    if (mouse.clicked) now.buttons |= JP_BUTTON_L2;  // R: the left button of the mouse

    uint8_t report[JOYCON2_REPORT_LEN];
    joycon2_report(&joycon, &now, now_us, report);
    tud_hid_report(JOYCON2_REPORT_ID, report, sizeof(report));
}

// ============================================================================
// COMMANDS: the bulk interface
// ============================================================================

static void driver_init(void)
{
    reply_len = 0;
}

static bool driver_deinit(void)
{
    return true;
}

static void driver_reset(uint8_t rhport)
{
    (void)rhport;
    reply_len = 0;
    talked = false;
}

static uint16_t driver_open(uint8_t rhport, tusb_desc_interface_t const* itf_desc, uint16_t max_len)
{
    TU_VERIFY(itf_desc->bInterfaceNumber == JOYCON2_ITF_VENDOR &&
              itf_desc->bInterfaceClass == TUSB_CLASS_VENDOR_SPECIFIC, 0);
    uint16_t len = (uint16_t)(sizeof(tusb_desc_interface_t) +
                              itf_desc->bNumEndpoints * sizeof(tusb_desc_endpoint_t));
    TU_VERIFY(max_len >= len, 0);

    joycon2_connect(&joycon);
    uint8_t const* desc = tu_desc_next(itf_desc);
    for (uint8_t i = 0; i < itf_desc->bNumEndpoints; i++) {
        TU_ASSERT(usbd_edpt_open(rhport, (tusb_desc_endpoint_t const*)desc), 0);
        desc = tu_desc_next(desc);
    }
    TU_ASSERT(usbd_edpt_xfer(rhport, JOYCON2_EP_BULK_OUT, command, sizeof(command)), 0);
    return len;
}

// Requests to the device itself go to tud_joycon2_vendor_control_xfer_cb().
static bool driver_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const* request)
{
    (void)rhport;
    (void)stage;
    (void)request;
    return false;
}

static void send_reply(uint8_t rhport)
{
    if (!reply_len || usbd_edpt_busy(rhport, JOYCON2_EP_BULK_IN)) return;
    uint16_t len = reply_len;
    memcpy(sending, reply, len);
    reply_len = 0;
    usbd_edpt_xfer(rhport, JOYCON2_EP_BULK_IN, sending, len);
}

static bool driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t len)
{
    if (ep_addr == JOYCON2_EP_BULK_OUT) {
        if (result == XFER_RESULT_SUCCESS) {
            uint16_t answered = joycon2_command(&joycon, command, (uint16_t)len, reply);
            if (answered) {
                reply_len = answered;
                talked = true;
            }
        }
        usbd_edpt_xfer(rhport, JOYCON2_EP_BULK_OUT, command, sizeof(command));
    }
    send_reply(rhport);
    return true;
}

static const usbd_class_driver_t driver = {
#if CFG_TUSB_DEBUG >= 2
    .name = "JOYCON2",
#endif
    .init = driver_init,
    .deinit = driver_deinit,
    .reset = driver_reset,
    .open = driver_open,
    .control_xfer_cb = driver_control_xfer_cb,
    .xfer_cb = driver_xfer_cb,
    .sof = NULL,
};

bool tud_joycon2_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const* request)
{
    CFG_TUD_MEM_SECTION CFG_TUD_MEM_ALIGN static uint8_t data[64];
    if (stage != CONTROL_STAGE_SETUP) return true;
    if (request->bmRequestType_bit.direction == TUSB_DIR_IN) {
        uint16_t len = joycon2_request(&joycon, request->bRequest, data);
        return len && tud_control_xfer(rhport, request, data, len);
    }
    if (request->bRequest != JOYCON2_REQUEST_SET_MAX_LEN) return false;
    if (request->wLength == 0) return tud_control_status(rhport, request);
    return tud_control_xfer(rhport, request, data, TU_MIN(request->wLength, sizeof(data)));
}

// ============================================================================
// DESCRIPTORS
// ============================================================================

uint16_t const* joycon2_mode_get_string(uint8_t index)
{
    static uint16_t desc[32];
    uint8_t count = 0;
    if (index == 0) {
        for (; count < TU_ARRAY_SIZE(joycon2_languages); count++) desc[1 + count] = joycon2_languages[count];
    } else {
        const char* text;
        if (index == 0xEE) text = "MSFT100\x01";
        else if (index <= TU_ARRAY_SIZE(joycon2_strings)) text = joycon2_strings[index - 1];
        else return NULL;
        for (; text[count] && count < TU_ARRAY_SIZE(desc) - 1; count++) desc[1 + count] = (uint8_t)text[count];
    }
    desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * count + 2));
    return desc;
}

uint8_t const* joycon2_mode_get_device_qualifier(void)
{
    return joycon2_device_qualifier;
}

// The same configuration, only the intervals count differently at high speed
uint8_t const* joycon2_mode_get_other_speed_configuration(void)
{
    static uint8_t desc[sizeof(joycon2_config_descriptor)];
    memcpy(desc, joycon2_config_descriptor, sizeof(desc));
    desc[1] = TUSB_DESC_OTHER_SPEED_CONFIG;
    for (uint8_t* d = desc; d < desc + sizeof(desc); d += tu_desc_len(d)) {
        if (tu_desc_type(d) == TUSB_DESC_ENDPOINT && d[3] == TUSB_XFER_INTERRUPT) d[6] = 6;
    }
    return desc;
}

static const uint8_t* joycon2_mode_get_device_descriptor(void)
{
    return joycon2_device_descriptor;
}

static const uint8_t* joycon2_mode_get_config_descriptor(void)
{
    return joycon2_config_descriptor;
}

static const uint8_t* joycon2_mode_get_report_descriptor(void)
{
    return joycon2_report_descriptor;
}

static const usbd_class_driver_t* joycon2_mode_get_class_driver(void)
{
    return &driver;
}

const usbd_mode_t joycon2_mode = {
    .name = "Joy-Con 2",
    .mode = USB_OUTPUT_MODE_JOYCON2,

    .get_device_descriptor = joycon2_mode_get_device_descriptor,
    .get_config_descriptor = joycon2_mode_get_config_descriptor,
    .get_report_descriptor = joycon2_mode_get_report_descriptor,

    .init = joycon2_mode_init,
    .send_report = joycon2_mode_send_report,
    .is_ready = joycon2_mode_is_ready,

    .handle_output = NULL,
    .get_rumble = NULL,
    .get_feedback = joycon2_mode_get_feedback,
    .get_report = NULL,
    .get_class_driver = joycon2_mode_get_class_driver,
    .task = joycon2_mode_task,
};
