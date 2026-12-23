// switch_pro_proto.c - Switch Pro Controller protocol over USB (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pro_proto.h"
#include "core/buttons.h"
#include <string.h>

// USB commands, byte 1 of report 0x80
#define USB_CMD_STATUS     0x01
#define USB_CMD_HANDSHAKE  0x02
#define USB_CMD_HIGH_SPEED 0x03
#define USB_CMD_FORCE_USB  0x04  // no reply: the state reports start instead

// Subcommands, byte 10 of report 0x01
#define SUBCMD_PAIRING          0x01
#define SUBCMD_DEVICE_INFO      0x02
#define SUBCMD_SET_INPUT_MODE   0x03
#define SUBCMD_TRIGGER_TIMES    0x04
#define SUBCMD_SET_SHIPMENT     0x08
#define SUBCMD_FLASH_READ       0x10
#define SUBCMD_FLASH_WRITE      0x11
#define SUBCMD_NFC_CONFIG       0x21
#define SUBCMD_NFC_STATE        0x22
#define SUBCMD_SET_PLAYER_LEDS  0x30
#define SUBCMD_GET_PLAYER_LEDS  0x31
#define SUBCMD_SET_HOME_LED     0x38
#define SUBCMD_ENABLE_IMU       0x40
#define SUBCMD_IMU_SENSITIVITY  0x41
#define SUBCMD_READ_IMU         0x43
#define SUBCMD_ENABLE_VIBRATION 0x48
#define SUBCMD_GET_VOLTAGE      0x50

#define OUT_RUMBLE     2   // 4 bytes for the left side, 4 for the right
#define OUT_SUBCMD     10
#define OUT_SUBCMD_ARG 11

#define CONTROLLER_TYPE_PRO 0x03

// Marks a queued report 0x81 (USB reply). Real subcommand replies always have
// the top bit of the ack byte set, so 0 cannot be one.
#define ACK_USB_REPLY 0x00

const switch_pro_input_t switch_pro_neutral = {
    .lx = 128, .ly = 128, .rx = 128, .ry = 128,
};

// ============================================================================
// EMULATED FLASH
// ============================================================================

// Two 12-bit numbers in three bytes, the format of sticks and their calibration.
#define PACK12_0(x, y) ((x) & 0xFF)
#define PACK12_1(x, y) ((((x) >> 8) & 0x0F) | (((y) & 0x0F) << 4))
#define PACK12_2(x, y) (((y) >> 4) & 0xFF)
#define PACK12(v) PACK12_0(v, v), PACK12_1(v, v), PACK12_2(v, v)

// 0x6020: accelerometer origin, accelerometer scale, gyro origin, gyro scale.
// Zero origins: a zero reading means no motion.
static const uint8_t imu_calibration[24] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x00, 0x40,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3B, 0x34, 0x3B, 0x34, 0x3B, 0x34,
};

// 0x603D: the left stick stores max, center, min; the right one center, min, max.
static const uint8_t stick_calibration[18] = {
    PACK12(SWITCH_PRO_STICK_TRAVEL), PACK12(SWITCH_PRO_STICK_CENTER), PACK12(SWITCH_PRO_STICK_TRAVEL),
    PACK12(SWITCH_PRO_STICK_CENTER), PACK12(SWITCH_PRO_STICK_TRAVEL), PACK12(SWITCH_PRO_STICK_TRAVEL),
};

// 0x6050: body, buttons, left grip, right grip.
static const uint8_t colors[12] = {
    0x32, 0x32, 0x32, 0xFF, 0xFF, 0xFF, 0x32, 0x32, 0x32, 0x32, 0x32, 0x32,
};

// 0x6080: accelerometer offsets when lying flat.
static const uint8_t imu_horizontal_offsets[6] = { 0x50, 0xFD, 0x00, 0x00, 0xC6, 0x0F };

// 0x6086 for the left stick, 0x6098 for the right one: dead zone and range.
static const uint8_t stick_parameters[18] = {
    0x0F, 0x30, 0x61, 0xAE, 0x90, 0xD9, 0xD4, 0x14, 0x54,
    0x41, 0x15, 0x54, 0xC7, 0x79, 0x9C, 0x33, 0x36, 0x63,
};

typedef struct {
    uint16_t address;
    uint16_t len;
    const uint8_t* data;
} flash_block_t;

static const uint8_t device_type[2] = { CONTROLLER_TYPE_PRO, 0xA0 };
static const uint8_t color_info[1] = { 0x02 };  // body, button and grip colors are set

#define FLASH_BLOCK(address, array) { (address), sizeof(array), (array) }
static const flash_block_t flash_blocks[] = {
    FLASH_BLOCK(0x6012, device_type),
    FLASH_BLOCK(0x601B, color_info),
    FLASH_BLOCK(0x6020, imu_calibration),
    FLASH_BLOCK(0x603D, stick_calibration),
    FLASH_BLOCK(0x6050, colors),
    FLASH_BLOCK(0x6080, imu_horizontal_offsets),
    FLASH_BLOCK(0x6086, stick_parameters),
    FLASH_BLOCK(0x6098, stick_parameters),
};

uint8_t switch_pro_flash_byte(uint32_t address)
{
    for (unsigned i = 0; i < sizeof(flash_blocks) / sizeof(flash_blocks[0]); i++) {
        const flash_block_t* block = &flash_blocks[i];
        if (address >= block->address && address < (uint32_t)block->address + block->len) {
            return block->data[address - block->address];
        }
    }
    return 0xFF;  // erased flash: no serial number, no user calibration
}

// ============================================================================
// REPLIES
// ============================================================================

static void queue_reply(switch_pro_t* s, uint8_t ack, uint8_t subcommand,
                        const uint8_t* data, uint8_t len)
{
    if (s->reply_count == SWITCH_PRO_REPLY_SLOTS) return;  // the host asks again

    uint8_t slot = (uint8_t)((s->reply_head + s->reply_count) % SWITCH_PRO_REPLY_SLOTS);
    switch_pro_reply_t* reply = &s->replies[slot];
    if (len > sizeof(reply->data)) len = sizeof(reply->data);

    reply->ack = ack;
    reply->subcommand = subcommand;
    reply->len = len;
    if (len) memcpy(reply->data, data, len);
    s->reply_count++;
}

static void queue_identity(switch_pro_t* s)
{
    uint8_t data[8] = { 0x00, CONTROLLER_TYPE_PRO };
    for (int i = 0; i < 6; i++) data[2 + i] = s->mac[5 - i];  // reversed here only
    queue_reply(s, ACK_USB_REPLY, USB_CMD_STATUS, data, sizeof(data));
}

static void handle_usb_command(switch_pro_t* s, uint8_t command)
{
    switch (command) {
        case USB_CMD_STATUS:
            queue_identity(s);
            break;
        case USB_CMD_HANDSHAKE:
        case USB_CMD_HIGH_SPEED:
            queue_reply(s, ACK_USB_REPLY, command, NULL, 0);
            break;
        case USB_CMD_FORCE_USB:
            s->streaming = true;
            break;
        default:
            break;
    }
}

static void handle_flash_read(switch_pro_t* s, const uint8_t* arg, uint16_t arg_len)
{
    // The reply repeats the 4-byte address and the length, then the data.
    uint8_t data[sizeof(((switch_pro_reply_t*)0)->data)];
    if (arg_len < 5 || arg[4] > sizeof(data) - 5) return;

    uint32_t address = (uint32_t)arg[0] | ((uint32_t)arg[1] << 8) |
                       ((uint32_t)arg[2] << 16) | ((uint32_t)arg[3] << 24);
    memcpy(data, arg, 5);
    for (uint8_t i = 0; i < arg[4]; i++) data[5 + i] = switch_pro_flash_byte(address + i);
    queue_reply(s, 0x90, SUBCMD_FLASH_READ, data, (uint8_t)(5 + arg[4]));
}

static void handle_subcommand(switch_pro_t* s, uint8_t subcommand,
                              const uint8_t* arg, uint16_t arg_len)
{
    uint8_t first = arg_len ? arg[0] : 0;

    switch (subcommand) {
        case SUBCMD_PAIRING: {
            // Bluetooth pairing makes no sense on a cable: say it is finished.
            const uint8_t done[1] = { 0x03 };
            queue_reply(s, 0x81, subcommand, done, sizeof(done));
            break;
        }

        case SUBCMD_DEVICE_INFO: {
            uint8_t info[12] = { 0x04, 0x91, CONTROLLER_TYPE_PRO, 0x02 };  // firmware 4.91
            memcpy(&info[4], s->mac, 6);
            info[10] = 0x01;
            info[11] = 0x02;  // colors are in flash
            queue_reply(s, 0x82, subcommand, info, sizeof(info));
            break;
        }

        case SUBCMD_SET_INPUT_MODE:
            // The USB descriptor has no simple report, so 0x30 is the only one sent.
            if (first == SWITCH_PRO_IN_FULL_STATE) s->streaming = true;
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        case SUBCMD_TRIGGER_TIMES:
            queue_reply(s, 0x83, subcommand, NULL, 0);
            break;

        case SUBCMD_FLASH_READ:
            handle_flash_read(s, arg, arg_len);
            break;

        case SUBCMD_SET_PLAYER_LEDS:
            s->player_leds = first;
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        case SUBCMD_GET_PLAYER_LEDS:
            queue_reply(s, 0xB0, subcommand, &s->player_leds, 1);
            break;

        case SUBCMD_ENABLE_IMU:
            s->motion_mode = first;
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        case SUBCMD_IMU_SENSITIVITY:
            if (arg_len >= 2) switch_motion_set_sensitivity(&s->motion, arg[0], arg[1]);
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        case SUBCMD_ENABLE_VIBRATION:
            s->vibration_enabled = first != 0;
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        case SUBCMD_READ_IMU: {
            const uint8_t range[2] = { first, arg_len > 1 ? arg[1] : 0 };
            queue_reply(s, 0xC0, subcommand, range, sizeof(range));
            break;
        }

        case SUBCMD_GET_VOLTAGE: {
            const uint8_t voltage[2] = { 0x83, 0x06 };
            queue_reply(s, 0xD0, subcommand, voltage, sizeof(voltage));
            break;
        }

        case SUBCMD_SET_SHIPMENT:
        case SUBCMD_FLASH_WRITE:
        case SUBCMD_NFC_CONFIG:
        case SUBCMD_NFC_STATE:
        case SUBCMD_SET_HOME_LED:
            queue_reply(s, 0x80, subcommand, NULL, 0);
            break;

        default: {
            const uint8_t unknown[1] = { 0x03 };
            queue_reply(s, 0x80, subcommand, unknown, sizeof(unknown));
            break;
        }
    }
}

static void handle_rumble(switch_pro_t* s, const uint8_t* data)
{
    for (int side = 0; side < 2; side++) {
        s->rumble_strength[side] = switch_hd_rumble_decode(&s->rumble[side], &data[4 * side]);
    }
    s->rumble_count++;
}

// ============================================================================
// STATE REPORT
// ============================================================================

uint16_t switch_pro_stick_12bit(uint8_t value)
{
    int32_t offset = (int32_t)value - 128;                       // -128..127
    int32_t scaled = offset * SWITCH_PRO_STICK_TRAVEL / 127;
    if (scaled < -SWITCH_PRO_STICK_TRAVEL) scaled = -SWITCH_PRO_STICK_TRAVEL;
    return (uint16_t)(SWITCH_PRO_STICK_CENTER + scaled);
}

static void pack_stick(uint8_t x8, uint8_t y8, uint8_t out[3])
{
    uint16_t x = switch_pro_stick_12bit(x8);
    // Joypad: Y grows downwards. Switch: Y grows upwards.
    uint16_t y = (uint16_t)(2 * SWITCH_PRO_STICK_CENTER - switch_pro_stick_12bit(y8));
    out[0] = PACK12_0(x, y);
    out[1] = PACK12_1(x, y);
    out[2] = PACK12_2(x, y);
}

// High three bits: charge 0..4, bit 4: charging. The low nibble stays 0, as for
// a controller that runs on its own battery.
static uint8_t battery_byte(uint8_t percent, bool charging)
{
    uint8_t level;
    if (percent == 0 || percent >= 75) level = 4;  // unknown counts as full
    else if (percent >= 50) level = 3;
    else if (percent >= 25) level = 2;
    else if (percent >= 8) level = 1;
    else level = 0;
    return (uint8_t)((level << 5) | (charging ? 0x10 : 0x00));
}

typedef struct {
    uint32_t joypad;
    uint8_t byte;
    uint8_t mask;
} button_map_t;

static const button_map_t button_map[] = {
    { JP_BUTTON_B3, 3, 0x01 },  // Y, left
    { JP_BUTTON_B4, 3, 0x02 },  // X, top
    { JP_BUTTON_B1, 3, 0x04 },  // B, bottom
    { JP_BUTTON_B2, 3, 0x08 },  // A, right
    { JP_BUTTON_R1, 3, 0x40 },  // R
    { JP_BUTTON_R2, 3, 0x80 },  // ZR
    { JP_BUTTON_S1, 4, 0x01 },  // Minus
    { JP_BUTTON_S2, 4, 0x02 },  // Plus
    { JP_BUTTON_R3, 4, 0x04 },  // right stick click
    { JP_BUTTON_L3, 4, 0x08 },  // left stick click
    { JP_BUTTON_A1, 4, 0x10 },  // Home
    { JP_BUTTON_A2, 4, 0x20 },  // Capture
    { JP_BUTTON_DD, 5, 0x01 },
    { JP_BUTTON_DU, 5, 0x02 },
    { JP_BUTTON_DR, 5, 0x04 },
    { JP_BUTTON_DL, 5, 0x08 },
    { JP_BUTTON_L1, 5, 0x40 },  // L
    { JP_BUTTON_L2, 5, 0x80 },  // ZL
};

// Bytes 1..12, the same in reports 0x21 and 0x30.
static void fill_state(switch_pro_t* s, const switch_pro_input_t* in, uint8_t* out)
{
    out[1] = s->timer++;
    out[2] = battery_byte(in->battery, in->charging);
    out[4] = 0x80;  // always set by a Pro Controller
    for (unsigned i = 0; i < sizeof(button_map) / sizeof(button_map[0]); i++) {
        if (in->buttons & button_map[i].joypad) out[button_map[i].byte] |= button_map[i].mask;
    }
    pack_stick(in->lx, in->ly, &out[6]);
    pack_stick(in->rx, in->ry, &out[9]);
    out[12] = 0x09;  // ready for vibration data; some hosts send none while this is 0
}

// ============================================================================
// PUBLIC API
// ============================================================================

void switch_pro_init(switch_pro_t* s, const uint8_t mac[6])
{
    memset(s, 0, sizeof(*s));
    memcpy(s->mac, mac, 6);
    switch_pro_stop_rumble(s);
    switch_motion_reset(&s->motion);
}

void switch_pro_stop_rumble(switch_pro_t* s)
{
    for (int side = 0; side < 2; side++) {
        switch_hd_rumble_reset(&s->rumble[side]);
        s->rumble_strength[side] = 0;
    }
}

void switch_pro_connect(switch_pro_t* s)
{
    uint8_t mac[6];
    memcpy(mac, s->mac, 6);
    switch_pro_init(s, mac);
    queue_identity(s);
}

void switch_pro_handle_output(switch_pro_t* s, uint8_t report_id,
                              const uint8_t* data, uint16_t len)
{
    // Put the report id back so that offsets are the same for both paths.
    uint8_t report[SWITCH_PRO_REPORT_LEN];
    uint16_t offset = report_id ? 1 : 0;
    if (len > SWITCH_PRO_REPORT_LEN - offset) len = SWITCH_PRO_REPORT_LEN - offset;
    report[0] = report_id;
    if (len) memcpy(&report[offset], data, len);
    len = (uint16_t)(len + offset);
    if (len < 2) return;

    switch (report[0]) {
        case SWITCH_PRO_OUT_USB:
            handle_usb_command(s, report[1]);
            break;
        case SWITCH_PRO_OUT_SUBCOMMAND:
            if (len > OUT_SUBCMD) {
                handle_rumble(s, &report[OUT_RUMBLE]);
                handle_subcommand(s, report[OUT_SUBCMD], &report[OUT_SUBCMD_ARG],
                                  (uint16_t)(len - OUT_SUBCMD_ARG));
            }
            break;
        case SWITCH_PRO_OUT_RUMBLE:
            if (len >= OUT_RUMBLE + 8) handle_rumble(s, &report[OUT_RUMBLE]);
            break;
        default:
            break;
    }
}

bool switch_pro_next_report(switch_pro_t* s, const switch_pro_input_t* in,
                            uint8_t out[SWITCH_PRO_REPORT_LEN])
{
    if (s->reply_count) {
        const switch_pro_reply_t* reply = &s->replies[s->reply_head];
        memset(out, 0, SWITCH_PRO_REPORT_LEN);
        if (reply->ack == ACK_USB_REPLY) {
            out[0] = SWITCH_PRO_IN_USB_REPLY;
            out[1] = reply->subcommand;
            memcpy(&out[2], reply->data, reply->len);
        } else {
            out[0] = SWITCH_PRO_IN_SUBCOMMAND_REPLY;
            fill_state(s, in, out);
            out[13] = reply->ack;
            out[14] = reply->subcommand;
            memcpy(&out[15], reply->data, reply->len);
        }
        s->reply_head = (uint8_t)((s->reply_head + 1) % SWITCH_PRO_REPLY_SLOTS);
        s->reply_count--;
        return true;
    }

    if (!s->streaming) return false;

    memset(out, 0, SWITCH_PRO_REPORT_LEN);
    out[0] = SWITCH_PRO_IN_FULL_STATE;
    fill_state(s, in, out);
    switch_motion_fill(&s->motion, s->motion_mode, &out[13]);
    return true;
}

static uint8_t hex_digit(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    if (c >= 'A' && c <= 'F') return (uint8_t)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (uint8_t)(c - 'a' + 10);
    return 0;
}

void switch_pro_mac_from_serial(const char* serial_hex, uint8_t mac[6])
{
    mac[0] = 0x7C;
    mac[1] = 0xBB;
    mac[2] = 0x8A;
    mac[3] = mac[4] = mac[5] = 0;

    // The end of the serial number differs between boards, the start may not.
    unsigned len = (unsigned)strlen(serial_hex);
    unsigned digits = len < 6 ? len : 6;
    for (unsigned i = 0; i < digits; i++) {
        uint8_t value = hex_digit(serial_hex[len - 1 - i]);
        mac[5 - i / 2] |= (uint8_t)(value << (4 * (i % 2)));
    }
}
