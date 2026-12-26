// steam_controller_2.h - Valve Steam Controller 2 (codename "Triton" / "Roy")
// VID: 0x28DE  PIDs: 0x1302 (wired) / 0x1304 (puck dongle)
//
// USB report ID 0x45 (= 69) input layout decoded from
// jfedor2/hid-remapper firmware/src/quirks.cc @ commit 722ea05
// (originally 0x42 = 66 in commit e2d0a5e; Valve firmware update bumped it
// to 0x45). The device's published HID descriptor is unusable — the entire
// layout below is manual.
//
// Report layout (64-byte interrupt-IN, bit offsets from start of report):
//   bit 0   : report ID byte (0x45)
//   bit 8-37: 30 packed button/touch bits (see steam_controller_2.c)
//   bit 40  : L2 analog (uint16, 0..32767)
//   bit 56  : R2 analog (uint16, 0..32767)
//   bit 72  : LX stick (int16, normal)
//   bit 88  : LY stick (int16, Valve sends +up — INVERT to HID convention)
//   bit 104 : RX stick (int16, normal)
//   bit 120 : RY stick (int16, +up — INVERT)
//   bit 136 : Trackpad1 X/Y/pressure (int16 ×3)
//   bit 184 : Trackpad2 X/Y/pressure (int16 ×3)
//   bit 264 : Accel X/Y/Z (int16 ×3)
//   bit 312 : Gyro X/Y/Z (int16 ×3)
//   bit 360 : Vno/Vbrx/Vbry/Vbrz (int16 ×4, role TBD)
//
// SPDX-License-Identifier: Apache-2.0

#ifndef STEAM_CONTROLLER_2_H
#define STEAM_CONTROLLER_2_H

#include "../../../hid_device.h"

#define SC2_VID            0x28DE
#define SC2_PID_WIRED      0x1302
#define SC2_PID_PUCK       0x1304
#define SC2_INPUT_REPORT_ID 0x42   // ID_TRITON_CONTROLLER_STATE (TritonMTUFull_t, 54B)
#define SC2_BATTERY_REPORT_ID 0x43 // ID_TRITON_BATTERY_STATUS (TritonBatteryStatus_t, 15B)
#define SC2_WIRELESS_X_REPORT_ID 0x46 // ID_TRITON_WIRELESS_STATUS_X
#define SC2_WIRELESS_REPORT_ID 0x79   // ID_TRITON_WIRELESS_STATUS (TritonWirelessStatus_t)

// The puck says that its controller has gone (powered off or out of range).
// Byte 1: 1 = disconnected, 2 = connected (SDL ETritonWirelessState).
static inline bool sc2_is_disconnect_report(const uint8_t* report, uint16_t len)
{
    return len >= 2 && report[1] == 1 &&
           (report[0] == SC2_WIRELESS_REPORT_ID || report[0] == SC2_WIRELESS_X_REPORT_ID);
}

// The 32 button bits of a state report. Names and values as in SDL's TritonButtons.
#define SC2_RIGHT_PAD_CLICK 0x00400000u
#define SC2_LEFT_PAD_CLICK  0x04000000u
static inline uint32_t sc2_button_bits(const uint8_t* report)
{
    return report[2] | (uint32_t)report[3] << 8 | (uint32_t)report[4] << 16 | (uint32_t)report[5] << 24;
}

// HAPTIC_RUMBLE output report without its ID (MsgHapticRumble in SDL): type,
// intensity (16 bits), then speed (16 bits) and gain for the left and right motor.
// SDL only sets the speeds.
#define SC2_RUMBLE_REPORT_ID 0x80
#define SC2_RUMBLE_PAYLOAD_LEN 9
static inline void sc2_rumble_payload(uint8_t left, uint8_t right, uint8_t p[SC2_RUMBLE_PAYLOAD_LEN])
{
    for (int i = 0; i < SC2_RUMBLE_PAYLOAD_LEN; i++) p[i] = 0;
    p[3] = p[4] = left;   // 0..255 -> 0..65535
    p[6] = p[7] = right;
}

// Steam + Y held together switches the controller off, the combination Steam uses. By
// itself the controller only knows Steam held for about 5 seconds.
#define SC2_BUTTON_Y     0x00000008u
#define SC2_BUTTON_STEAM 0x00010000u
#define SC2_OFF_BUTTONS  (SC2_BUTTON_Y | SC2_BUTTON_STEAM)
#define SC2_OFF_HOLD_MS  1000  // not by accident
#define SC2_OFF_AGAIN_MS 100   // the radio link may lose a command, so it is repeated while the controller talks
#define SC2_OFF_GONE_MS  300   // silent for so long: it is off
#define SC2_OFF_QUIET_MS 3000  // nothing else is sent then. If it is still on after that, it does not listen

typedef struct {
    bool     held;       // both, since since_ms
    bool     decided;    // held for long enough: the command follows at command_ms
    bool     sent;       // the command: first at sent_ms, last at again_ms
    uint32_t since_ms, command_ms;
    uint32_t sent_ms, again_ms;
    uint32_t seen_ms;    // the last state report
    uint32_t hidden;     // of the two, from the host, each until it is let go
} sc2_off_t;

// Every state report. Returns the buttons that the host may see.
static inline uint32_t sc2_off_buttons(sc2_off_t* off, uint32_t bits, uint32_t now_ms)
{
    bool both = (bits & SC2_OFF_BUTTONS) == SC2_OFF_BUTTONS;
    if ((off->sent || off->decided) && now_ms - off->seen_ms >= SC2_OFF_GONE_MS) *off = (sc2_off_t){ 0 };  // it is on again
    off->seen_ms = now_ms;
    if (both && !off->held) {
        off->since_ms = now_ms;
        off->sent = false;
        off->hidden = SC2_OFF_BUTTONS;
    }
    off->held = both;
    off->hidden &= bits;
    return bits & ~off->hidden;
}

// Whether both have just been held for long enough. Says so once. The command waits for so
// long, to play something before. From now on it does not matter whether they are let go.
static inline bool sc2_off_decides(sc2_off_t* off, uint32_t now_ms, uint32_t wait_ms)
{
    if (off->decided || off->sent || !off->held || now_ms - off->since_ms < SC2_OFF_HOLD_MS) return false;
    if (now_ms - off->seen_ms >= SC2_OFF_AGAIN_MS) return false;  // nobody listens
    off->decided = true;
    off->command_ms = now_ms + wait_ms;
    return true;
}

// Whether the command has to go out now: call sc2_off_sent() when it is on its way
static inline bool sc2_off_due(const sc2_off_t* off, uint32_t now_ms)
{
    if (now_ms - off->seen_ms >= SC2_OFF_AGAIN_MS) return false;
    if (!off->sent) return off->decided && (int32_t)(now_ms - off->command_ms) >= 0;
    return now_ms - off->sent_ms < SC2_OFF_QUIET_MS && now_ms - off->again_ms >= SC2_OFF_AGAIN_MS;
}

static inline void sc2_off_sent(sc2_off_t* off, uint32_t now_ms)
{
    if (!off->sent) off->sent_ms = now_ms;
    off->sent = true;
    off->decided = false;
    off->again_ms = now_ms;
}

static inline bool sc2_off_quiet(const sc2_off_t* off, uint32_t now_ms)
{
    return off->sent && now_ms - off->sent_ms < SC2_OFF_QUIET_MS;
}

// The command: a feature report that starts with its ID. ID_TURN_OFF_CONTROLLER is in SDL's
// controller_constants.h, what follows was seen from Steam (OpenPuck docs/PROTOCOL.md) and
// tried with a puck (slaydin91/SteamControllerOff, ddeverill/SteamlessController #115).
#define SC2_FEATURE_REPORT_ID 1
#define SC2_FEATURE_LEN       64
static inline void sc2_off_command(uint8_t report[SC2_FEATURE_LEN])
{
    static const uint8_t command[7] = { SC2_FEATURE_REPORT_ID, 0x9F, 4, 'o', 'f', 'f', '!' };
    for (int i = 0; i < SC2_FEATURE_LEN; i++) report[i] = i < (int)sizeof(command) ? command[i] : 0;
}

extern DeviceInterface steam_controller_2_interface;

#endif // STEAM_CONTROLLER_2_H
