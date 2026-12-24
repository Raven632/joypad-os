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

extern DeviceInterface steam_controller_2_interface;

#endif // STEAM_CONTROLLER_2_H
