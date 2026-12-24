// switch_motion.h - motion data in the format of a Switch Pro Controller
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_motion.c.
//
// Axes of a Pro Controller, right-handed: X points to the triggers, Y to the
// left, Z up out of the buttons. The host picks one of two formats with
// subcommand 0x40: plain accelerometer and gyroscope values, or accelerometer
// values with the orientation as a packed quaternion.
//
// Sources for the format facts:
//  - SDL src/joystick/hidapi/SDL_hidapi_switch.c (zlib): plain format, units.
//  - Linux drivers/hid/hid-nintendo.c: axes.
//  - dekuNukem/Nintendo_Switch_Reverse_Engineering: subcommand 0x41.
//  - MissionControl (GPL-2.0, no code used): layout of the quaternion format.

#ifndef SWITCH_MOTION_H
#define SWITCH_MOTION_H

#include <stdint.h>

#define SWITCH_MOTION_LEN 36  // bytes 13..48 of report 0x30

// Argument of subcommand 0x40. All values from 2 up ask for a quaternion.
#define SWITCH_MOTION_OFF        0
#define SWITCH_MOTION_PLAIN      1
#define SWITCH_MOTION_QUATERNION 2

typedef struct {
    float accel[3];        // g
    float gyro[3];         // degrees per second
    float accel_sum[3];    // samples since the last report
    float gyro_sum[3];
    uint8_t samples;
    uint8_t stale_reports; // reports since the last sample
    float rotation[4];     // x, y, z, w
    uint32_t clock_us;     // time of the last sample, wraps with its 11-bit field
    uint32_t last_us;
    uint8_t gyro_sensitivity;   // argument of subcommand 0x41
    uint8_t accel_sensitivity;
} switch_motion_t;

void switch_motion_reset(switch_motion_t* m);

// Subcommand 0x41. Gyro: 0..3 = 250, 500, 1000, 2000 deg/s.
// Accelerometer: 0..3 = 8, 4, 2, 16 g.
void switch_motion_set_sensitivity(switch_motion_t* m, uint8_t gyro, uint8_t accel);

// One sensor sample in the DualShock 4 frame, as SDL reports it: X to the right,
// Y up, Z towards the player. Ranges are full scale: milli-g and degrees per
// second, 0 = the DualShock 4 ones.
void switch_motion_add(switch_motion_t* m, const int16_t accel[3], const int16_t gyro[3],
                       uint16_t accel_range, uint16_t gyro_range, uint32_t now_us);

// The controller went away: no rotation from now on.
void switch_motion_stop(switch_motion_t* m);

// Turns an orientation (x, y, z, w) at this speed for this time, up to a few radians.
void switch_motion_rotate(float q[4], const float dps[3], uint32_t dt_us);

// Motion part of the next report. mode is the argument of subcommand 0x40.
void switch_motion_fill(switch_motion_t* m, uint8_t mode, uint8_t out[SWITCH_MOTION_LEN]);

#endif // SWITCH_MOTION_H
