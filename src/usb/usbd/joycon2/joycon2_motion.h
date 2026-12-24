// joycon2_motion.h - motion data in the format of a Joy-Con 2 over USB
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_joycon2_motion.c.
//
// Axes of one half held upright, right-handed: X points to the right, Y to the
// triggers, Z up out of the buttons. A report carries the acceleration and, in place
// of the speed of turning, the position as a quaternion: how far the controller has
// turned since the start. It begins with no turn at all, whatever the way it is held.
//
// Sources for the format facts:
//  - SDL src/joystick/hidapi/SDL_hidapi_switch2.c (zlib): layout, units, axes.
//  - Recordings of a real Joy-Con 2 and Pro Controller 2 in pair-raught (AGPL-3.0, no
//    code used): turning the acceleration by the quaternion gives a steady "down" only
//    for the order w, x, y, z and SDL's scale.

#ifndef JOYCON2_MOTION_H
#define JOYCON2_MOTION_H

#include <stdbool.h>
#include <stdint.h>

#define JOYCON2_MOTION_LEN     26    // what follows the clock and the format
#define JOYCON2_MOTION_TICK_US 1250  // unit of the clock

typedef struct {
    float    rotation[4];   // x, y, z, w
    float    accel[3];      // g
    float    gyro[3];       // degrees per second
    float    accel_sum[3];  // samples since the last report
    float    gyro_sum[3];
    uint8_t  samples;
    uint16_t silent_ticks;  // since the last sample
} joycon2_motion_t;

void joycon2_motion_reset(joycon2_motion_t* m);

// One sensor sample in the DualShock 4 frame, as SDL reports it: X to the right,
// Y up, Z towards the player. Ranges are full scale: milli-g and degrees per
// second, 0 = the DualShock 4 ones.
void joycon2_motion_add(joycon2_motion_t* m, const int16_t accel[3], const int16_t gyro[3],
                        uint16_t accel_range, uint16_t gyro_range);

// The player has switched the gyroscope off: from now on, and until the next sample, the
// controller lies still in the position it has.
void joycon2_motion_hold(joycon2_motion_t* m);

// The data for the next report, which is that many ticks later than the last one. A
// mouse lies on its side and does not turn: the console leaves mouse mode otherwise.
// Afterwards the position goes on from where it was, without a jump.
void joycon2_motion_fill(joycon2_motion_t* m, uint32_t ticks, bool as_mouse, uint8_t out[JOYCON2_MOTION_LEN]);

#endif // JOYCON2_MOTION_H
