// switch_pose.h - how the controller is held, for the page with the settings
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_pose.c.
//
// The gyroscope tells every turn, also around the vertical, and gravity keeps the picture
// upright. The heading begins with 0: nothing in the controller knows where north is.
//
// Axes of the controller, right-handed: X to its right side, Y to its upper edge, Z out of
// its face. Axes of the room: Z up, X and Y those of the controller when it lay flat at first.

#ifndef SWITCH_POSE_H
#define SWITCH_POSE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float    q[4];      // x, y, z, w: turns the axes of the controller into those of the room
    bool     known;
    uint32_t last_us;
} switch_pose_t;

// One sensor sample. Ranges are full scale: milli-g and degrees per second, 0 = those of a
// DualShock 4. All zero is a fine start, and with known = false it starts again.
void switch_pose_add(switch_pose_t* p, const int16_t accel[3], const int16_t gyro[3],
                     uint16_t accel_range, uint16_t gyro_range, uint32_t now_us);

#endif // SWITCH_POSE_H
