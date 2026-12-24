// switch_pad_camera.h - turn the camera with a trackpad, like with a mouse
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_pad_camera.c.
//
// Few console games accept a mouse, but nearly all turn the camera with the right
// stick. So the speed of the finger becomes the tilt of that stick: it turns while
// the finger moves and stops when the finger rests or leaves the pad.

#ifndef SWITCH_PAD_CAMERA_H
#define SWITCH_PAD_CAMERA_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     touching;
    bool     moving;
    uint16_t x, y;              // the finger, 0..65535 per axis, 0 = left / top
    int32_t  moved_x, moved_y;  // since the last report
    float    landed_ms;         // time since the finger came down
    float    calm_x, calm_y;    // speed over a longer time: does the finger really move?
    float    speed_x, speed_y;  // speed for the tilt, pad units per millisecond
    uint32_t read_us;
} switch_pad_camera_t;

// Every input event: where the finger is now.
void switch_pad_camera_touch(switch_pad_camera_t* p, bool touching, uint16_t x, uint16_t y);

// Once per report to the host. Replaces the stick (128 = center, Y grows downwards)
// if the pad asks for a stronger tilt, so the real stick always keeps working.
void switch_pad_camera_apply(switch_pad_camera_t* p, uint32_t now_us, uint8_t* stick_x, uint8_t* stick_y);

#endif // SWITCH_PAD_CAMERA_H
