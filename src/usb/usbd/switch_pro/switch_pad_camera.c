// switch_pad_camera.c - turn the camera with a trackpad (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pad_camera.h"

// The pad is 65536 units wide, speeds are in units per ms.
#define FULL_SPEED     200.0f  // tilts the stick all the way: 3 widths a second
#define MIN_TILT        23.0f  // of 127: above the 10 % dead zone we report, plus some for the game
#define MAX_TILT       127.0f
#define JUMP_DISTANCE  16384.0f  // nobody is that fast: lifted and put down again

// A finger that rests still trembles. In a recording of a real one the speed over
// START_MS stayed below 2.1, and a slow movement was at 7. So the movement starts by
// that speed. It stops by the one below, which notices sooner that the finger rests.
#define START_MS       200.0f
#define START_SPEED      4.5f
#define STOP_SPEED       2.0f
// While the finger comes down it rolls: up to 1900 units in LANDING_MS. That needs a
// clearer movement and is forgotten afterwards.
#define LANDING_MS     150.0f
#define LANDING_SPEED   12.0f
// The tilt follows slow movement calmly and fast movement at once.
#define SLOW_MS         50.0f
#define SLOW_SPEED      10.0f
#define QUICK_MS        12.0f

// Not every chip we build for has a math library.
static float length(float x, float y)
{
    float square = x * x + y * y;
    if (square <= 0.0f) return 0.0f;
    float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    float root = ax > ay ? ax : ay;  // at most 30 % too small
    for (int i = 0; i < 4; i++) root = (root + square / root) * 0.5f;
    return root;
}

static void stand_still(switch_pad_camera_t* p)
{
    p->moving = false;
    p->moved_x = p->moved_y = 0;
    p->calm_x = p->calm_y = 0;
    p->speed_x = p->speed_y = 0;
}

void switch_pad_camera_touch(switch_pad_camera_t* p, bool touching, uint16_t x, uint16_t y)
{
    if (!touching || !p->touching || length(x - p->x, y - p->y) > JUMP_DISTANCE) {
        stand_still(p);
        p->landed_ms = 0;
    } else {
        p->moved_x += x - p->x;
        p->moved_y += y - p->y;
    }
    p->touching = touching;
    p->x = x;
    p->y = y;
}

void switch_pad_camera_apply(switch_pad_camera_t* p, uint32_t now_us, uint8_t* stick_x, uint8_t* stick_y)
{
    float ms = (float)(now_us - p->read_us) / 1000.0f;
    p->read_us = now_us;
    if (ms > 32.0f) ms = 32.0f;
    if (ms < 1.0f) ms = 1.0f;

    bool landing = p->landed_ms < LANDING_MS;
    if (landing) {
        p->landed_ms += ms;
        if (p->landed_ms >= LANDING_MS && !p->moving) stand_still(p);
    }

    float now_x = (float)p->moved_x / ms, now_y = (float)p->moved_y / ms;
    p->moved_x = p->moved_y = 0;

    float share = ms / (ms + START_MS);
    p->calm_x += (now_x - p->calm_x) * share;
    p->calm_y += (now_y - p->calm_y) * share;
    float speed = length(p->speed_x, p->speed_y);
    share = ms / (ms + QUICK_MS + SLOW_MS * SLOW_SPEED / (SLOW_SPEED + speed));
    p->speed_x += (now_x - p->speed_x) * share;
    p->speed_y += (now_y - p->speed_y) * share;
    speed = length(p->speed_x, p->speed_y);

    if (!p->moving) p->moving = length(p->calm_x, p->calm_y) > (landing ? LANDING_SPEED : START_SPEED);
    else if (speed < STOP_SPEED) stand_still(p);
    if (!p->moving || speed < STOP_SPEED) return;

    float part = speed < FULL_SPEED ? speed / FULL_SPEED : 1.0f;
    float scale = (MIN_TILT + (MAX_TILT - MIN_TILT) * part) / speed;
    float fx = p->speed_x * scale, fy = p->speed_y * scale;
    int32_t x = (int32_t)(fx + (fx < 0 ? -0.5f : 0.5f));
    int32_t y = (int32_t)(fy + (fy < 0 ? -0.5f : 0.5f));

    int32_t sx = *stick_x - 128, sy = *stick_y - 128;
    if (sx * sx + sy * sy >= x * x + y * y) return;
    *stick_x = (uint8_t)(128 + x);
    *stick_y = (uint8_t)(128 + y);
}
