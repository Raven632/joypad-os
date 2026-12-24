// switch_pad_camera.c - turn the camera with a trackpad (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pad_camera.h"

// Chosen by hand, to be tuned on a console. The pad is 65536 units wide.
#define FULL_SPEED       200.0f  // units per ms that tilt the stick all the way: 3 widths a second
#define MIN_TILT          23.0f  // of 127: above the 10 % dead zone we report, plus some for the game
#define MAX_TILT         127.0f
#define STILL_SPEED        1.5f
#define SMOOTHING_MS      12.0f
#define START_DISTANCE   800.0f  // a finger that only presses or trembles stays within this
#define REST_DISTANCE    300.0f  // and one that moves leaves this within REST_US
#define REST_US        80000
#define JUMP_DISTANCE  16384.0f  // nobody is that fast: lifted and put down again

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

static void rest_here(switch_pad_camera_t* p, uint16_t x, uint16_t y, uint32_t now_us)
{
    p->x = p->rest_x = x;
    p->y = p->rest_y = y;
    p->rest_us = now_us;
}

static void stand_still(switch_pad_camera_t* p)
{
    p->moving = false;
    p->moved_x = p->moved_y = 0;
    p->speed_x = p->speed_y = 0;
}

void switch_pad_camera_touch(switch_pad_camera_t* p, bool touching, uint16_t x, uint16_t y,
                             uint32_t now_us)
{
    bool landed = touching && (!p->touching || length(x - p->x, y - p->y) > JUMP_DISTANCE);
    p->touching = touching;
    if (!touching || landed) {
        stand_still(p);
        rest_here(p, x, y, now_us);
        return;
    }

    if (length(x - p->rest_x, y - p->rest_y) >= (p->moving ? REST_DISTANCE : START_DISTANCE)) {
        if (p->moving) {
            p->moved_x += x - p->x;
            p->moved_y += y - p->y;
        }
        p->moving = true;
        rest_here(p, x, y, now_us);
        return;
    }
    if (p->moving) {
        p->moved_x += x - p->x;
        p->moved_y += y - p->y;
        if (now_us - p->rest_us > REST_US) {
            stand_still(p);
            rest_here(p, x, y, now_us);
        }
    }
    p->x = x;
    p->y = y;
}

void switch_pad_camera_apply(switch_pad_camera_t* p, uint32_t now_us, uint8_t* stick_x, uint8_t* stick_y)
{
    float ms = (float)(now_us - p->read_us) / 1000.0f;
    p->read_us = now_us;
    if (ms > 32.0f) ms = 32.0f;
    if (ms < 1.0f) ms = 1.0f;

    float share = ms / (ms + SMOOTHING_MS);
    p->speed_x += ((float)p->moved_x / ms - p->speed_x) * share;
    p->speed_y += ((float)p->moved_y / ms - p->speed_y) * share;
    p->moved_x = p->moved_y = 0;

    float speed = length(p->speed_x, p->speed_y);
    if (!p->moving || speed < STILL_SPEED) return;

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
