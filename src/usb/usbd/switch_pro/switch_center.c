// switch_center.c - puts the gyroscope straight (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_center.h"
#include "switch_motion.h"
#include <math.h>
#include <string.h>

// Chosen by hand, to be tuned on a console
#define SHORT_US    300000
#define RETURN_DPS  600.0f   // half a turn takes 0.3 s
#define USUAL { 0.34202014f, 0, 0, 0.93969262f }  // the upper edge 40 degrees up from a table

#define MAX_GAP_US  50000    // switch_motion.c does not turn over a longer one either
#define DEGREES     57.29578f

static const float usual[4] = USUAL;

static void times(const float a[4], const float b[4], float out[4])
{
    const float r[4] = {
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    };
    float size = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);
    for (int i = 0; i < 4; i++) out[i] = r[i] / size;
}

static void back(const float q[4], float out[4])
{
    for (int i = 0; i < 3; i++) out[i] = -q[i];
    out[3] = q[3];
}

// The vector as somebody sees it who has been turned by q
static void seen_from(const float q[4], const float v[3], float out[3])
{
    float x = -q[0], y = -q[1], z = -q[2], w = q[3];
    float t[3] = { 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0]) };
    const float r[3] = {
        v[0] + w * t[0] + y * t[2] - z * t[1],
        v[1] + w * t[1] + z * t[0] - x * t[2],
        v[2] + w * t[2] + x * t[1] - y * t[0],
    };
    memcpy(out, r, sizeof(r));
}

// Where the controller points to on a map: that of its right side, or of its upper edge while the
// right side points up or down
static float heading(const float q[4])
{
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float right = 1 - 2 * (y * y + z * z), away = 2 * (x * y + z * w);
    if (right * right + away * away > 0.1f) return atan2f(away, right);
    return atan2f(-2 * (x * y - z * w), 1 - 2 * (x * x + z * z));
}

// From now on the way the controller is held looks like what the host has been told last
static void go_on(switch_center_t* c)
{
    float half = (heading(c->shown) - heading(c->real.q)) / 2;
    const float world[4] = { 0, 0, sinf(half), cosf(half) };
    memcpy(c->world, world, sizeof(world));
    float held[4], shown_back[4];
    times(world, c->real.q, held);
    back(held, held);
    memcpy(shown_back, c->shown, sizeof(shown_back));
    times(held, shown_back, c->grip);
    back(c->real.q, held);
    times(c->picture, held, c->view);
    c->used = true;
    c->state = SWITCH_CENTER_FOLLOWS;
}

static int16_t whole(float v)
{
    return (int16_t)(v >= 32767 ? 32767 : v <= -32767 ? -32767 : v + (v < 0 ? -0.5f : 0.5f));
}

// The axes of switch_pose.h: X, the upper edge is -Z, out of the face is Y
static void put(int16_t out[3], const float v[3], float unit)
{
    out[0] = whole(v[0] * unit);
    out[1] = whole(v[2] * unit);
    out[2] = whole(-v[1] * unit);
}

// The next piece of the way to the center, in degrees per second. true: it has arrived
static bool turn_back(float now[4], const float center[4], uint32_t gap_us, float dps[3])
{
    float left[4], now_back[4];
    back(now, now_back);
    times(now_back, center, left);
    float sine = sqrtf(left[0] * left[0] + left[1] * left[1] + left[2] * left[2]);
    float angle = 2 * atan2f(sine, fabsf(left[3])) * DEGREES;
    float most = RETURN_DPS * (float)gap_us * 1e-6f;
    bool arrives = angle <= most;
    float speed = sine < 1e-6f || !gap_us ? 0 : (arrives ? angle * 1e6f / (float)gap_us : RETURN_DPS) / sine;
    if (left[3] < 0) speed = -speed;  // the shorter way
    for (int i = 0; i < 3; i++) dps[i] = left[i] * speed;
    if (arrives) memcpy(now, center, sizeof(left));
    else switch_motion_rotate(now, dps, gap_us);
    return arrives;
}

void switch_center_forget(switch_center_t* c)
{
    memset(c, 0, sizeof(*c));
}

void switch_center_ask(switch_center_t* c)
{
    c->asked = true;
}

void switch_center_apply(switch_center_t* c, int16_t accel[3], int16_t gyro[3],
                         uint16_t accel_range, uint16_t gyro_range, uint32_t now_us, bool pressed)
{
    static const float none[4] = { 0, 0, 0, 1 };
    bool first = !c->real.known;
    uint32_t gap = now_us - c->real.last_us;
    const int16_t a[3] = { accel[0], (int16_t)~accel[2], accel[1] };  // ~ is -v without an overflow, off by 1
    const int16_t g[3] = { gyro[0], (int16_t)~gyro[2], gyro[1] };
    switch_pose_add(&c->real, a, g, accel_range, gyro_range, now_us);
    if (!c->real.known) return;
    if (first) {
        memcpy(c->world, none, sizeof(none));
        memcpy(c->grip, none, sizeof(none));
        memcpy(c->view, none, sizeof(none));
        memcpy(c->center, usual, sizeof(usual));
        memcpy(c->picture_center, usual, sizeof(usual));
        gap = 0;
    }
    if (gap > MAX_GAP_US) gap = 0;

    if (c->state == SWITCH_CENTER_FOLLOWS) {
        times(c->world, c->real.q, c->shown);
        times(c->shown, c->grip, c->shown);
        times(c->view, c->real.q, c->picture);
    }
    if (c->asked) {
        c->asked = false;
        memcpy(c->center, usual, sizeof(usual));
        memcpy(c->picture_center, usual, sizeof(usual));
        c->state = SWITCH_CENTER_RETURNS;
    } else if (pressed && c->state != SWITCH_CENTER_HELD) {
        c->state = SWITCH_CENTER_HELD;
        c->since_us = now_us;
    } else if (!pressed && c->state == SWITCH_CENTER_HELD) {
        if (now_us - c->since_us < SHORT_US) {
            c->state = SWITCH_CENTER_RETURNS;
        } else {
            memcpy(c->center, c->shown, sizeof(c->center));
            memcpy(c->picture_center, c->picture, sizeof(c->picture_center));
            go_on(c);
        }
    }

    float per_g = 32768.0f * 1000.0f / (float)(accel_range ? accel_range : 4000);
    float per_dps = 32768.0f / (float)(gyro_range ? gyro_range : 2000);
    if (c->state != SWITCH_CENTER_FOLLOWS) {
        static const float up[3] = { 0, 0, 1 };
        float dps[3] = { 0 }, gravity[3];
        bool arrived = false;
        if (c->state == SWITCH_CENTER_RETURNS) {
            float of_picture[3];
            arrived = turn_back(c->picture, c->picture_center, gap, of_picture);
            arrived &= turn_back(c->shown, c->center, gap, dps);  // who is first waits for the other
        }
        seen_from(c->shown, up, gravity);
        put(accel, gravity, per_g);
        put(gyro, dps, per_dps);
        if (arrived) go_on(c);
        return;
    }
    if (!c->used) return;
    float v[3] = { a[0], a[1], a[2] };
    seen_from(c->grip, v, v);
    put(accel, v, 1);
    for (int i = 0; i < 3; i++) v[i] = g[i];
    seen_from(c->grip, v, v);
    put(gyro, v, 1);
}

void switch_center_pose(const switch_center_t* c, float pose[4])
{
    for (int i = 0; i < 4; i++) pose[i] = c->real.known ? c->picture[i] : 0;
}
