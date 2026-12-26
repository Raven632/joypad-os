// switch_pose.c - how the controller is held (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_pose.h"
#include "switch_motion.h"
#include <math.h>

#define MAX_GAP_US   50000  // a longer pause between samples is a lost link
#define STILL_G      0.1f   // so close to 1 g the acceleration is gravity alone
#define UPRIGHT_US   2e6f   // gravity takes away most of an error in this time
#define DEGREES      57.29578f

// Turns the pose so far that its "up" comes nearer to the measured one: share 1 = all the way
static void upright(float q[4], const float up[3], float share)
{
    // Where up is now, seen from the controller
    const float is[3] = {
        2 * (q[0] * q[2] - q[3] * q[1]),
        2 * (q[1] * q[2] + q[3] * q[0]),
        1 - 2 * (q[0] * q[0] + q[1] * q[1]),
    };
    float axis[3] = { up[1] * is[2] - up[2] * is[1], up[2] * is[0] - up[0] * is[2], up[0] * is[1] - up[1] * is[0] };
    float sine = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    float cosine = up[0] * is[0] + up[1] * is[1] + up[2] * is[2];
    float angle = atan2f(sine, cosine);
    if (sine < 1e-4f) {
        if (cosine > 0) return;
        bool on_side = fabsf(is[0]) > 0.99f;  // exactly upside down: any axis across will do
        axis[0] = 0;
        axis[1] = on_side ? 1 : is[2];
        axis[2] = on_side ? 0 : -is[1];
        sine = sqrtf(axis[1] * axis[1] + axis[2] * axis[2]);
    }
    float turn = angle * DEGREES * share / sine;
    for (int i = 0; i < 3; i++) axis[i] *= turn;
    switch_motion_rotate(q, axis, 1000000);
}

void switch_pose_add(switch_pose_t* p, const int16_t accel[3], const int16_t gyro[3],
                     uint16_t accel_range, uint16_t gyro_range, uint32_t now_us)
{
    float g = (float)(accel_range ? accel_range : 4000) / (1000.0f * 32768.0f);
    float dps = (float)(gyro_range ? gyro_range : 2000) / 32768.0f;
    float up[3], turn[3];
    for (int i = 0; i < 3; i++) {
        up[i] = (float)accel[i] * g;
        turn[i] = (float)gyro[i] * dps;
    }
    float size = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    bool gravity = fabsf(size - 1) < STILL_G;
    uint32_t gap = now_us - p->last_us;
    p->last_us = now_us;

    bool lost = !p->known || gap > MAX_GAP_US;
    if (!p->known) {
        if (!gravity) return;  // begins with a quiet moment
        p->q[0] = p->q[1] = p->q[2] = 0;
        p->q[3] = 1;
        p->known = true;
    } else if (!lost) {
        switch_motion_rotate(p->q, turn, gap);
    }
    if (!gravity) return;
    for (int i = 0; i < 3; i++) up[i] /= size;
    upright(p->q, up, lost ? 1 : (float)gap / UPRIGHT_US);
}
