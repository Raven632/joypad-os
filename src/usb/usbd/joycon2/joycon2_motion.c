// joycon2_motion.c - Joy-Con 2 motion data (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "joycon2_motion.h"
#include "../switch_pro/switch_motion.h"
#include <math.h>
#include <string.h>

// Without new samples for this long the radio link is down, and repeating the last
// turn would spin the camera.
#define SILENT_TICKS (100000 / JOYCON2_MOTION_TICK_US)

#define ACCEL_PER_G 268435456.0f  // 2^28: 32 bits are 8 g
#define ACCEL_MOST  7.99f
#define PART_MAX    0x1FFFFFFu    // 25 bits

void joycon2_motion_reset(joycon2_motion_t* m)
{
    memset(m, 0, sizeof(*m));
    m->rotation[3] = 1.0f;
    m->accel[2] = 1.0f;  // lies flat until somebody knows better
}

void joycon2_motion_add(joycon2_motion_t* m, const int16_t accel[3], const int16_t gyro[3],
                        uint16_t accel_range, uint16_t gyro_range)
{
    // DualShock 4 axis and sign for each of ours
    static const struct { uint8_t axis; int8_t sign; } from[3] = { { 0, 1 }, { 2, -1 }, { 1, 1 } };
    float g = (float)(accel_range ? accel_range : 4000) / (1000.0f * 32768.0f);
    float dps = (float)(gyro_range ? gyro_range : 2000) / 32768.0f;

    if (m->samples == UINT8_MAX) m->samples = 0;  // nobody reads the reports
    for (int i = 0; i < 3; i++) {
        m->accel_sum[i] = (m->samples ? m->accel_sum[i] : 0) + (float)accel[from[i].axis] * from[i].sign * g;
        m->gyro_sum[i] = (m->samples ? m->gyro_sum[i] : 0) + (float)gyro[from[i].axis] * from[i].sign * dps;
    }
    m->samples++;
}

void joycon2_motion_hold(joycon2_motion_t* m)
{
    // The last value may come from a movement, but something that lies still has exactly 1 g
    float length = sqrtf(m->accel[0] * m->accel[0] + m->accel[1] * m->accel[1] + m->accel[2] * m->accel[2]);
    for (int i = 0; i < 3; i++) {
        m->accel[i] = length > 0.1f ? m->accel[i] / length : i == 2;
        m->gyro[i] = 0;
    }
    m->samples = 0;
}

// The largest of the four parts is left out and counts as 1, the others follow it in
// the order w, x, y, z, w, ... and are given in proportion to it.
static void pack_rotation(const float q[4], uint8_t* out)
{
    const float parts[4] = { q[3], q[0], q[1], q[2] };
    unsigned largest = 0;
    for (unsigned i = 1; i < 4; i++) {
        if (parts[i] * parts[i] > parts[largest] * parts[largest]) largest = i;
    }
    uint32_t v[3];
    for (unsigned i = 0; i < 3; i++) {
        float ratio = parts[(largest + 1 + i) & 3] / parts[largest];  // the largest one is positive then
        int32_t offset = (int32_t)(ratio * 16777216.0f + (ratio < 0 ? -0.5f : 0.5f));
        v[i] = (uint32_t)(offset + 0x1000000);  // 0x1000000 is 0
        if (v[i] > PART_MAX) v[i] = PART_MAX;
    }
    // Bits 0, 9, 40 and 71
    out[0] = (uint8_t)largest;
    out[1] = (uint8_t)(v[0] << 1);
    out[2] = (uint8_t)(v[0] >> 7);
    out[3] = (uint8_t)(v[0] >> 15);
    out[4] = (uint8_t)(v[0] >> 23);
    out[5] = (uint8_t)v[1];
    out[6] = (uint8_t)(v[1] >> 8);
    out[7] = (uint8_t)(v[1] >> 16);
    out[8] = (uint8_t)(v[1] >> 24 | v[2] << 7);
    out[9] = (uint8_t)(v[2] >> 1);
    out[10] = (uint8_t)(v[2] >> 9);
    out[11] = (uint8_t)(v[2] >> 17);
}

void joycon2_motion_fill(joycon2_motion_t* m, uint32_t ticks, bool as_mouse, uint8_t out[JOYCON2_MOTION_LEN])
{
    // From a real right Joy-Con 2 that lies on its side as a mouse
    static const float accel_of_mouse[3] = { 0.984f, -0.0875f, -0.041f };

    // The controller measures at its own pace: the average keeps every movement, and the
    // turn is taken from the time that is reported, so that both always fit together.
    if (m->samples) {
        for (int i = 0; i < 3; i++) {
            m->accel[i] = m->accel_sum[i] / m->samples;
            m->gyro[i] = m->gyro_sum[i] / m->samples;
        }
        m->samples = 0;
        m->silent_ticks = 0;
    } else if (m->silent_ticks < SILENT_TICKS) {
        m->silent_ticks = (uint16_t)(m->silent_ticks + ticks);
    } else {
        for (int i = 0; i < 3; i++) m->gyro[i] = 0;
    }
    if (!as_mouse) switch_motion_rotate(m->rotation, m->gyro, ticks * JOYCON2_MOTION_TICK_US);

    pack_rotation(m->rotation, out);
    for (int i = 0; i < 3; i++) {
        float g = as_mouse ? accel_of_mouse[i] : m->accel[i];
        if (g > ACCEL_MOST) g = ACCEL_MOST;
        if (g < -ACCEL_MOST) g = -ACCEL_MOST;
        uint32_t v = (uint32_t)(int32_t)(g * ACCEL_PER_G);
        for (int k = 0; k < 4; k++) out[12 + 4 * i + k] = (uint8_t)(v >> (8 * k));
    }
    out[24] = 0xE0;  // the temperature of a real one: 33 degrees
    out[25] = 0x03;
}
