// switch_motion.c - Switch Pro Controller motion data (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_motion.h"
#include <string.h>

// Units in the reported calibration (flash 0x6020): 16384 is 4 g, 13371 is 936 deg/s.
#define ACCEL_PER_G  (16384.0f / 4.0f)
#define GYRO_PER_DPS (13371.0f / 936.0f)

#define DEFAULT_GYRO_SENSITIVITY  3  // 2000 deg/s
#define DEFAULT_ACCEL_SENSITIVITY 0  // 8 g

// Reports come every 8 ms. Without new samples for this many the radio link is
// down, and repeating the last turn would spin the camera.
#define STALE_REPORTS 12

// A longer pause between samples is a lost link, not a slow rotation.
#define MAX_GAP_US 50000

#define TIMESTAMP_UNIT_US 1250
#define TIMESTAMP_COUNT   2048  // 11 bits
#define CLOCK_PERIOD_US   (TIMESTAMP_UNIT_US * TIMESTAMP_COUNT)

#define RADIANS_PER_DEGREE 0.017453293f

void switch_motion_reset(switch_motion_t* m)
{
    memset(m, 0, sizeof(*m));
    m->rotation[3] = 1.0f;
    m->gyro_sensitivity = DEFAULT_GYRO_SENSITIVITY;
    m->accel_sensitivity = DEFAULT_ACCEL_SENSITIVITY;
}

void switch_motion_set_sensitivity(switch_motion_t* m, uint8_t gyro, uint8_t accel)
{
    m->gyro_sensitivity = gyro & 3;
    m->accel_sensitivity = accel & 3;
}

// Turn the orientation by one gyro sample. The rotation is measured in the
// controller's own axes, so it goes on the right side of the product.
static void rotate(float q[4], const float dps[3], uint32_t dt_us)
{
    float a[3], angle2 = 0;
    for (int i = 0; i < 3; i++) {
        a[i] = dps[i] * RADIANS_PER_DEGREE * (float)dt_us * 1e-6f;
        angle2 += a[i] * a[i];
    }
    // Taylor series of sin(angle / 2) / angle and cos(angle / 2)
    float s = 0.5f - angle2 / 48.0f + angle2 * angle2 / 3840.0f;
    float w = 1.0f - angle2 / 8.0f + angle2 * angle2 / 384.0f;
    float x = a[0] * s, y = a[1] * s, z = a[2] * s;

    float r[4] = {
        q[3] * x + q[0] * w + q[1] * z - q[2] * y,
        q[3] * y - q[0] * z + q[1] * w + q[2] * x,
        q[3] * z + q[0] * y - q[1] * x + q[2] * w,
        q[3] * w - q[0] * x - q[1] * y - q[2] * z,
    };
    // The length stays close to 1, so one step of Newton's method replaces 1/sqrt.
    float fix = (3.0f - (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3])) * 0.5f;
    for (int i = 0; i < 4; i++) q[i] = r[i] * fix;
}

void switch_motion_add(switch_motion_t* m, const int16_t accel[3], const int16_t gyro[3],
                       uint16_t accel_range, uint16_t gyro_range, uint32_t now_us)
{
    // DualShock 4 axis and sign for each Switch axis
    static const struct { uint8_t axis; int8_t sign; } from[3] = { { 2, -1 }, { 0, -1 }, { 1, 1 } };
    float g = (float)(accel_range ? accel_range : 4000) / (1000.0f * 32768.0f);
    float dps = (float)(gyro_range ? gyro_range : 2000) / 32768.0f;

    if (m->samples == UINT8_MAX) m->samples = 0;  // nobody reads the reports
    float now_gyro[3];
    for (int i = 0; i < 3; i++) {
        now_gyro[i] = (float)gyro[from[i].axis] * from[i].sign * dps;
        float now_accel = (float)accel[from[i].axis] * from[i].sign * g;
        m->gyro_sum[i] = (m->samples ? m->gyro_sum[i] : 0) + now_gyro[i];
        m->accel_sum[i] = (m->samples ? m->accel_sum[i] : 0) + now_accel;
    }
    m->samples++;

    uint32_t gap = now_us - m->last_us;
    m->last_us = now_us;
    m->clock_us = (m->clock_us + gap % CLOCK_PERIOD_US) % CLOCK_PERIOD_US;
    if (gap <= MAX_GAP_US) rotate(m->rotation, now_gyro, gap);
}

void switch_motion_stop(switch_motion_t* m)
{
    m->samples = 0;
    for (int i = 0; i < 3; i++) m->gyro[i] = 0;
}

static void put_s16(uint8_t* p, float value)
{
    value += value < 0 ? -0.5f : 0.5f;
    int32_t v = value >= 32767.0f ? 32767 : value <= -32768.0f ? -32768 : (int32_t)value;
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)((uint32_t)v >> 8);
}

// Lowest bits first, across byte borders.
static unsigned put_bits(uint8_t* bytes, unsigned position, uint32_t value, unsigned width)
{
    for (unsigned i = 0; i < width; i++, position++) {
        if (value >> i & 1) bytes[position / 8] |= (uint8_t)(1u << (position % 8));
    }
    return position;
}

// 144 bits that fill the three gyroscope places of the plain format.
static void pack_rotation(const switch_motion_t* m, uint8_t bits[18])
{
    const float* q = m->rotation;
    unsigned largest = 0;
    for (unsigned i = 1; i < 4; i++) {
        if (q[i] * q[i] > q[largest] * q[largest]) largest = i;
    }

    memset(bits, 0, 18);
    unsigned at = put_bits(bits, 0, 2, 2);  // layout 2: full precision for the newest sample
    at = put_bits(bits, at, largest, 2);
    // The host restores the largest component as a positive number.
    float scale = q[largest] < 0 ? -1048576.0f : 1048576.0f;  // 20 bits after the point
    for (unsigned i = 1; i < 4; i++) {
        at = put_bits(bits, at, (uint32_t)(int32_t)(q[(largest + i) & 3] * scale), 21);
    }
    at += 3 * 13 + 3 * 7;  // differences from the two older samples: none
    at = put_bits(bits, at, m->clock_us / TIMESTAMP_UNIT_US, 11);
    put_bits(bits, at, 3, 6);  // number of samples
}

void switch_motion_fill(switch_motion_t* m, uint8_t mode, uint8_t out[SWITCH_MOTION_LEN])
{
    static const float gyro_scale[4] = { 8.0f, 4.0f, 2.0f, 1.0f };
    static const float accel_scale[4] = { 1.0f, 2.0f, 4.0f, 0.5f };

    // The controller measures more often than we report: send the average, so
    // that no movement is lost.
    if (m->samples) {
        for (int i = 0; i < 3; i++) {
            m->accel[i] = m->accel_sum[i] / m->samples;
            m->gyro[i] = m->gyro_sum[i] / m->samples;
        }
        m->samples = 0;
        m->stale_reports = 0;
    } else if (m->stale_reports < STALE_REPORTS) {
        m->stale_reports++;
    } else {
        switch_motion_stop(m);
    }

    memset(out, 0, SWITCH_MOTION_LEN);
    if (mode == SWITCH_MOTION_OFF) return;

    uint8_t rotation[18];
    if (mode >= SWITCH_MOTION_QUATERNION) pack_rotation(m, rotation);

    // Three equal samples: hosts disagree on which of them is the oldest.
    for (int sample = 0; sample < 3; sample++) {
        uint8_t* p = &out[12 * sample];
        for (int i = 0; i < 3; i++) {
            put_s16(&p[2 * i], m->accel[i] * ACCEL_PER_G * accel_scale[m->accel_sensitivity]);
            put_s16(&p[6 + 2 * i], m->gyro[i] * GYRO_PER_DPS * gyro_scale[m->gyro_sensitivity]);
        }
        if (mode >= SWITCH_MOTION_QUATERNION) memcpy(&p[6], &rotation[6 * sample], 6);
    }
}
