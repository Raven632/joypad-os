// switch_center.h - puts the gyroscope straight
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_switch_center.c.
//
// Who has sat down in another way since a game began to use the gyroscope wants to go on from
// there. The host cannot be told to begin anew, it only adds up what the sensors say. So for a
// moment they say something else than the truth, and all of it fits together:
//
//  - A short press: the controller seems to turn back to its center by itself, in a fraction of a
//    second. However it is held then, that is the center for the host.
//  - A longer one: it seems to lie still until the button is let go. Whoever aims at the middle of
//    the picture, holds the button, sits down and lets go goes on from the middle. That is the
//    center from then on.
//
// The center is a controller that is held as usual, until somebody chooses another one. Before the
// first press every sample goes through as it is.

#ifndef SWITCH_CENTER_H
#define SWITCH_CENTER_H

#include "switch_pose.h"

typedef enum { SWITCH_CENTER_FOLLOWS, SWITCH_CENTER_HELD, SWITCH_CENTER_RETURNS } switch_center_state_t;

typedef struct {
    switch_pose_t real;       // how the controller is held
    float    shown[4];        // what the host is told: world * real * grip, all as x, y, z, w
    float    world[4], grip[4];
    float    center[4];
    float    picture[4];      // what the page draws: view * real
    float    view[4];
    float    picture_center[4];
    bool     used;            // else nothing is changed
    bool     asked;
    switch_center_state_t state;
    uint32_t since_us;        // of the press
} switch_center_t;

// The controller has gone, the next one begins anew. All zero is a fine start as well.
void switch_center_forget(switch_center_t* c);

// From the page with the settings: as a short press, and the center is the usual one again
void switch_center_ask(switch_center_t* c);

// Every sensor sample on its way to the host, in the DualShock 4 frame as SDL reports it: X to the
// right, Y up, Z towards the player. Ranges are full scale, 0 = the DualShock 4 ones.
void switch_center_apply(switch_center_t* c, int16_t accel[3], int16_t gyro[3],
                         uint16_t accel_range, uint16_t gyro_range, uint32_t now_us, bool pressed);

// How it is held, for a picture of it, in the axes of switch_pose.h. All zero: not known. The picture
// waits and returns as the host is told, but in between it turns exactly as the hands do. What the
// host is told cannot do that: when the controller lies flat and passes for
// tilted by 40 degrees, the grips would point 40 degrees to the side once it stands on its edge.
void switch_center_pose(const switch_center_t* c, float pose[4]);

#endif // SWITCH_CENTER_H
