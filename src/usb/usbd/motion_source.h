// motion_source.h - which controller the motion data of an event came from
// SPDX-License-Identifier: Apache-2.0
//
// Drivers pass motion data on in the axes of their own controller. Output modes
// that care about the axes have to know whose they are.

#ifndef MOTION_SOURCE_H
#define MOTION_SOURCE_H

#include <stdbool.h>
#include <stdint.h>

#if (defined(CONFIG_USB_HOST) || defined(CONFIG_USB)) && !defined(DISABLE_USB_HOST)
#include "usb/usbh/hid/hid_registry.h"
extern int hid_get_ctrl_type(uint8_t dev_addr, uint8_t instance);
#endif
#ifdef ENABLE_BTSTACK
#include "bt/bthid/bthid.h"
#endif

// True when the source input is a Steam Controller 2 (USB or BLE). The SC2 reports
// its IMU in the Triton device frame, which needs an SC2-specific remap to the DS4
// (SDL) frame; other inputs (DS4/DualSense) are already in-frame.
static inline bool motion_source_is_sc2(uint8_t dev_addr, int8_t instance)
{
#if (defined(CONFIG_USB_HOST) || defined(CONFIG_USB)) && !defined(DISABLE_USB_HOST)
    if (hid_get_ctrl_type(dev_addr, (uint8_t)instance) == CONTROLLER_STEAM_2) return true;
#else
    (void)instance;
#endif
#ifdef ENABLE_BTSTACK
    bthid_device_t* d = bthid_get_device(dev_addr);
    if (d && d->vendor_id == 0x28DE) return true;
#endif
    (void)dev_addr;
    return false;
}

// Triton device frame -> DS4 (SDL) frame, for accelerometer and gyroscope alike:
// x = x, y = z, z = -y. Ref: SDL_hidapi_steam_triton.c.
static inline void motion_sc2_to_ds4_frame(int16_t v[3])
{
    int16_t y = v[1];
    v[1] = v[2];
    v[2] = (int16_t)(y == INT16_MIN ? INT16_MAX : -y);
}

#endif // MOTION_SOURCE_H
