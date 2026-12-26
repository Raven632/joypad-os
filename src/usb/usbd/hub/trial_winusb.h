// trial_winusb.h - lets a program on a PC use the command pipe of a half
// SPDX-License-Identifier: Apache-2.0
//
// Only for builds with CONFIG_JOYCON2_PAIR_TRIAL. A console asks for replies all the time, which
// a PC never does: Windows has no driver for that interface. With the two descriptors of
// Microsoft's "OS 1.0 Descriptors Specification" it takes its own WinUSB for it. The string 0xEE
// that announces them is the one of the real controller.

#ifndef TRIAL_WINUSB_H
#define TRIAL_WINUSB_H

#include <stdint.h>
#include <string.h>

#define TRIAL_WINUSB_REQUEST 0x01  // the number at the end of string 0xEE
#define TRIAL_WINUSB_MOST    146
#define TRIAL_WINUSB_NAME    "DeviceInterfaceGUIDs"
#define TRIAL_WINUSB_GUID    "{6B8E1D52-3C0A-4F7E-9A41-0D2C5E7B9F13}"  // made up for this

static inline uint16_t trial_winusb_text(uint8_t* out, const char* text, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {  // with the zero at its end
        out[2 * i] = (uint8_t)text[i];
        out[2 * i + 1] = 0;
    }
    return (uint16_t)(2 * size);
}

// index = the wIndex of the request. Returns the length, 0 = no such descriptor
static inline uint16_t trial_winusb(uint16_t index, uint8_t interface, uint8_t out[TRIAL_WINUSB_MOST])
{
    if (index == 4) {  // which driver
        static const uint8_t head[16] = { 40, 0, 0, 0, 0x00, 0x01, 4, 0, 1 };
        memset(out, 0, 40);
        memcpy(out, head, sizeof(head));
        out[16] = interface;
        out[17] = 1;
        memcpy(&out[18], "WINUSB", 6);
        return 40;
    }
    if (index != 5) return 0;  // the name a program finds it by
    uint16_t at = 10 + 4 + 4;
    memset(out, 0, TRIAL_WINUSB_MOST);
    out[at] = 2 * sizeof(TRIAL_WINUSB_NAME);
    at = (uint16_t)(at + 2);
    at = (uint16_t)(at + trial_winusb_text(&out[at], TRIAL_WINUSB_NAME, sizeof(TRIAL_WINUSB_NAME)));
    uint16_t size_at = at;
    at = (uint16_t)(at + 4);
    uint16_t size = trial_winusb_text(&out[at], TRIAL_WINUSB_GUID, sizeof(TRIAL_WINUSB_GUID));
    size = (uint16_t)(size + 2);  // a list ends with an empty text
    out[size_at] = (uint8_t)size;
    at = (uint16_t)(at + size);
    out[0] = (uint8_t)at;         // all of it
    out[5] = 0x01;                // version 1.00
    out[6] = 5;
    out[8] = 1;                   // one property
    out[10] = (uint8_t)(at - 10);
    out[14] = 7;                  // a list of texts
    return at;
}

#endif // TRIAL_WINUSB_H
