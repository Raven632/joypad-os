// joycon2_descriptors.h - USB descriptors of a Joy-Con 2, the right one if nothing else is said
// SPDX-License-Identifier: Apache-2.0 AND MIT
//
// Descriptor values follow GP2040-CE (MIT), headers/drivers/switch2pro/Switch2ProDescriptors.h,
// Copyright (c) 2021 Jason Skuby (mytechtoybox.com), which a Switch 2 accepts.

#ifndef JOYCON2_DESCRIPTORS_H
#define JOYCON2_DESCRIPTORS_H

#include <stdint.h>

#define JOYCON2_ITF_HID     0
#define JOYCON2_ITF_VENDOR  1
#define JOYCON2_EP_BULK_OUT 0x02
#define JOYCON2_EP_BULK_IN  0x82

static const uint8_t joycon2_device_descriptor[18] = {
    0x12, 0x01,
    0x00, 0x02,        // USB 2.0
    0xEF, 0x02, 0x01,  // class: composite device with interface associations
    0x40,              // control packets of 64 bytes
    0x7E, 0x05,        // vendor 057E
    0x66, 0x20,        // product 2066
    0x00, 0x01,        // version 1.00
    0x01, 0x02, 0x03,  // strings: manufacturer, product, serial
    0x01,              // one configuration
};

static const uint8_t joycon2_device_qualifier[10] = {
    0x0A, 0x06, 0x00, 0x02, 0x00, 0x00, 0x00, 0x40, 0x01, 0x00,
};

#define JOYCON2_REPORT_ID_AT 24  // where the report descriptor names the ID of its own report
static const uint8_t joycon2_report_descriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x05,        // Usage (Gamepad)
    0xA1, 0x01,        // Collection (Application)

    0x85, 0x05,        //   Report ID (0x05): common to all controllers, not used here
    0x05, 0xFF,        //   Usage Page (0xFF)
    0x09, 0x01,        //   Usage (1)
    0x15, 0x00,        //   Logical Minimum (0)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x95, 0x3F,        //   Report Count (63)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    0x85, 0x08,        //   Report ID (0x08): right Joy-Con 2
    0x09, 0x01,        //   Usage (1)
    0x95, 0x02,        //   Report Count (2): counter, power
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x05, 0x09,        //   Usage Page (Button)
    0x19, 0x01,        //   Usage Minimum (1)
    0x29, 0x10,        //   Usage Maximum (16)
    0x25, 0x01,        //   Logical Maximum (1)
    0x95, 0x10,        //   Report Count (16)
    0x75, 0x01,        //   Report Size (1)
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x05, 0xFF,        //   Usage Page (0xFF)
    0x09, 0x01,        //   Usage (1)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)
    0x05, 0x01,        //   Usage Page (Generic Desktop)
    0x09, 0x01,        //   Usage (Pointer)
    0xA1, 0x00,        //   Collection (Physical)
    0x09, 0x30,        //     Usage (X)
    0x09, 0x31,        //     Usage (Y)
    0x26, 0xFF, 0x0F,  //     Logical Maximum (4095)
    0x95, 0x02,        //     Report Count (2)
    0x75, 0x0C,        //     Report Size (12)
    0x81, 0x02,        //     Input (Data,Var,Abs)
    0xC0,              //   End Collection
    0x05, 0xFF,        //   Usage Page (0xFF)
    0x09, 0x02,        //   Usage (2)
    0x26, 0xFF, 0x00,  //   Logical Maximum (255)
    0x95, 0x37,        //   Report Count (55): mouse, motion
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x02,        //   Input (Data,Var,Abs)

    0x85, 0x01,        //   Report ID (0x01): vibration
    0x09, 0x01,        //   Usage (1)
    0x95, 0x3F,        //   Report Count (63)
    0x91, 0x02,        //   Output (Data,Var,Abs)
    0xC0,              // End Collection
};

static const uint8_t joycon2_config_descriptor[] = {
    // Configuration: 80 bytes, 2 interfaces, string 4, self-powered, 500 mA
    0x09, 0x02, 0x50, 0x00, 0x02, 0x01, 0x04, 0xC0, 0xFA,
    // Association: interface 0, HID
    0x08, 0x0B, JOYCON2_ITF_HID, 0x01, 0x03, 0x00, 0x00, 0x00,
    0x09, 0x04, JOYCON2_ITF_HID, 0x00, 0x02, 0x03, 0x00, 0x00, 0x05,
    0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, sizeof(joycon2_report_descriptor), 0x00,
    0x07, 0x05, 0x81, 0x03, 0x40, 0x00, 0x04,
    0x07, 0x05, 0x01, 0x03, 0x40, 0x00, 0x04,
    // Association: interface 1, commands
    0x08, 0x0B, JOYCON2_ITF_VENDOR, 0x01, 0xFF, 0x00, 0x00, 0x00,
    0x09, 0x04, JOYCON2_ITF_VENDOR, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x06,
    0x07, 0x05, JOYCON2_EP_BULK_OUT, 0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, JOYCON2_EP_BULK_IN, 0x02, 0x40, 0x00, 0x00,
};

// String 0 is the list of languages, string 0xEE the signature "MSFT100" with vendor code 1.
static const uint16_t joycon2_languages[] = { 0x0409, 0x0402, 0x0801 };
static const char* const joycon2_strings[] = {
    "Nintendo", "Joy-Con 2 (R)", "00", "Config_0", "If_Hid", "Switch 2 Pro Controller",
};
#define JOYCON2_NAME_STRING 2
#define JOYCON2_NAME_LEFT   "Joy-Con 2 (L)"

// The left one has another product number and another report ID
static inline void joycon2_left_descriptors(uint8_t device[sizeof(joycon2_device_descriptor)],
                                            uint8_t report[sizeof(joycon2_report_descriptor)])
{
    for (unsigned i = 0; i < sizeof(joycon2_device_descriptor); i++) device[i] = joycon2_device_descriptor[i];
    device[10] = 0x67;
    for (unsigned i = 0; i < sizeof(joycon2_report_descriptor); i++) report[i] = joycon2_report_descriptor[i];
    report[JOYCON2_REPORT_ID_AT] = 0x07;
}

#endif // JOYCON2_DESCRIPTORS_H
