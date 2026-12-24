// hub_sie_model.h - a model of the USB controller of an RP2350 for test_hub.c
// SPDX-License-Identifier: Apache-2.0

#ifndef HUB_SIE_MODEL_H
#define HUB_SIE_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#define HUB_RAM(name) name
#define HUB_INLINE    static inline
#define HUB_CYCLES_PER_LEVEL 20

// The values of the SDK
#define USB_BUF_CTRL_FULL      0x00008000u
#define USB_BUF_CTRL_LAST      0x00004000u
#define USB_BUF_CTRL_DATA0_PID 0x00000000u
#define USB_BUF_CTRL_DATA1_PID 0x00002000u
#define USB_BUF_CTRL_SEL       0x00001000u
#define USB_BUF_CTRL_STALL     0x00000800u
#define USB_BUF_CTRL_AVAIL     0x00000400u
#define USB_BUF_CTRL_LEN_MASK  0x000003FFu
#define EP_CTRL_ENABLE_BITS          (1u << 31)
#define EP_CTRL_INTERRUPT_PER_BUFFER (1u << 29)
#define EP_CTRL_BUFFER_TYPE_LSB      26u
#define USB_INTS_BUFF_STATUS_BITS          0x00000010u
#define USB_INTS_BUS_RESET_BITS            0x00001000u
#define USB_INTS_DEV_SUSPEND_BITS          0x00004000u
#define USB_INTS_DEV_RESUME_FROM_HOST_BITS 0x00008000u
#define USB_INTS_SETUP_REQ_BITS            0x00010000u
#define USB_SIE_STATUS_SETUP_REC_BITS 0x00020000u
#define USB_SIE_STATUS_BUS_RESET_BITS 0x00080000u
#define USB_SIE_STATUS_SUSPENDED_BITS 0x00000010u
#define USB_SIE_STATUS_RESUME_BITS    0x00000800u

static uint32_t model_memory[1024], model_done, model_status, model_address;
static bool model_may_stall;

// Time passes, sometimes slowly and sometimes fast
HUB_INLINE uint32_t hw_cycles(void)
{
    static uint32_t time, random;
    random = random * 1103515245u + 12345u;
    return time += (random >> 16) % 150;
}
HUB_INLINE void hw_barrier(void) {}
HUB_INLINE void hw_settle(void) {}
HUB_INLINE uint32_t hw_pending(void)
{
    return (model_done ? USB_INTS_BUFF_STATUS_BITS : 0) |
           (model_status & USB_SIE_STATUS_SETUP_REC_BITS ? USB_INTS_SETUP_REQ_BITS : 0) |
           (model_status & USB_SIE_STATUS_BUS_RESET_BITS ? USB_INTS_BUS_RESET_BITS : 0) |
           (model_status & USB_SIE_STATUS_SUSPENDED_BITS ? USB_INTS_DEV_SUSPEND_BITS : 0) |
           (model_status & USB_SIE_STATUS_RESUME_BITS ? USB_INTS_DEV_RESUME_FROM_HOST_BITS : 0);
}
HUB_INLINE uint32_t hw_buffers_done(void) { return model_done; }
HUB_INLINE void hw_clear_buffers_done(uint32_t bits) { model_done &= ~bits; }
HUB_INLINE void hw_clear_status(uint32_t bits) { model_status &= ~bits; }
// The real one takes the first data of EP0 early: later changes of them are not seen
static uint32_t model_first[2];
static bool model_has_first;
HUB_INLINE void hw_set_address(uint32_t address)
{
    model_address = address;
    model_has_first = model_memory[0x20] & USB_BUF_CTRL_AVAIL;
    model_first[0] = model_memory[0x40];
    model_first[1] = model_memory[0x41];
}
HUB_INLINE void hw_allow_stall(void) { model_may_stall = true; }
HUB_INLINE volatile uint32_t* hw_memory(void) { return model_memory; }

#endif // HUB_SIE_MODEL_H
