// hub_sie_hw.h - the registers of the USB controller, as hub_sie.c needs them
// SPDX-License-Identifier: Apache-2.0
//
// The tests have their own version with a model of the controller: tests/hub_sie_model.h.

#ifndef HUB_SIE_HW_H
#define HUB_SIE_HW_H

#include "hub_sie.h"
#include "pico.h"
#include "hardware/clocks.h"
#include "hardware/resets.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/usb.h"
#include "hardware/structs/usb_dpram.h"
#include "hardware/sync.h"

// Core 1 must never fetch from the flash: core 0 switches it off to write settings and to
// read the BOOT button.
#define HUB_RAM(name)   __no_inline_not_in_flash_func(name)
#define HUB_INLINE      static __force_inline
#define HUB_CYCLES_PER_LEVEL 20
_Static_assert(HUB_CLOCK_KHZ == 12000 * HUB_CYCLES_PER_LEVEL, "full speed is 12 MHz");

#define HUB_LINE_LOW  0
#define HUB_LINE_IDLE SIO_GPIO_HI_IN_USB_DP_BITS
HUB_INLINE uint32_t hw_line(void) { return sio_hw->gpio_hi_in & (SIO_GPIO_HI_IN_USB_DP_BITS | SIO_GPIO_HI_IN_USB_DM_BITS); }
HUB_INLINE uint32_t hw_cycles(void) { return sio_hw->mtime; }
HUB_INLINE void hw_barrier(void) { __dmb(); }

// The raw flags: usb_hw->inte only says which of them end the waiting for a packet
#define HW_URGENT (USB_INTS_BUS_RESET_BITS | USB_INTS_DEV_SUSPEND_BITS | USB_INTS_DEV_RESUME_FROM_HOST_BITS)
#define HW_ALL    (HW_URGENT | USB_INTS_SETUP_REQ_BITS | USB_INTS_BUFF_STATUS_BITS)
HUB_INLINE uint32_t hw_pending(void) { return usb_hw->intr & HW_ALL; }
#ifdef CONFIG_JOYCON2_PAIR_TRACE
// What went wrong since the last look: the upper flags of sie_status, below them those of the OUT endpoints
HUB_INLINE uint32_t hw_errors(void)
{
    uint32_t status = usb_hw->sie_status & 0xFF800000u, out = usb_hw->ep_rx_error & 0x3Fu;
    hw_clear_alias(usb_hw)->sie_status = status;
    usb_hw->ep_rx_error = out;
    return status | out;
}
#endif
HUB_INLINE uint32_t hw_buffers_done(void) { return usb_hw->buf_status; }
HUB_INLINE void hw_clear_buffers_done(uint32_t bits) { hw_clear_alias(usb_hw)->buf_status = bits; }
HUB_INLINE void hw_clear_status(uint32_t bits) { hw_clear_alias(usb_hw)->sie_status = bits; }
HUB_INLINE void hw_set_address(uint32_t address) { usb_hw->dev_addr_ctrl = address; }
HUB_INLINE void hw_allow_stall(void) { usb_hw->ep_stall_arm = USB_EP_STALL_ARM_EP0_IN_BITS | USB_EP_STALL_ARM_EP0_OUT_BITS; }
HUB_INLINE volatile uint32_t* hw_memory(void) { return (volatile uint32_t*)USBCTRL_DPRAM_BASE; }

// A frame has begun since the last call
HUB_INLINE bool hw_frame(void)
{
    if (!(usb_hw->intr & USB_INTR_DEV_SOF_BITS)) return false;
    (void)usb_hw->sof_rd;
    return true;
}

// The fields of a buffer control word are read by another clock: the one that hands the
// buffer over has to be written later than the others.
HUB_INLINE void hw_settle(void) { __asm volatile (".rept 12\n nop\n .endr"); }

#endif // HUB_SIE_HW_H
