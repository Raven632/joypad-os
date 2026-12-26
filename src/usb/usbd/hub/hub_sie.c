// hub_sie.c - three USB devices on the one USB controller of an RP2350 (see the header)
// SPDX-License-Identifier: Apache-2.0 AND MIT

#include "hub_sie.h"
#ifndef HUB_SIE_TEST  // the test brings its own model of the controller
#include "hub_sie_hw.h"
#endif
#include <string.h>

#define NONE HUB_NO_SLOT

// ============================================================================
// SHARED BETWEEN THE CORES
// ============================================================================

// Every device has its own set of buffer control words. Core 0 writes a word to hand over a
// buffer, core 1 clears it when the buffer is done: never both at the same time. The words
// for EP0 carry the number of the SETUP they answer in their upper half. When the host has
// begun something else meanwhile, they count for nothing.
static volatile uint32_t wanted[HUB_SLOTS][HUB_CHANNELS];
static volatile uint32_t control_out[HUB_SLOTS][4];           // endpoint control: EP1 IN, OUT, EP2 IN, OUT
static volatile uint32_t ep0_in[HUB_SLOTS][HUB_PACKET / 4];
static volatile uint32_t ep0_out[HUB_SLOTS][HUB_PACKET / 4];
static uint8_t setup_seen[HUB_SLOTS];                         // core 0: the SETUP it is answering

// The controller remembers the number (DATA0, DATA1) of the last packet it has taken for an endpoint.
// If it has no buffer and the same number comes, it is a repeat: it confirms and drops it. But it
// does not know that we are two halves, and so one half's packet looks like a repeat of the other
// one's: a command is lost, and the host waits for the reply in vain. So the next buffer has to be
// there before core 0 has looked at the last packet: EP1 OUT and EP2 OUT have several, which take
// turns. The even ones are for DATA0. This is what core 0 has given back, 0 = it has not yet.
#define FROM_HOST(channel) ((channel) == HUB_EP1_OUT || (channel) == HUB_EP2_OUT)
#define OUT_PIPE(channel)  ((channel) / 2 - 1)
static volatile uint32_t receive[HUB_SLOTS][2][HUB_PLACES];
static volatile uint32_t receive_control[HUB_SLOTS][2][HUB_PLACES];  // the control words that go with them

// Written as whole words, that is faster
typedef struct {
    uint32_t what;      // type, slot, channel, number of the SETUP: a byte each
    uint32_t len;
    uint32_t setup[2];  // only for HUB_EVENT_SETUP
} entry_t;
#define ENTRIES 64
static volatile entry_t entries[ENTRIES];
static volatile uint32_t entry_in, entry_out;

// Two for hub_sie_route() in turn, two for hub_sie_route_after(), and one that never changes
#define ROUTE_AFTER 2
#define ROUTE_START 4  // after a reset: only the hub, with address 0
static hub_route_t routes[5];
static uint32_t route_next, route_after_next;

// The route that core 1 takes by itself when a confirmation is out, or 0
#define PROMISE(slot, number, n) (0x80000000 | (uint32_t)(number) << 16 | (uint32_t)(slot) << 8 | (n))
static volatile uint32_t promise;

// What core 0 wants from core 1, and waits for
#define ORDER          0x80000000
#define ORDER_ROUTE(n) (0x01000000u << (n))  // use routes[n]
#define ORDER_ALL(slots)   (slots)           // empty all channels of these devices
#define ORDER_PIPES(slots) ((slots) << 8)    // only EP1 and EP2
#define ORDER_CANCEL(slot, channel) (0x00800000u | (slot) << 20 | (uint32_t)(channel) << 16)
static volatile uint32_t order;
static volatile uint32_t order_result;

volatile uint32_t hub_sie_work;  // something new for core 1. The assembler part looks at it, too.
static volatile bool running, ready, failed;
volatile hub_sie_stats_t hub_sie_stats;

// ============================================================================
// THE MEMORY OF THE CONTROLLER
// ============================================================================

// In words. The endpoint control words begin with EP1 IN, EP1 OUT, ..., the buffer control
// words with EP0 IN, EP0 OUT, EP1 IN, ...
#define AT_SETUP        0
#define AT_CONTROL      (0x08 / 4)
#define AT_HUB_CONTROL  (AT_CONTROL + 2 * (HUB_CHANGE_ENDPOINT - 1))
#define AT_BUFFER       (0x80 / 4)
#define HUB_BUFFER      (2 * HUB_CHANGE_ENDPOINT)  // number of the hub's buffer for changes
#define AT_EP0          (0x100 / 4)
#define AT_DATA         (0x180 / 4)

#define PIPES (HUB_CHANNELS - HUB_EP1_IN)

// EP1 and EP2 of each half have buffers of their own, so only EP0 has to be copied. For data from
// the host there are several places.
static uint32_t data_at(uint32_t slot, uint32_t channel, uint32_t place)
{
    if (slot == HUB_SLOT_HUB) return AT_DATA;
    return AT_DATA + (1 + ((slot - 1) * PIPES + channel - HUB_EP1_IN) * HUB_PLACES + place) * (HUB_PACKET / 4);
}

static uint32_t control_word(uint32_t slot, uint32_t channel, uint32_t place)
{
    uint32_t kind = channel < HUB_EP2_IN ? 3 : 2;  // interrupt, bulk
    return EP_CTRL_ENABLE_BITS | EP_CTRL_INTERRUPT_PER_BUFFER | kind << EP_CTRL_BUFFER_TYPE_LSB | data_at(slot, channel, place) * 4;
}

#define AVAILABLE USB_BUF_CTRL_AVAIL
#define NUMBER_SHIFT 16

// ============================================================================
// CORE 1
// ============================================================================

// For trials: what core 1 did last. A line has a letter, a time and two numbers.
#ifdef CONFIG_JOYCON2_PAIR_TRACE
volatile hub_sie_trace_t hub_sie_trace[HUB_TRACE];
volatile uint32_t hub_sie_trace_at;
volatile bool hub_sie_trace_stop;
HUB_INLINE void trace(uint32_t letter, uint32_t a, uint32_t b)
{
    if (hub_sie_trace_stop) return;
    volatile hub_sie_trace_t* e = &hub_sie_trace[hub_sie_trace_at++ % HUB_TRACE];
    e->time = hw_cycles();
    e->letter = letter;
    e->a = a;
    e->b = b;
}
#else
#define trace(letter, a, b) ((void)0)
#endif

#ifdef CONFIG_JOYCON2_PAIR_TRIAL
#define count(what) (hub_sie_stats.what++)
#else
#define count(what) ((void)0)
#endif

#if defined(CONFIG_JOYCON2_PAIR_TRIAL) || defined(CONFIG_JOYCON2_PAIR_DIARY)
#define LONG_PAUSE (12 * HUB_CLOCK_KHZ)
HUB_INLINE void hub_asked(void)
{
    uint32_t now = hw_cycles(), pause = now - hub_sie_stats.hub_asked_at;
    hub_sie_stats.hub_asked_at = now;
    if (pause > LONG_PAUSE) hub_sie_stats.pauses++;
    if (pause > hub_sie_stats.longest_pause) hub_sie_stats.longest_pause = pause;
}
#else
#define hub_asked() ((void)0)
#endif

static const hub_route_t* route;     // in use
static uint32_t active;              // the device the controller answers for
static uint32_t pipes_of;            // whose EP1 and EP2 it has
static uint32_t given[HUB_CHANNELS]; // buffers it has got
static uint32_t given_change;        // the hub's
static uint32_t switched_at;
static uint32_t came_in[HUB_CHANNELS];
static uint8_t  setup_number[HUB_SLOTS];
static uint32_t place[HUB_SLOTS][2]; // which one of receive[] is next
static bool     missing;             // one that is next was not there

// What the controller has finished, but core 0 does not know yet
typedef struct {
    uint32_t slot, n, len;
} finished_t;
#define MOST_FINISHED 8
static finished_t finished[MOST_FINISHED];
static uint32_t finished_count;
#define NO_SETUP 0xFF
static uint32_t setup_slot = NO_SETUP;

HUB_INLINE void tell(uint32_t type, uint32_t slot, uint32_t channel, uint32_t len)
{
    uint32_t at = entry_in, next = (at + 1) % ENTRIES;
    if (next == entry_out) {
        failed = true;
        return;
    }
    uint32_t number = slot < HUB_SLOTS ? setup_number[slot] : 0;
    volatile entry_t* e = &entries[at];
    e->what = type | slot << 8 | channel << 16 | number << 24;
    e->len = len;
    if (type == HUB_EVENT_SETUP) {
        volatile uint32_t* memory = hw_memory();
        e->setup[0] = memory[AT_SETUP];
        e->setup[1] = memory[AT_SETUP + 1];
    }
    hw_barrier();
    entry_in = next;
}

// The controller may report the same state of the bus over and over
HUB_INLINE void tell_once(uint32_t type)
{
    uint32_t last = (entry_in + ENTRIES - 1) % ENTRIES;
    if (entry_in == entry_out || (entries[last].what & 0xFF) != type) tell(type, NONE, 0, 0);
}

HUB_INLINE uint32_t next_buffer(uint32_t slot, uint32_t channel)
{
    uint32_t word = wanted[slot][channel];
    if (channel < HUB_EP1_IN && (word >> NUMBER_SHIFT) != setup_number[slot]) return 0;
    return word & 0xFFFF;
}

HUB_INLINE void next_receive(uint32_t slot, uint32_t n)
{
    uint32_t pipe = OUT_PIPE(n), at = place[slot][pipe], word = receive[slot][pipe][at];
    if (word) control_out[slot][n - HUB_EP1_IN] = receive_control[slot][pipe][at];
    else missing = true;
    wanted[slot][n] = word;
}

HUB_INLINE void start_receive(uint32_t slot, uint32_t pipe)
{
    for (uint32_t i = 0; i < HUB_PLACES; i++) receive[slot][pipe][i] = 0;
    place[slot][pipe] = 0;
    missing = true;
}

HUB_INLINE void copy_ep0(uint32_t slot, uint32_t word)
{
    volatile uint32_t* to = hw_memory() + AT_EP0;
    const volatile uint32_t* from = ep0_in[slot];
    for (uint32_t words = ((word & USB_BUF_CTRL_LEN_MASK) + 3) / 4; words; words--) *to++ = *from++;
}

// The host asks for something new: the answer to what it wanted before must not go out any more
HUB_INLINE void forget_answer(uint32_t slot)
{
    if (slot == active) {
        hw_memory()[AT_BUFFER + HUB_EP0_IN] = 0;
        hw_memory()[AT_BUFFER + HUB_EP0_OUT] = 0;
        given[HUB_EP0_IN] = given[HUB_EP0_OUT] = 0;
    }
    setup_number[slot]++;
}

// A SETUP has come. Usually its token has been seen and the old answer is gone already
HUB_INLINE void note_setup(uint32_t slot)
{
    forget_answer(slot);
    hw_clear_status(USB_SIE_STATUS_SETUP_REC_BITS);
    setup_slot = slot;
    count(setups[slot]);
    trace('S', slot, hw_memory()[AT_SETUP + 1]);
}

// The host knows that its SET_ADDRESS was accepted: from now on it uses the new address
static void HUB_RAM(keep_promise)(uint32_t slot)
{
    uint32_t what = promise, n = what & 0xFF;
    if (what != PROMISE(slot, setup_number[slot], n)) return;
    promise = 0;
    route = &routes[n];
    if (slot == active) hw_set_address(route->address[slot] & 0x7F);
}

// Notes what the controller has done for the devices it had then. Everything this leaves in
// the memory stays there until finish(), which has to come before the next SETUP and before
// EP0 gets other data. A buffer that already has the word of another device is left alone:
// came_in has the length it had.
HUB_INLINE void note(uint32_t pending, uint32_t done, uint32_t ep0_slot, uint32_t pipe_slot)
{
    volatile uint32_t* buffer = hw_memory() + AT_BUFFER;
    if (done) {
        hw_clear_buffers_done(done);
        do {
            uint32_t n = (uint32_t)__builtin_ctz(done), slot, len;
            done &= done - 1;
            if (n == HUB_BUFFER) {
                slot = HUB_SLOT_HUB;
                n = HUB_EP1_IN;
                len = 0;
                buffer[HUB_BUFFER] = 0;
                given_change = 0;
            } else {
                slot = n < HUB_EP1_IN ? ep0_slot : pipe_slot;
                if (n >= HUB_CHANNELS || slot >= HUB_SLOTS) continue;
                if (slot == (n < HUB_EP1_IN ? active : pipes_of)) {
                    len = buffer[n] & USB_BUF_CTRL_LEN_MASK;
                    if (n < HUB_EP1_IN) trace('O', n ? buffer[n] : 0, n ? 0 : buffer[n]);
                    buffer[n] = 0;
                    given[n] = 0;
                } else {
                    len = came_in[n] & USB_BUF_CTRL_LEN_MASK;
                }
            }
            trace('D', slot << 8 | n, len);
            if (!(wanted[slot][n] & AVAILABLE)) continue;
            if (FROM_HOST(n)) {
                uint32_t at = place[slot][OUT_PIPE(n)];
                len |= at << 16;
                receive[slot][OUT_PIPE(n)][at] = 0;
                place[slot][OUT_PIPE(n)] = (at + 1) % HUB_PLACES;
                next_receive(slot, n);
            } else {
                wanted[slot][n] = 0;
            }
            if (n == HUB_EP0_IN && promise) keep_promise(slot);
            if (finished_count == MOST_FINISHED) {
                failed = true;
                continue;
            }
            finished_t* f = &finished[finished_count++];
            f->slot = slot;
            f->n = n;
            f->len = len;
        } while (done);
    }
    if (pending & USB_INTS_SETUP_REQ_BITS) note_setup(ep0_slot);
}

// Tells core 0 about it
static void HUB_RAM(finish)(void)
{
    volatile uint32_t* memory = hw_memory();
    for (uint32_t i = 0; i < finished_count; i++) {
        const finished_t* f = &finished[i];
        if (f->n == HUB_EP0_OUT) {
            for (uint32_t w = 0; w < (f->len + 3) / 4; w++) ep0_out[f->slot][w] = memory[AT_EP0 + w];
        }
        tell(HUB_EVENT_DONE, f->slot, f->n, f->len);
    }
    finished_count = 0;
    if (setup_slot != NO_SETUP) {
        tell(HUB_EVENT_SETUP, setup_slot, 0, 8);
        setup_slot = NO_SETUP;
    }
}

HUB_INLINE void allow_stall(uint32_t in, uint32_t out)
{
    if ((in | out) & USB_BUF_CTRL_STALL) hw_allow_stall();
}

typedef struct {
    uint32_t word[PIPES];
} pipes_t;

// Makes the controller a different device. The next token may already be on the wire. The
// controller reads the words with another clock and must not see one that is half written:
// first EP0, which it looks at most often, then the others, and the address at the end.
// Until then the token is for nobody. The controller takes the first data of EP0 as soon as
// it knows the token is for it, so two words have to be there. The others follow in
// fill_ep0(): sending one word takes 640 cycles.
HUB_INLINE void become(uint32_t slot)
{
    volatile uint32_t* memory = hw_memory();
    if (slot != active) {
        uint32_t in = next_buffer(slot, HUB_EP0_IN), out = next_buffer(slot, HUB_EP0_OUT);
        if (in & AVAILABLE) {
            uint32_t came = memory[AT_BUFFER + HUB_EP0_OUT];
            if ((came & USB_BUF_CTRL_FULL) && (came & USB_BUF_CTRL_LEN_MASK)) {
                in = 0;  // what the host has sent is still there: answer next time, see serve()
            } else {
                memory[AT_EP0] = ep0_in[slot][0];
                memory[AT_EP0 + 1] = ep0_in[slot][1];
            }
        }
        memory[AT_BUFFER + HUB_EP0_IN] = in;
        memory[AT_BUFFER + HUB_EP0_OUT] = out;
        given[HUB_EP0_IN] = in;
        given[HUB_EP0_OUT] = out;
        active = slot;
        allow_stall(in, out);
    }
    if (slot != HUB_SLOT_HUB && slot != pipes_of) {
        *(volatile pipes_t*)&memory[AT_CONTROL] = *(const volatile pipes_t*)control_out[slot];
        pipes_t words = *(const volatile pipes_t*)&wanted[slot][HUB_EP1_IN];
        *(volatile pipes_t*)&memory[AT_BUFFER + HUB_EP1_IN] = words;
        *(pipes_t*)&given[HUB_EP1_IN] = words;
        pipes_of = slot;
    }
    hw_settle();
    hw_set_address(route->address[slot] & 0x7F);
    switched_at = hw_cycles();
}

HUB_INLINE void fill_ep0(void)
{
    if (given[HUB_EP0_IN] & AVAILABLE) copy_ep0(active, given[HUB_EP0_IN]);
}

HUB_INLINE void give(uint32_t n, uint32_t word)
{
    volatile uint32_t* buffer = hw_memory() + AT_BUFFER + n;
    *buffer = word & ~AVAILABLE;
    if (word & AVAILABLE) {
        hw_settle();
        *buffer = word;
    }
}

static void HUB_RAM(take_back)(uint32_t from, uint32_t to)
{
    for (uint32_t n = from; n < to; n++) {
        hw_memory()[AT_BUFFER + n] = 0;
        given[n] = 0;
    }
}

static void HUB_RAM(empty)(uint32_t slot, uint32_t first)
{
    for (uint32_t n = first; n < HUB_CHANNELS; n++) wanted[slot][n] = 0;
    for (uint32_t pipe = 0; pipe < 2; pipe++) start_receive(slot, pipe);
    if (slot == active && first == 0) take_back(0, HUB_EP1_IN);
    if (slot == pipes_of) {
        take_back(HUB_EP1_IN, HUB_CHANNELS);
        pipes_of = NONE;
    }
    if (slot == HUB_SLOT_HUB) {
        hw_memory()[AT_BUFFER + HUB_BUFFER] = 0;
        given_change = 0;
    }
}

static void HUB_RAM(follow_order)(uint32_t what)
{
    if (what & 0x00800000) {
        uint32_t slot = (what >> 20) & 3, channel = (what >> 16) & 7;
        order_result = wanted[slot][channel] & AVAILABLE;
        wanted[slot][channel] = 0;
        if (FROM_HOST(channel)) start_receive(slot, OUT_PIPE(channel));
        if (slot == HUB_SLOT_HUB) {
            hw_memory()[AT_BUFFER + HUB_BUFFER] = 0;
            given_change = 0;
        } else if (slot == pipes_of) {
            take_back(channel, channel + 1);
        }
    }
    if (what & ORDER_ROUTE(0)) route = &routes[0];
    if (what & ORDER_ROUTE(1)) route = &routes[1];
    for (uint32_t slot = 0; slot < HUB_SLOTS; slot++) {
        if (what & ORDER_ALL(1u << slot)) {
            empty(slot, 0);
            setup_number[slot]++;  // whatever core 0 still answers is for nobody
        } else if (what & ORDER_PIPES(1u << slot)) {
            empty(slot, HUB_EP1_IN);
        }
    }
    // The answer to a token may be on its way: touch nothing that has not changed
    if (route->address[active] == HUB_NO_ADDRESS) {
        become(HUB_SLOT_HUB);
        fill_ep0();
    } else {
        hw_set_address(route->address[active] & 0x7F);
    }
    hw_barrier();
    order = 0;
}

// The host has reset the bus: everybody is gone but the hub, with address 0
static void HUB_RAM(bus_reset)(void)
{
    hw_clear_buffers_done(0xFFFFFFFF);
    hw_clear_status(USB_SIE_STATUS_BUS_RESET_BITS | USB_SIE_STATUS_SETUP_REC_BITS);
    finished_count = 0;
    setup_slot = NO_SETUP;
    for (uint32_t slot = 0; slot < HUB_SLOTS; slot++) {
        empty(slot, 0);
        setup_number[slot]++;
    }
    take_back(0, HUB_EP1_IN);
    active = HUB_SLOT_HUB;
    promise = 0;
    route = &routes[ROUTE_START];  // the host does not wait until core 0 has heard of the reset
    hw_set_address(0);
    tell_once(HUB_EVENT_RESET);
}

// Everything else. It takes longer than a sync pattern, so it needs a moment when nothing new
// can begin: while the token on the wire is being answered, or the rest of a frame's number.
// That one is short: so many clock cycles after the kind of the frame packet all has to be
// done, or the first token of the frame is missed. The host repeats a lost transaction at
// the begin of the next frame, where the same can happen again: three times, and it gives up.
// So a buffer is only handed over when there is time for it. The others wait for a token.
#define EVERYTHING 0xFFFFFFFF
#define FRAME_WORK 360
#define GIVE_WORK  60
#define COPY_WORK  12  // for each word of EP0
static void HUB_RAM(serve)(uint32_t most)
{
    uint32_t began = hw_cycles(), news = hub_sie_work;
    hub_sie_work = 0;
    hw_barrier();
    uint32_t pending = hw_pending();
    if (pending & USB_INTS_BUS_RESET_BITS) bus_reset();
    else if (pending & (USB_INTS_BUFF_STATUS_BITS | USB_INTS_SETUP_REQ_BITS)) note(pending, hw_buffers_done(), active, pipes_of);
    finish();
    if (pending) {
        if (pending & USB_INTS_DEV_SUSPEND_BITS) {
            hw_clear_status(USB_SIE_STATUS_SUSPENDED_BITS);
            tell_once(HUB_EVENT_SUSPEND);
        }
        if (pending & USB_INTS_DEV_RESUME_FROM_HOST_BITS) {
            hw_clear_status(USB_SIE_STATUS_RESUME_BITS);
            tell_once(HUB_EVENT_RESUME);
        }
    }
    uint32_t what = order;
    if (what) follow_order(what);
    if (missing && news) {
        missing = false;
        for (uint32_t slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
            if (!wanted[slot][HUB_EP1_OUT]) next_receive(slot, HUB_EP1_OUT);
            if (!wanted[slot][HUB_EP2_OUT]) next_receive(slot, HUB_EP2_OUT);
        }
    }

    for (uint32_t n = 0; n < HUB_CHANNELS; n++) {
        uint32_t slot = n < HUB_EP1_IN ? active : pipes_of;
        if (given[n] || slot >= HUB_SLOTS) continue;
        uint32_t word = next_buffer(slot, n);
        if (!word) continue;
        uint32_t work = GIVE_WORK;
        if (n == HUB_EP0_IN) work += ((word & USB_BUF_CTRL_LEN_MASK) + 3) / 4 * COPY_WORK;
        if (most != EVERYTHING && hw_cycles() - began + work > most) {
            hub_sie_work = 1;  // the rest next time
            return;
        }
        if (n == HUB_EP0_IN && (word & AVAILABLE)) copy_ep0(slot, word);
        if (n < HUB_EP1_IN || n == HUB_EP2_OUT) trace('G', slot << 8 | n, word);
        if (n < HUB_EP1_IN) allow_stall(word, 0);
        if (FROM_HOST(n)) hw_memory()[AT_CONTROL + n - HUB_EP1_IN] = control_out[slot][n - HUB_EP1_IN];
        give(n, word);
        given[n] = word;
    }
    if (!given_change) {
        uint32_t word = wanted[HUB_SLOT_HUB][HUB_EP1_IN];
        if (word && most != EVERYTHING && hw_cycles() - began + GIVE_WORK > most) {
            hub_sie_work = 1;
            return;
        }
        if (word) give(HUB_BUFFER, word);
        given_change = word;
    }
}

// A token has been read as far as it takes to know whose it is. The rest is as long as
// these levels: address, endpoint, checksum, begin of its end.
#define TOKEN_LEVELS (HUB_WIRE_ADDRESS_LEVELS + 10)
HUB_INLINE void token(uint32_t found, uint32_t read_at)
{
    const hub_route_t* r = route;
    uint32_t levels = r->levels;
    uint32_t slot = r->slot[found >> levels != HUB_WIRE_OUT][found & ((1u << levels) - 1)];
    if (slot >= HUB_SLOTS) {
        count(nobody);
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
        hub_sie_stats.nobody_found = found;
#endif
        return;
    }
    bool setup = found >> levels == HUB_WIRE_SETUP;
    if (setup) count(setup_tokens[slot]);
    uint32_t ep0_slot = active, pipe_slot = pipes_of;
    if (slot == ep0_slot) {
        uint32_t pending = hw_pending() & (USB_INTS_BUFF_STATUS_BITS | USB_INTS_SETUP_REQ_BITS);
        if (slot == HUB_SLOT_HUB || slot == pipe_slot) {
            trace('E', hw_memory()[AT_BUFFER + HUB_EP2_OUT], hw_errors());
            // After a SETUP the old answer must not go out any more
            if (pending) note(pending, hw_buffers_done(), active, pipes_of);
            if (setup) forget_answer(slot);
            trace('T', slot << 16 | found, hw_cycles() - read_at);
            hub_sie_stats.tokens[slot]++;
            if (slot == HUB_SLOT_HUB) hub_asked();
            return;
        }
        // Only the pipes are another one's
        if (pending & USB_INTS_SETUP_REQ_BITS) note_setup(active);
        const volatile uint32_t* buffer = hw_memory() + AT_BUFFER;
        uint32_t ep1 = buffer[HUB_EP1_OUT], ep2 = buffer[HUB_EP2_OUT];
        came_in[HUB_EP1_OUT] = ep1;
        came_in[HUB_EP2_OUT] = ep2;
        become(slot);
        pending &= USB_INTS_BUFF_STATUS_BITS;
        if (pending) note(pending, hw_buffers_done(), active, pipe_slot);
    } else {
        // Save what the switch destroys: how much came in. All else is not urgent: what the
        // controller reports has happened before this token.
        const volatile uint32_t* buffer = hw_memory() + AT_BUFFER;
        uint32_t ep0 = buffer[HUB_EP0_OUT], ep1 = buffer[HUB_EP1_OUT], ep2 = buffer[HUB_EP2_OUT];
        came_in[HUB_EP0_OUT] = ep0;
        came_in[HUB_EP1_OUT] = ep1;
        came_in[HUB_EP2_OUT] = ep2;
        trace('O', ep0, buffer[HUB_EP0_IN]);
        become(slot);
        uint32_t pending = hw_pending() & (USB_INTS_BUFF_STATUS_BITS | USB_INTS_SETUP_REQ_BITS);
        if (pending) note(pending, hw_buffers_done(), ep0_slot, pipe_slot);
        fill_ep0();
    }
    if (setup) forget_answer(slot);
    trace('E', came_in[HUB_EP2_OUT], hw_errors());
    trace('L', slot << 8 | HUB_EP2_OUT, given[HUB_EP2_OUT]);
    uint32_t took = switched_at - read_at, left = (TOKEN_LEVELS - levels) * HUB_CYCLES_PER_LEVEL;
    trace('B', slot << 16 | found, took);
    trace('H', hw_memory()[AT_BUFFER + HUB_EP0_OUT], hw_memory()[AT_BUFFER + HUB_EP0_IN]);
    hub_sie_stats.tokens[slot]++;
    if (slot == HUB_SLOT_HUB) hub_asked();
    hub_sie_stats.switches++;
    hub_sie_stats.levels = (uint8_t)levels;
    if (took > hub_sie_stats.slowest) hub_sie_stats.slowest = took;
    if (took + 3 * HUB_CYCLES_PER_LEVEL > left) hub_sie_stats.tight++;
    if (took + 1 * HUB_CYCLES_PER_LEVEL > left) hub_sie_stats.late++;
}

#ifndef HUB_SIE_TEST

// ----------------------------------------------------------------------------
// The wire
// ----------------------------------------------------------------------------

#define FOUND_WORK  0
#define FOUND_TOKEN 0x40000000
#define FOUND_OTHER 0x80000000

// Waits for a packet and reads its kind and, of a token, so many levels of its address.
// phase is the way from the moment a falling edge is seen to the middle of the level after
// the next edge.
//
// The sync pattern goes down and up again and ends with two low levels. So it does not
// matter when exactly the packet has been noticed: every fall is a new start, and only
// after the last one the line is still low one level later. To be sure that it is a sync
// pattern and not the middle of a packet, one fall has to be followed by a high level
// before. And a low level at the very beginning is no fall: that may have been long ago.
//
// Returns FOUND_... and the levels, and in the upper word the time of the last one.
static uint64_t __attribute__((naked)) HUB_RAM(read_packet)(uint32_t phase, uint32_t sio, volatile uint32_t* work,
                                                            const volatile uint32_t* pending, uint32_t levels)
{
    __asm volatile (
        ".syntax unified\n"
        // r0 phase, r1 SIO, r2 work, r3 pending, r4 time of the next look, r5 levels, r6 scratch
        "   push  {r4-r7, lr}\n"
        "   movs  r5, #0\n"                 // no fall with a high level after it so far
        "   movs  r7, #12\n"
        "7: ldr   r6, [r1, %[in]]\n"
        "   lsls  r6, r6, #8\n"
        "   bcs   1f\n"
        "   subs  r7, #1\n"
        "   bne   7b\n"
        "8:\n"                              // nothing that can be read: too late, or a reset
        "   mov   r0, %[other]\n"
        "   ldr   r1, [r1, %[time]]\n"
        "   pop   {r4-r7, pc}\n"
        "9:\n"
        "   movs  r5, #1\n"
        "1:\n"                              // idle: D+ is high
        "   .rept 16\n"
        "   ldr   r6, [r1, %[in]]\n"
        "   lsls  r6, r6, #8\n"             // D+ is bit 24: now the carry
        "   bcc   2f\n"
        "   .endr\n"
        "   ldr   r6, [r2]\n"
        "   ldr   r7, [r3]\n"
        "   orrs  r6, r7\n"
        "   beq   1b\n"
        "   movs  r0, #0\n"                 // FOUND_WORK
        "   movs  r1, #0\n"
        "   pop   {r4-r7, pc}\n"
        "2:\n"                              // a fall
        "   ldr   r4, [r1, %[time]]\n"
        "   adds  r4, r4, r0\n"
        "3: ldr   r6, [r1, %[time]]\n"
        "   subs  r6, r6, r4\n"
        "   bmi   3b\n"
        "   ldr   r6, [r1, %[in]]\n"
        "   lsls  r6, r6, #8\n"
        "   bcs   9b\n"                     // up again: go on with the next fall
        "   cmp   r5, #0\n"
        "   beq   8b\n"
        "   movs  r5, #0\n"
        "   adds  r4, r4, %[level]\n"
        ".macro look\n"
        "4: ldr   r6, [r1, %[time]]\n"
        "   subs  r6, r6, r4\n"
        "   bmi   4b\n"
        "   ldr   r6, [r1, %[in]]\n"
        "   adds  r4, r4, %[level]\n"
        "   lsls  r6, r6, #8\n"
        "   adcs  r5, r5, r5\n"
        ".endm\n"
        "   .rept 8\n"
        "   look\n"
        "   .endr\n"
        "   cmp   r5, %[kind_in]\n"
        "   beq   5f\n"
        "   cmp   r5, %[kind_out]\n"
        "   beq   5f\n"
        "   cmp   r5, %[kind_setup]\n"
        "   beq   5f\n"
        "   orr   r0, r5, %[other]\n"
        "   mov   r1, r4\n"
        "   pop   {r4-r7, pc}\n"
        "5:\n"
        "   ldr   r3, [sp, #20]\n"          // levels: the fifth argument lies above what was pushed
        "6:\n"
        "   look\n"
        "   subs  r3, #1\n"
        "   bne   6b\n"
        "   orr   r0, r5, %[token]\n"
        "   sub   r1, r4, %[level]\n"
        "   pop   {r4-r7, pc}\n"
        "   .purgem look\n"
        :
        : [in] "I" (SIO_GPIO_HI_IN_OFFSET), [time] "I" (SIO_MTIME_OFFSET), [level] "I" (HUB_CYCLES_PER_LEVEL),
          [kind_in] "I" (HUB_WIRE_IN), [kind_out] "I" (HUB_WIRE_OUT), [kind_setup] "I" (HUB_WIRE_SETUP),
          [other] "I" (FOUND_OTHER), [token] "I" (FOUND_TOKEN)
    );
}
_Static_assert(SIO_GPIO_HI_IN_USB_DP_BITS == 1u << 24, "read_packet() takes D+ from bit 24");

// Waits for the end of a packet, or until the line has been idle for eight levels, which
// never happens inside of one.
static void HUB_RAM(wait_for_end)(void)
{
    uint32_t low = 0, busy_at = hw_cycles();
    for (;;) {
        uint32_t line = hw_line(), now = hw_cycles();
        if (line == HUB_LINE_LOW) {
            busy_at = now;
            // Both lines low for long is a reset
            if (++low > 200) {
                if (hw_pending() || hub_sie_work) serve(EVERYTHING);
                low = 2;
            }
        } else if (line == HUB_LINE_IDLE) {
            if (low >= 2 || now - busy_at >= 8 * HUB_CYCLES_PER_LEVEL) return;
            low = 0;
        } else {
            busy_at = now;
            low = 0;
        }
    }
}

// How long reading and comparing takes is not documented. So try all phases with the frames
// the host begins every millisecond and take the middle of those that work.
#define PHASE_FIRST  4
#define PHASE_COUNT  30
#define PHASE_FRAMES 4
#define PHASE_LEAST  5   // so many in a row have to work
typedef struct {
    uint32_t at, frames, read, run, best_run, best_end;
} trial_t;
static trial_t trial;

static uint32_t HUB_RAM(try_phases)(uint32_t phase, uint32_t found)
{
    if (found == (FOUND_OTHER | HUB_WIRE_SOF)) trial.read++;
    if (!hw_frame() || ++trial.frames < PHASE_FRAMES) return phase;
    trial.run = trial.read + 1 >= PHASE_FRAMES ? trial.run + 1 : 0;
    if (trial.run > trial.best_run) {
        trial.best_run = trial.run;
        trial.best_end = trial.at;
    }
    trial.frames = 0;
    trial.read = 0;
    if (++trial.at < PHASE_COUNT) return PHASE_FIRST + trial.at;

    uint32_t last = PHASE_FIRST + trial.best_end, first = last + 1 - trial.best_run;
    bool good = trial.best_run >= PHASE_LEAST;
    trial.at = trial.run = trial.best_run = trial.best_end = 0;
    if (!good) return PHASE_FIRST;  // once more
    hub_sie_stats.first_phase = (uint8_t)first;
    hub_sie_stats.last_phase = (uint8_t)last;
    hub_sie_stats.phase = (uint8_t)((first + last) / 2);
    ready = true;
    // From now on tokens are seen in time, and all the rest waits for the next one or for the next
    // frame. A SETUP too: the controller reports it so late that looking at it between two packets
    // has made us miss the second one, once in nine times.
    usb_hw->inte = HW_URGENT;
    return hub_sie_stats.phase;
}

// After the kind of a frame packet come its number and the checksum, then the end
#define FRAME_REST       (17 * HUB_CYCLES_PER_LEVEL)
// So late in a pause and a sync pattern the reader can still begin
#define STILL_IN_TIME    (5 * HUB_CYCLES_PER_LEVEL)

void HUB_RAM(hub_sie_core1)(void)
{
    (void)save_and_disable_interrupts();
    sio_hw->mtime_ctrl = 0;
    sio_hw->mtimecmp = 0xFFFFFFFF;
    sio_hw->mtimecmph = 0xFFFFFFFF;
    sio_hw->mtime_ctrl = SIO_MTIME_CTRL_EN_BITS | SIO_MTIME_CTRL_FULLSPEED_BITS;

    static volatile uint32_t nothing;
    uint32_t phase = PHASE_FIRST;
    bool between = false;  // two packets
    bool quiet = true;     // no frames: not connected, reset or asleep
    bool busy = false;     // there was a token in this frame
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
    uint32_t before = 0;   // what was read last
#endif
    running = true;
    for (;;) {
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
        if (hub_sie_stats.phase_wanted && ready) phase = hub_sie_stats.phase_wanted;
#endif
        if (!between) wait_for_end();
        between = false;
        uint64_t result = read_packet(phase, SIO_BASE, quiet ? &hub_sie_work : &nothing, &usb_hw->ints, route->levels);
        uint32_t found = (uint32_t)result, read_at = (uint32_t)(result >> 32);
        if (ready && !(found & FOUND_TOKEN) && found != (FOUND_OTHER | HUB_WIRE_SOF)) trace('P', found, hw_cycles() - read_at);
        if (found & FOUND_TOKEN) {
            uint32_t rest = (HUB_WIRE_ADDRESS_LEVELS - route->levels) * HUB_CYCLES_PER_LEVEL;
            token(found & 0x7FFF, read_at);
            serve(EVERYTHING);
            quiet = false;
            busy = true;
            uint32_t passed = hw_cycles() - read_at;
            passed = passed > rest ? passed - rest : 0;  // since the end of the address
            if (passed > hub_sie_stats.longest_token) hub_sie_stats.longest_token = passed;
            // The shortest answer is over: rest of the token, a pause, a refusal
            if (passed > 33 * HUB_CYCLES_PER_LEVEL) hub_sie_stats.overtime++;
        } else if (found == FOUND_WORK) {
            uint32_t began = hw_cycles();
            quiet = true;
            serve(EVERYTHING);
            between = hw_cycles() - began < STILL_IN_TIME;
        } else if (found == (FOUND_OTHER | HUB_WIRE_SOF)) {
            quiet = false;
            trace('F', busy, hub_sie_work);
            uint32_t passed = hw_cycles() - read_at;
            // Often the first token follows at once. As long as tokens come, the work is done with them.
            // A new address cannot wait for that: the next token may be for it.
            if ((!busy || promise) && (hub_sie_work || hw_pending())) serve(passed < FRAME_WORK ? FRAME_WORK - passed : 0);
            busy = false;
            passed = hw_cycles() - read_at;
            if (passed > hub_sie_stats.longest_frame) hub_sie_stats.longest_frame = passed;
            between = passed > FRAME_REST && passed < FRAME_REST + 2 * HUB_CYCLES_PER_LEVEL + STILL_IN_TIME;
            if (passed > FRAME_REST && !between) hub_sie_stats.blind++;
        } else if (found == (FOUND_OTHER | HUB_WIRE_ACK) || found == (FOUND_OTHER | HUB_WIRE_NAK) ||
                   found == (FOUND_OTHER | HUB_WIRE_STALL)) {
            // Nothing comes after its kind but the end, two and a half levels from here. That is
            // easily over before wait_for_end() looks. It would wait on, and the next token be missed.
            // read_packet() can wait for it as well.
            between = ready;
        } else if (!hub_wire_known(found & 0xFF)) {
            hub_sie_stats.unknown++;
            hub_sie_stats.unknown_kind = (uint8_t)found;
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
            hub_sie_stats.unknown_after[before & FOUND_TOKEN ? 0 : before == (FOUND_OTHER | HUB_WIRE_SOF) ? 1 : before == FOUND_WORK ? 2 : 3]++;
#endif
        }
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
        before = found;
#endif
        if (!ready) {
            phase = try_phases(phase, found);
            quiet = true;  // no packet can be relied on yet
        }
    }
}

void hub_sie_init(void)
{
    static const uint8_t nobody[HUB_SLOTS] = { 0, HUB_NO_ADDRESS, HUB_NO_ADDRESS };
    hub_route_build(&routes[ROUTE_START], nobody);
    route = &routes[ROUTE_START];
    active = HUB_SLOT_HUB;
    pipes_of = NONE;

    reset_unreset_block_num_wait_blocking(RESET_USBCTRL);
    for (uint32_t i = 0; i < USB_DPRAM_SIZE / 4; i++) hw_memory()[i] = 0;
    // The pads belong to the GPIO inputs and nevertheless to the controller as well
    usb_hw->muxing = USB_USB_MUXING_TO_PHY_BITS | USB_USB_MUXING_SOFTCON_BITS | USB_USB_MUXING_USBPHY_AS_GPIO_BITS;
    sio_hw->gpio_hi_oe_clr = SIO_GPIO_HI_IN_USB_DP_BITS | SIO_GPIO_HI_IN_USB_DM_BITS;
    // ... then the pull-up that tells the host about us has to be switched by hand
    hw_clear_bits(&usb_hw->phy_direct, USB_USBPHY_DIRECT_DP_PULLUP_EN_BITS);
    hw_set_bits(&usb_hw->phy_direct_override, USB_USBPHY_DIRECT_OVERRIDE_DP_PULLUP_EN_OVERRIDE_EN_BITS);
    usb_hw->pwr = USB_USB_PWR_VBUS_DETECT_BITS | USB_USB_PWR_VBUS_DETECT_OVERRIDE_EN_BITS;
    usb_hw->main_ctrl = USB_MAIN_CTRL_CONTROLLER_EN_BITS;
    usb_hw->sie_ctrl = USB_SIE_CTRL_EP0_INT_1BUF_BITS;
    // No interrupt is taken: core 1 looks at the flags. These end its waiting for a packet.
    usb_hw->inte = HW_ALL;
}

void hub_sie_connect(void)
{
    hw_set_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_PULLUP_EN_BITS);
    hw_set_bits(&usb_hw->phy_direct, USB_USBPHY_DIRECT_DP_PULLUP_EN_BITS);
}

void hub_sie_disconnect(void)
{
    hw_clear_bits(&usb_hw->phy_direct, USB_USBPHY_DIRECT_DP_PULLUP_EN_BITS);
    hw_clear_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_PULLUP_EN_BITS);
}

void hub_sie_resume(void)
{
    hw_set_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_RESUME_BITS);  // clears itself
}

uint16_t hub_sie_frame(void)
{
    return ready ? (uint16_t)(usb_hw->sof_rd & USB_SOF_RD_BITS) : 0;  // before that core 1 looks at it itself
}

#endif // HUB_SIE_TEST

// ============================================================================
// CORE 0
// ============================================================================

#ifndef HUB_SIE_TEST
static void obey(void) {}  // core 1 does it by itself
#endif

static bool give_order(uint32_t what)
{
    hw_barrier();
    order = ORDER | what;
    hw_barrier();
    hub_sie_work = 1;
    for (uint32_t i = 0; order && i < 1000000; i++) obey();
    if (order) failed = true;
    return !order;
}

static void hand_over(uint8_t slot, uint8_t channel, uint32_t word)
{
    if (channel < HUB_EP1_IN) word |= (uint32_t)setup_seen[slot] << NUMBER_SHIFT;
    hw_barrier();
    wanted[slot][channel] = word;
    hw_barrier();
    hub_sie_work = 1;
}

static void copy_in(volatile uint32_t* to, const uint8_t* from, uint32_t len)
{
    for (uint32_t i = 0; i < len; i += 4) {
        uint32_t word = 0;
        memcpy(&word, from + i, len - i < 4 ? len - i : 4);
        *to++ = word;
    }
}

void hub_sie_send(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len, bool data1)
{
    if (len > HUB_PACKET) len = HUB_PACKET;
    copy_in(channel == HUB_EP0_IN ? ep0_in[slot] : hw_memory() + data_at(slot, channel, 0), data, len);
    hand_over(slot, channel, USB_BUF_CTRL_FULL | USB_BUF_CTRL_LAST | USB_BUF_CTRL_SEL | AVAILABLE | len |
                             (data1 ? USB_BUF_CTRL_DATA1_PID : USB_BUF_CTRL_DATA0_PID));
}

void hub_sie_receive(uint8_t slot, uint8_t channel, uint16_t len, bool data1)
{
    hand_over(slot, channel, USB_BUF_CTRL_LAST | USB_BUF_CTRL_SEL | AVAILABLE | len |
                             (data1 ? USB_BUF_CTRL_DATA1_PID : USB_BUF_CTRL_DATA0_PID));
}

void hub_sie_receive_at(uint8_t slot, uint8_t channel, uint8_t at)
{
    hw_barrier();
    receive[slot][OUT_PIPE(channel)][at] = USB_BUF_CTRL_LAST | USB_BUF_CTRL_SEL | AVAILABLE | HUB_PACKET |
                                           (at & 1 ? USB_BUF_CTRL_DATA1_PID : USB_BUF_CTRL_DATA0_PID);
    hw_barrier();
    hub_sie_work = 1;
}

void hub_sie_stall(uint8_t slot)
{
    hand_over(slot, HUB_EP0_IN, USB_BUF_CTRL_STALL);
    hand_over(slot, HUB_EP0_OUT, USB_BUF_CTRL_STALL);
}

bool hub_sie_cancel(uint8_t slot, uint8_t channel)
{
    order_result = 0;
    return give_order(ORDER_CANCEL(slot, channel)) && order_result;
}

void hub_sie_halt(uint8_t slot, uint8_t channel)
{
    hub_sie_cancel(slot, channel);
    hand_over(slot, channel, USB_BUF_CTRL_STALL);
}

void hub_sie_open(uint8_t slot, bool open)
{
    for (uint32_t i = 0; i < PIPES; i++) {
        control_out[slot][i] = open ? control_word(slot, HUB_EP1_IN + i, 0) : 0;
    }
    for (uint8_t at = 0; at < HUB_PLACES; at++) {
        receive_control[slot][0][at] = control_word(slot, HUB_EP1_OUT, at);
        receive_control[slot][1][at] = control_word(slot, HUB_EP2_OUT, at);
    }
    give_order(ORDER_PIPES(1u << slot));
    // Nobody else uses this one, so it needs no switching
    if (slot == HUB_SLOT_HUB) hw_memory()[AT_HUB_CONTROL] = control_out[slot][0];
}

void hub_sie_route(const uint8_t address[HUB_SLOTS], uint8_t forget)
{
    promise = 0;
    hub_route_build(&routes[route_next], address);
    give_order(ORDER_ROUTE(route_next) | ORDER_ALL(forget));
    route_next = !route_next;
}

void hub_sie_route_after(uint8_t slot, const uint8_t address[HUB_SLOTS])
{
    promise = 0;
    uint32_t n = ROUTE_AFTER + route_after_next;
    route_after_next = !route_after_next;
    hub_route_build(&routes[n], address);
    hw_barrier();
    promise = PROMISE(slot, setup_seen[slot], n);
}

bool hub_sie_event(hub_event_t* event)
{
    static uint32_t data[HUB_PACKET / 4];
    if (entry_out == entry_in) return false;
    hw_barrier();
    const volatile entry_t* e = &entries[entry_out];
    uint32_t what = e->what;
    event->type = (hub_event_type_t)(what & 0xFF);
    event->slot = (uint8_t)(what >> 8);
    event->channel = (uint8_t)(what >> 16);
    event->len = (uint16_t)e->len;
    event->place = (uint8_t)(e->len >> 16);
    event->data = (const uint8_t*)data;
    if (event->type == HUB_EVENT_SETUP) {
        data[0] = e->setup[0];
        data[1] = e->setup[1];
        setup_seen[event->slot] = (uint8_t)(what >> 24);
        if ((promise >> 8 & 0xFF) == event->slot) promise = 0;  // the host has begun something else
    } else if (event->type == HUB_EVENT_DONE && (event->channel & 1)) {
        const volatile uint32_t* from = event->channel == HUB_EP0_OUT ? ep0_out[event->slot]
                                                                      : hw_memory() + data_at(event->slot, event->channel, event->place);
        for (uint32_t i = 0; i < (event->len + 3u) / 4; i++) data[i] = from[i];
    }
    hw_barrier();
    entry_out = (entry_out + 1) % ENTRIES;
    return true;
}

bool hub_sie_running(void)
{
    return running;
}

bool hub_sie_ready(void)
{
    return ready;
}

bool hub_sie_failed(void)
{
    return failed;
}
