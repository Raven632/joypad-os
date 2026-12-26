// hub_usb.c - a USB hub with the two halves of a pair plugged in (see the header)
// SPDX-License-Identifier: Apache-2.0 AND MIT

#include "hub_usb.h"
#include "hub_diary.h"
#include <string.h>

#define PORTS (HUB_SLOTS - 1)  // port n (from 1) belongs to slot n

static const uint8_t hub_device[18] = {
    0x12, 0x01,
    0x10, 0x01,        // USB 1.1
    0x09, 0x00, 0x00,  // class: hub
    0x40,
    0x7E, 0x05,        // vendor 057E
    0x68, 0x20,        // product 2068
    0x00, 0x01,
    0x01, 0x02, 0x03,  // strings: manufacturer, product, serial
    0x01,
};
static const uint8_t hub_config[25] = {
    0x09, 0x02, 25, 0x00, 0x01, 0x01, 0x00, 0xC0 | HUB_CAN_WAKE, 0xFA,  // self-powered, 500 mA
    0x09, 0x04, 0x00, 0x00, 0x01, 0x09, 0x00, 0x00, 0x00,
    0x07, 0x05, 0x80 | HUB_CHANGE_ENDPOINT, 0x03, 0x01, 0x00, 0x0C,
};
static const uint8_t hub_class[9] = {
    0x09, 0x29, PORTS,
    0x11, 0x00,  // each port has its own switch, no overcurrent protection
    0x05,        // 10 ms from power on to power good
    0x64,        // 100 mA for the hub
    0x06,        // both halves are fixed
    0xFF,
};
static const char* const hub_strings[] = { "Nintendo Co., Ltd.", "Joy-Con 2 Charging Grip", "00" };

// Bits of a port
#define CONNECTION 0x0001
#define ENABLED    0x0002
#define SUSPENDED  0x0004
#define RESETTING  0x0010
#define POWER      0x0100
#define ALL_CHANGES 0x001F

#define RESET_US 10000

typedef struct {
    uint16_t status, change;
    uint32_t reset_since_us;
} port_t;

typedef enum { STAGE_NONE, STAGE_IN, STAGE_OUT, STAGE_DONE } stage_t;

typedef struct {
    uint8_t  type, request;
    uint16_t value, index, length;
    stage_t  stage;
    uint8_t  data[HUB_CONTROL_MAX];
    uint16_t len, at, packet;
    bool     data1;        // the next packet
    bool     empty_end;    // the host expects more, so an empty packet has to tell the end
    uint8_t  new_address;
} control_t;

typedef struct {
    uint8_t  data[HUB_CONTROL_MAX];
    uint16_t len, at, packet;
    bool     busy, halted, data1;
} pipe_t;

typedef struct {
    uint8_t configuration, idle, protocol;
    bool may_wake;
    control_t control;
    pipe_t pipe[HUB_CHANNELS];
} device_t;

static device_t devices[HUB_SLOTS];
static port_t ports[PORTS];
static uint8_t address[HUB_SLOTS];
static bool suspended;
static uint32_t event_us;

// ============================================================================
// PIPES: everything but EP0
// ============================================================================

static void pipe_next(uint8_t slot, uint8_t channel)
{
    pipe_t* p = &devices[slot].pipe[channel];
    p->packet = (uint16_t)(p->len - p->at);
    if (p->packet > HUB_PACKET) p->packet = HUB_PACKET;
    bool data1 = p->data1;
    p->data1 = !data1;
    hub_sie_send(slot, channel, &p->data[p->at], p->packet, data1);
}

static void pipe_receive(uint8_t slot, uint8_t channel)
{
    pipe_t* p = &devices[slot].pipe[channel];
    p->busy = true;
    bool data1 = p->data1;
    p->data1 = !data1;
    hub_sie_receive(slot, channel, HUB_PACKET, data1);
}

static bool is_out(uint8_t channel)
{
    return channel & 1;
}

static bool has_pipe(uint8_t slot, uint8_t channel)
{
    return slot == HUB_SLOT_HUB ? channel == HUB_EP1_IN : channel >= HUB_EP1_IN && channel < HUB_CHANNELS;
}

bool hub_usb_can_send(uint8_t slot, uint8_t channel)
{
    const pipe_t* p = &devices[slot].pipe[channel];
    return devices[slot].configuration && !p->busy && !p->halted;
}

bool hub_usb_send(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len)
{
    pipe_t* p = &devices[slot].pipe[channel];
    if (!hub_usb_can_send(slot, channel) || len > sizeof(p->data)) return false;
    memcpy(p->data, data, len);
    p->len = len;
    p->at = 0;
    p->busy = true;
    pipe_next(slot, channel);
    return true;
}

static void pipe_done(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len)
{
    pipe_t* p = &devices[slot].pipe[channel];
    if (!devices[slot].configuration || !p->busy) return;
    if (is_out(channel)) {
        p->busy = false;
        hub_usb_received_cb(slot, channel, data, len);
        if (devices[slot].configuration && !p->busy && !p->halted) pipe_receive(slot, channel);
        return;
    }
    p->at = (uint16_t)(p->at + p->packet);
    if (p->at < p->len) pipe_next(slot, channel);
    else p->busy = false;
}

// The host starts over with DATA0. What waits is still to be sent.
static void pipe_restart(uint8_t slot, uint8_t channel)
{
    pipe_t* p = &devices[slot].pipe[channel];
    bool waited = hub_sie_cancel(slot, channel) && !p->halted;
    p->halted = false;
    p->data1 = false;
    if (is_out(channel)) {
        if (waited || !p->busy) pipe_receive(slot, channel);
    } else if (waited) {
        pipe_next(slot, channel);
    }
}

static void pipe_halt(uint8_t slot, uint8_t channel)
{
    pipe_t* p = &devices[slot].pipe[channel];
    hub_sie_halt(slot, channel);
    p->halted = true;
    p->busy = false;
}

static void configure(uint8_t slot, uint8_t configuration)
{
    device_t* d = &devices[slot];
    d->configuration = configuration;
    memset(d->pipe, 0, sizeof(d->pipe));
    hub_sie_open(slot, configuration != 0);
    if (!configuration || slot == HUB_SLOT_HUB) return;
    pipe_receive(slot, HUB_EP1_OUT);
    pipe_receive(slot, HUB_EP2_OUT);
    hub_usb_configured_cb(slot);
}

// ============================================================================
// PORTS
// ============================================================================

static void forget(uint8_t slot)
{
    memset(&devices[slot], 0, sizeof(devices[slot]));
    devices[slot].protocol = 1;
    address[slot] = HUB_NO_ADDRESS;
    hub_sie_route(address, (uint8_t)(1 << slot));
}

static bool port_set(uint8_t port, uint16_t feature)
{
    port_t* p = &ports[port - 1];
    switch (feature) {
        case 8:  // power
            p->status |= POWER;
            return true;
        case 4:  // reset
            if (!(p->status & CONNECTION)) return true;
            for (uint8_t other = 1; other <= PORTS; other++) {
                // The host has given that one up before it got an address. Two cannot share address 0
                if (other == port || address[other]) continue;
                forget(other);
                ports[other - 1].status &= (uint16_t)~(ENABLED | SUSPENDED);
            }
            forget(port);
            p->status = (uint16_t)((p->status | RESETTING) & ~(ENABLED | SUSPENDED));
            p->reset_since_us = event_us;
            return true;
        case 2:
            if (p->status & ENABLED) p->status |= SUSPENDED;
            return true;
        default:
            return false;
    }
}

static bool port_clear(uint8_t port, uint16_t feature)
{
    port_t* p = &ports[port - 1];
    if (feature >= 16 && feature <= 20) {
        p->change &= (uint16_t)~(1 << (feature - 16));
        return true;
    }
    switch (feature) {
        case 8:
            forget(port);
            p->status = p->change = 0;
            return true;
        case 1:
            forget(port);
            p->status &= (uint16_t)~(ENABLED | SUSPENDED);
            return true;
        case 2:
            if (p->status & SUSPENDED) p->change |= SUSPENDED;
            p->status &= (uint16_t)~SUSPENDED;
            return true;
        default:
            return false;
    }
}

void hub_usb_task(uint32_t now_us)
{
    if (!devices[HUB_SLOT_HUB].configuration) return;
    uint8_t changed = 0;
    for (uint8_t port = 1; port <= PORTS; port++) {
        port_t* p = &ports[port - 1];
        if ((p->status & POWER) && !(p->status & CONNECTION) && hub_sie_ready()) {
            p->status |= CONNECTION;
            p->change |= CONNECTION;
        }
        if (p->status & RESETTING) {
            bool free = true;  // a new device listens to address 0, only one can do that
            for (int s = 0; s < HUB_SLOTS; s++) free &= address[s] != 0;
            if (free && now_us - p->reset_since_us >= RESET_US) {
                p->status = (uint16_t)((p->status & ~RESETTING) | ENABLED);
                p->change |= RESETTING;
                address[port] = 0;
                hub_sie_route(address, 0);
            }
        }
        if (p->change & ALL_CHANGES) changed |= (uint8_t)(1 << port);
    }
    if (changed) hub_usb_send(HUB_SLOT_HUB, HUB_EP1_IN, &changed, 1);
}

// ============================================================================
// CONTROL TRANSFERS: EP0
// ============================================================================

static void control_next(uint8_t slot)
{
    control_t* c = &devices[slot].control;
    c->packet = (uint16_t)(c->len - c->at);
    if (c->packet > HUB_PACKET) c->packet = HUB_PACKET;
    if (c->packet < HUB_PACKET) c->empty_end = false;
    hub_sie_send(slot, HUB_EP0_IN, &c->data[c->at], c->packet, c->data1);
    c->data1 = !c->data1;
}

static bool reply(uint8_t slot, const void* data, uint16_t len)
{
    control_t* c = &devices[slot].control;
    if (len > sizeof(c->data)) return false;
    if (len && data != c->data) memcpy(c->data, data, len);
    c->len = len < c->length ? len : c->length;
    c->empty_end = c->len < c->length;
    c->at = 0;
    c->stage = STAGE_IN;
    c->data1 = true;
    // The host may end the transfer at any time with an empty packet
    hub_sie_receive(slot, HUB_EP0_OUT, 0, true);
    control_next(slot);
    return true;
}

static bool reply_word(uint8_t slot, uint16_t value, uint16_t len)
{
    uint8_t data[2] = { (uint8_t)value, (uint8_t)(value >> 8) };
    return reply(slot, data, len);
}

static bool accept(uint8_t slot)
{
    devices[slot].control.stage = STAGE_DONE;
    hub_sie_send(slot, HUB_EP0_IN, NULL, 0, true);
    return true;
}

static void control_receive(uint8_t slot)
{
    control_t* c = &devices[slot].control;
    uint16_t rest = (uint16_t)(c->length - c->at);
    hub_sie_receive(slot, HUB_EP0_OUT, rest < HUB_PACKET ? rest : HUB_PACKET, c->data1);
    c->data1 = !c->data1;
}

// When our confirmation of the last packet got lost, the host sends that packet again. The
// controller confirms and drops a packet with the wrong DATA number, but it needs a buffer
// for that. next = the number that would be right.
static void confirm_repeat(uint8_t slot, bool next)
{
    hub_sie_receive(slot, HUB_EP0_OUT, 0, next);
}

static const uint8_t* hub_descriptor(uint8_t type, uint8_t index, uint16_t* len)
{
    static uint8_t text[2 + 2 * 24];
    if (type == 1 && index == 0) {
        *len = sizeof(hub_device);
        return hub_device;
    }
    if (type == 2 && index == 0) {
        *len = sizeof(hub_config);
        return hub_config;
    }
    if (type != 3 || index > sizeof(hub_strings) / sizeof(hub_strings[0])) return NULL;
    uint8_t size = 2;
    if (index == 0) {
        text[size++] = 0x09;  // English
        text[size++] = 0x04;
    } else {
        for (const char* c = hub_strings[index - 1]; *c && size + 2u <= sizeof(text); c++) {
            text[size++] = (uint8_t)*c;
            text[size++] = 0;
        }
    }
    text[0] = size;
    text[1] = 3;
    *len = size;
    return text;
}

static uint8_t channel_of(uint8_t slot, uint16_t endpoint)
{
    if (slot == HUB_SLOT_HUB && endpoint == (0x80 | HUB_CHANGE_ENDPOINT)) return HUB_EP1_IN;
    if ((endpoint & ~0x0083) || !(endpoint & 0x03) || (endpoint & 0x03) == 3) return HUB_CHANNELS;
    return (uint8_t)((endpoint & 0x03) * 2 + (endpoint & 0x80 ? 0 : 1));
}

// Requests every device knows
static bool standard_request(uint8_t slot)
{
    device_t* d = &devices[slot];
    control_t* c = &d->control;
    bool in = c->type & 0x80;
    uint8_t to = c->type & 0x1F;  // device, interface, endpoint

    if (c->request == 6 && in && to <= 1) {  // GET_DESCRIPTOR
        uint8_t type = (uint8_t)(c->value >> 8), index = (uint8_t)c->value;
        uint16_t len = 0;
        const uint8_t* data = slot == HUB_SLOT_HUB ? hub_descriptor(type, index, &len)
                                                   : hub_usb_descriptor_cb(slot, type, index, &len);
        return data && reply(slot, data, len);
    }
    if (to == 0) {
        uint8_t later[HUB_SLOTS];
        switch (c->request) {
            case 0:  // GET_STATUS: self-powered
                return in && reply_word(slot, d->may_wake ? 3 : 1, 2);
            case 1:  // CLEAR_FEATURE and SET_FEATURE: may it wake the host?
            case 3:
                if (in || c->value != 1 || c->length || !HUB_CAN_WAKE) return false;
                d->may_wake = c->request == 3;
                return accept(slot);
            case 5:  // SET_ADDRESS, valid after this transfer
                if (in || c->length || c->value > 127) return false;
                c->new_address = (uint8_t)c->value;
                memcpy(later, address, sizeof(later));
                later[slot] = c->new_address;
                hub_sie_route_after(slot, later);
                return accept(slot);
            case 8:  // GET_CONFIGURATION
                return in && reply_word(slot, d->configuration, 1);
            case 9:  // SET_CONFIGURATION
                if (in || c->length || c->value > 1) return false;
                configure(slot, (uint8_t)c->value);
                if (slot == HUB_SLOT_HUB && !c->value) {
                    for (uint8_t port = 1; port <= PORTS; port++) port_clear(port, 8);
                }
                return accept(slot);
            default:
                return false;
        }
    }
    if (to == 1) {
        if (c->index >= (slot == HUB_SLOT_HUB ? 1 : 2)) return false;
        if (c->request == 0 && in) return reply_word(slot, 0, 2);
        if (c->request == 10 && in) return reply_word(slot, 0, 1);      // GET_INTERFACE
        if (c->request != 11 || in || c->value || c->length || !d->configuration) return false;
        uint8_t first = slot == HUB_SLOT_HUB || !c->index ? HUB_EP1_IN : HUB_EP2_IN;  // SET_INTERFACE
        for (uint8_t channel = first; channel < first + 2; channel++) {
            if (has_pipe(slot, channel)) pipe_restart(slot, channel);
        }
        return accept(slot);
    }
    if (to == 2) {
        bool control = (c->index & ~0x0080) == 0;
        uint8_t channel = control ? HUB_EP0_IN : channel_of(slot, c->index);
        if (!control && (!has_pipe(slot, channel) || !d->configuration)) return false;
        if (c->request == 0 && in) return reply_word(slot, d->pipe[channel].halted, 2);
        if (in || c->value || c->length || control) return false;
        if (c->request == 1) pipe_restart(slot, channel);
        else if (c->request == 3) pipe_halt(slot, channel);
        else return false;
        return accept(slot);
    }
    return false;
}

static bool hub_request(void)
{
    control_t* c = &devices[HUB_SLOT_HUB].control;
    if (c->type == 0xA0 && c->request == 6) return reply(HUB_SLOT_HUB, hub_class, sizeof(hub_class));
    if (c->type == 0xA0 && c->request == 0) return reply(HUB_SLOT_HUB, (uint8_t[4]){ 0 }, 4);
    if (c->type == 0x20 && (c->request == 1 || c->request == 3)) return accept(HUB_SLOT_HUB);
    uint8_t port = (uint8_t)c->index;
    if (port < 1 || port > PORTS) return false;
    if (c->type == 0xA3 && c->request == 0) {
        const port_t* p = &ports[port - 1];
        return reply(HUB_SLOT_HUB, (uint8_t[4]){ (uint8_t)p->status, (uint8_t)(p->status >> 8),
                                                 (uint8_t)p->change, (uint8_t)(p->change >> 8) }, 4);
    }
    if (c->type != 0x23 || c->length) return false;
    if (c->request == 3) return port_set(port, c->value) && accept(HUB_SLOT_HUB);
    if (c->request == 1) return port_clear(port, c->value) && accept(HUB_SLOT_HUB);
    return false;
}

static bool hid_request(uint8_t slot)
{
    device_t* d = &devices[slot];
    control_t* c = &d->control;
    if (c->index != 0) return false;
    if (c->type == 0xA1 && c->request == 2) return reply_word(slot, d->idle, 1);
    if (c->type == 0xA1 && c->request == 3) return reply_word(slot, d->protocol, 1);
    if (c->type != 0x21) return false;
    if (c->request == 10 && !c->length) {
        d->idle = (uint8_t)(c->value >> 8);
        return accept(slot);
    }
    if (c->request == 11 && !c->length) {
        d->protocol = (uint8_t)c->value;
        return accept(slot);
    }
    return c->request == 9;  // SET_REPORT: its data come next
}

static void setup(uint8_t slot, const uint8_t* data)
{
    control_t* c = &devices[slot].control;
#ifdef CONFIG_JOYCON2_PAIR_TRACE
    if (slot != HUB_SLOT_HUB && (c->stage == STAGE_IN || c->stage == STAGE_OUT)) hub_sie_trace_stop = true;  // the host has given up
#endif
    memset(c, 0, sizeof(*c));
    c->type = data[0];
    c->request = data[1];
    c->value = (uint16_t)(data[2] | data[3] << 8);
    c->index = (uint16_t)(data[4] | data[5] << 8);
    c->length = (uint16_t)(data[6] | data[7] << 8);
    c->new_address = HUB_NO_ADDRESS;

    bool ok = false;
    switch (c->type & 0x60) {
        case 0x00:
            ok = standard_request(slot);
            break;
        case 0x20:
            ok = slot == HUB_SLOT_HUB ? hub_request() : hid_request(slot);
            break;
        case 0x40:
            if (slot == HUB_SLOT_HUB) break;
            if (c->type & 0x80) {
                uint16_t len = hub_usb_request_cb(slot, c->request, c->data);
                ok = len && reply(slot, c->data, len);
            } else {
                ok = hub_usb_accept_cb(slot, c->request);
            }
            break;
        default:
            break;
    }
    if (ok && c->stage == STAGE_NONE) {
        if (c->length > sizeof(c->data)) {
            ok = false;
        } else if (c->length) {
            c->stage = STAGE_OUT;
            c->data1 = true;
            control_receive(slot);
        } else {
            accept(slot);
        }
    }
    if (!ok) {
        hub_sie_stall(slot);
        hub_diary('X', slot, data, 8);
#ifdef CONFIG_JOYCON2_PAIR_TRIAL
        hub_sie_stats.refused++;
        memcpy((void*)hub_sie_stats.refused_setup, data, 8);
#endif
    }
}

static void control_done(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len)
{
    control_t* c = &devices[slot].control;
    if (c->stage == STAGE_IN) {
        if (channel == HUB_EP0_OUT) {
            c->stage = STAGE_NONE;
            confirm_repeat(slot, false);
            return;
        }
        c->at = (uint16_t)(c->at + c->packet);
        if (c->at < c->len || c->empty_end) control_next(slot);
    } else if (c->stage == STAGE_OUT && channel == HUB_EP0_OUT) {
        if (len > c->length - c->at) len = (uint16_t)(c->length - c->at);
        memcpy(&c->data[c->at], data, len);
        c->at = (uint16_t)(c->at + len);
        if (c->at < c->length) {
            control_receive(slot);
            return;
        }
        confirm_repeat(slot, c->data1);
        // SET_REPORT does the same as the endpoint for output reports
        if (c->type == 0x21) hub_usb_received_cb(slot, HUB_EP1_OUT, c->data, c->length);
        accept(slot);
    } else if (c->stage == STAGE_DONE && channel == HUB_EP0_IN) {
        c->stage = STAGE_NONE;
        if (c->new_address == HUB_NO_ADDRESS) return;
        address[slot] = c->new_address;
        hub_sie_route(address, 0);
    }
}

// ============================================================================
// EVENTS
// ============================================================================

static void reset(void)
{
    memset(devices, 0, sizeof(devices));
    memset(ports, 0, sizeof(ports));
    memset(address, HUB_NO_ADDRESS, sizeof(address));
    for (int s = 0; s < HUB_SLOTS; s++) {
        devices[s].protocol = 1;
        hub_sie_open((uint8_t)s, false);
    }
    address[HUB_SLOT_HUB] = 0;
    suspended = false;
}

void hub_usb_init(void)
{
    reset();
    hub_sie_route(address, 0);
}

void hub_usb_event(const hub_event_t* event, uint32_t now_us)
{
    if (event->type != HUB_EVENT_DONE) {
        static const char kind[] = { [HUB_EVENT_RESET] = 'R', [HUB_EVENT_SETUP] = 'S', [HUB_EVENT_SUSPEND] = 'Z', [HUB_EVENT_RESUME] = 'W' };
        (void)kind;
        hub_diary(kind[event->type], event->slot, event->data, event->type == HUB_EVENT_SETUP ? 8 : 0);
    }
    event_us = now_us;
    switch (event->type) {
        case HUB_EVENT_RESET:
            reset();
            hub_sie_route(address, 0);
            break;
        case HUB_EVENT_SETUP:
            suspended = false;  // whoever asks is awake, also when the signal came from us
            setup(event->slot, event->data);
            break;
        case HUB_EVENT_DONE:
            suspended = false;  // the same for the one who only fetches reports
            if (event->channel < HUB_EP1_IN) control_done(event->slot, event->channel, event->data, event->len);
            else pipe_done(event->slot, event->channel, event->data, event->len);
            break;
        case HUB_EVENT_SUSPEND:
            suspended = true;
            break;
        case HUB_EVENT_RESUME:
            suspended = false;
            break;
    }
}

bool hub_usb_configured(uint8_t slot)
{
    return devices[slot].configuration != 0;
}

bool hub_usb_suspended(void)
{
    return suspended;
}

bool hub_usb_may_wake(uint8_t slot)
{
    return devices[slot].may_wake;
}

uint16_t hub_usb_port(uint8_t slot)
{
    return slot == HUB_SLOT_HUB ? 0 : ports[slot - 1].status;
}

uint16_t hub_usb_request_index(uint8_t slot)
{
    return devices[slot].control.index;
}
