// test_hub.c - PC tests for src/usb/usbd/hub: a host, a model of the controller and our code
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#define HUB_SIE_TEST
#include "hub_sie_model.h"
static void obey(void);
#include "../src/usb/usbd/hub/hub_sie.c"
#include "hub_usb.h"
#include <stdio.h>
#include <stdlib.h>

static int failures, checks;
#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { \
        failures++; \
        printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
        if (failures > 20) exit(1); \
    } \
} while (0)

static uint32_t seed = 1;
static uint32_t chance(uint32_t n)
{
    seed = seed * 1103515245u + 12345u;
    return (seed >> 16) % n;
}

static uint32_t now_us;
static int miss_one_in;    // tokens core 1 does not catch
static int lose_one_in;    // handshakes the other side does not hear
static bool core0_sleeps;

// ============================================================================
// THE OWNER OF THE HUB: reports and commands, both numbered
// ============================================================================

static uint8_t descriptor[HUB_SLOTS][100];
static uint32_t report_out[HUB_SLOTS], report_in[HUB_SLOTS], outputs_got[HUB_SLOTS], outputs_sent[HUB_SLOTS];
static uint8_t command_reply[HUB_SLOTS][96];
static uint16_t command_reply_len[HUB_SLOTS];
static int configured_count[HUB_SLOTS];
static uint32_t pieces_got[HUB_SLOTS], pieces_sent[HUB_SLOTS];

const uint8_t* hub_usb_descriptor_cb(uint8_t slot, uint8_t type, uint8_t index, uint16_t* len)
{
    // Lengths around the borders of packets
    static const uint16_t lengths[] = { 18, 80, 97, 64, 128, 0 };
    if (index >= 6 || type == 9) return NULL;
    static uint8_t data[HUB_CONTROL_MAX];
    for (int i = 0; i < HUB_CONTROL_MAX; i++) data[i] = (uint8_t)(slot * 50 + type * 7 + index * 31 + i);
    *len = lengths[index];
    (void)descriptor;
    return data;
}

void hub_usb_configured_cb(uint8_t slot)
{
    configured_count[slot]++;
    report_out[slot] = report_in[slot] = outputs_got[slot] = outputs_sent[slot] = 0;
    command_reply_len[slot] = 0;
}

void hub_usb_received_cb(uint8_t slot, uint8_t channel, const uint8_t* data, uint16_t len)
{
    if (channel == HUB_EP1_OUT) {
        uint32_t number;
        memcpy(&number, data, 4);
        CHECK(len >= 17 && number == outputs_got[slot] && data[4] == slot);
        for (int i = 5; i < len; i++) CHECK(data[i] == (uint8_t)(number + (uint32_t)i));
        outputs_got[slot]++;
        return;
    }
    if (channel == HUB_EP2_OUT && !data[0]) {  // a piece of a long command, numbered
        CHECK(data[1] == slot && data[2] == (uint8_t)pieces_got[slot] && len == (pieces_got[slot] & 1 ? 16 : 64));
        pieces_got[slot]++;
        return;
    }
    CHECK(channel == HUB_EP2_OUT && len == 16 && data[1] == slot && !command_reply_len[slot]);
    command_reply_len[slot] = data[0];  // the length it asks for
    for (int i = 0; i < data[0]; i++) command_reply[slot][i] = (uint8_t)(data[2] + i + slot);
}

uint16_t hub_usb_request_cb(uint8_t slot, uint8_t request, uint8_t out[HUB_CONTROL_MAX])
{
    if (request != 3) return 0;
    for (int i = 0; i < HUB_PACKET; i++) out[i] = (uint8_t)(i * 3 + slot);
    return HUB_PACKET;
}

bool hub_usb_accept_cb(uint8_t slot, uint8_t request)
{
    (void)slot;
    return request == 4;
}

static void core0(void)
{
    static bool inside;
    if (inside) return;
    inside = true;
    hub_event_t event;
    // Sometimes it handles only one of several events
    while (hub_sie_event(&event)) {
        hub_usb_event(&event, now_us);
        if (!chance(4)) break;
    }
    hub_usb_task(now_us);
    for (uint8_t slot = HUB_SLOT_RIGHT; slot <= HUB_SLOT_LEFT; slot++) {
        if (hub_usb_can_send(slot, HUB_EP1_IN)) {
            uint8_t report[64];
            memset(report, (uint8_t)(report_out[slot] * 3 + slot), sizeof(report));
            memcpy(report, &report_out[slot], 4);
            CHECK(hub_usb_send(slot, HUB_EP1_IN, report, sizeof(report)));
            report_out[slot]++;
        }
        if (command_reply_len[slot] && hub_usb_can_send(slot, HUB_EP2_IN)) {
            CHECK(hub_usb_send(slot, HUB_EP2_IN, command_reply[slot], command_reply_len[slot]));
            command_reply_len[slot] = 0;
        }
    }
    inside = false;
}

static void maybe_core0(void)
{
    if (!core0_sleeps && !chance(3)) core0();
}

// Core 0 waits for core 1
static void obey(void)
{
    if (!chance(3)) serve(EVERYTHING);
}

// ============================================================================
// THE BUS
// ============================================================================

typedef enum { NOBODY, ACK, NAK, STALL } answer_t;
#define WIRE_SETUP 0xB4  // the bits of the kinds, lowest first
#define WIRE_IN    0x96
#define WIRE_OUT   0x87

static uint8_t mirror(uint8_t v)
{
    uint8_t out = 0;
    for (int i = 0; i < 8; i++) if (v & (1 << i)) out |= (uint8_t)(0x80 >> i);
    return out;
}

// USB names: SETUP 2D, IN 69, OUT E1. The sync pattern ends low with a one.
static uint32_t levels_of(uint8_t pid, uint8_t to)
{
    return hub_wire_levels(pid | (uint32_t)to << 8, 15, 0, 1, 15);
}

static uint32_t bus_tokens;

// One transaction: a token, data and a handshake. For IN data is filled and data1 set.
static answer_t transaction(uint8_t pid, uint8_t to, uint8_t ep, uint8_t* data, uint16_t* len, bool* data1)
{
    bus_tokens++;
    now_us += 10;
    maybe_core0();
    if (!chance(20)) serve(FRAME_WORK);  // a new frame
    // A SETUP and the token after it both missed: then an answer the host has given up before can
    // still go out. Nothing could be done about that without looking between two packets, which
    // makes us miss far more. So that one case is left out here.
    static bool setup_missed;
    bool seen = !miss_one_in || setup_missed || chance((uint32_t)miss_one_in);
    setup_missed = !seen && pid == 0x2D;
    model_has_first = false;
    if (seen) token(levels_of(pid, to) >> (HUB_WIRE_ADDRESS_LEVELS - route->levels), 0);
    bool early = !chance(2);
    if (seen && early) serve(EVERYTHING);  // before the answer or after it
    if (to != model_address) return NOBODY;

    static bool taken[16];  // the DATA number of the last packet of each endpoint
    uint32_t* memory = model_memory;
    uint32_t n = ep * 2u + (pid == 0x69 ? 0 : 1);
    uint32_t* buffer = &memory[0x20 + n];
    uint32_t control = ep ? memory[2 + 2 * (ep - 1) + (pid == 0x69 ? 0 : 1)] : 0;
    uint8_t* bytes = (uint8_t*)memory + (ep ? control & 0xFFC0 : 0x100);
    answer_t answer = NAK;

    if (pid == 0x2D) {
        CHECK(ep == 0 && *len == 8);
        memcpy(memory, data, 8);
        taken[0] = false;
        model_status |= USB_SIE_STATUS_SETUP_REC_BITS;
        model_may_stall = false;
        answer = ACK;
    } else if (ep && !(control & EP_CTRL_ENABLE_BITS)) {
        answer = NOBODY;
    } else if (*buffer & USB_BUF_CTRL_STALL) {
        if (ep || model_may_stall) answer = STALL;
    } else if (!(*buffer & USB_BUF_CTRL_AVAIL)) {
        answer = NAK;
        // The same number as in the last packet it has taken for this endpoint: that is a repeat, our
        // ACK got lost. The controller confirms and drops it. It does not know that we are several
        // devices. Seen on an RP2350: 6 of 6 times, and never when the number was the other one, 79 times
        if (pid == 0xE1 && taken[ep] == *data1) answer = ACK;
    } else if (pid == 0x69) {
        CHECK(*buffer & USB_BUF_CTRL_FULL);
        *len = *buffer & USB_BUF_CTRL_LEN_MASK;
        CHECK(*len <= 64);
        memcpy(data, bytes, *len);
        if (!ep && model_has_first) memcpy(data, model_first, *len < 8 ? *len : 8);
        *data1 = *buffer & USB_BUF_CTRL_DATA1_PID;
        answer = ACK;
        if (lose_one_in && !chance((uint32_t)lose_one_in)) goto answered;  // our ACK is lost: it will send this again
        *buffer &= ~(USB_BUF_CTRL_AVAIL | USB_BUF_CTRL_FULL);
        model_done |= 1u << n;
    } else {
        CHECK(!(*buffer & USB_BUF_CTRL_FULL));
        bool expected = !!(*buffer & USB_BUF_CTRL_DATA1_PID) == *data1;
        answer = ACK;
        if (expected) {  // otherwise it has it already
            taken[ep] = *data1;
            CHECK(*len <= (*buffer & USB_BUF_CTRL_LEN_MASK));
            if (*len) memcpy(bytes, data, *len);
            *buffer = (*buffer & ~(USB_BUF_CTRL_AVAIL | USB_BUF_CTRL_LEN_MASK)) | USB_BUF_CTRL_FULL | *len;
            model_done |= 1u << n;
        }
        if (lose_one_in && !chance((uint32_t)lose_one_in)) answer = NOBODY;
    }
answered:
    if (seen && !early) serve(EVERYTHING);
    return answer;
}

// ============================================================================
// THE HOST
// ============================================================================

typedef struct {
    uint8_t address;
    bool in1, out1, in2, out2, change;  // the next one is DATA1
    bool streaming;
    bool restarted;  // what it has sent last may come again
} host_device_t;
static host_device_t host[HUB_SLOTS];
static uint32_t reports_read[HUB_SLOTS], naks, silences, most_silences;

static void silent(uint32_t* in_a_row)
{
    silences++;
    if (++*in_a_row > most_silences) most_silences = *in_a_row;
}

// The host polls the others all the time
static void poll_reports(void)
{
    static uint32_t in_a_row[HUB_SLOTS];
    for (int s = HUB_SLOT_RIGHT; s <= HUB_SLOT_LEFT; s++) {
        host_device_t* h = &host[s];
        if (!h->streaming || chance(2)) continue;
        uint8_t data[64];
        uint16_t len;
        bool data1;
        answer_t a = transaction(0x69, h->address, 1, data, &len, &data1);
        if (a == NOBODY) silent(&in_a_row[s]);
        else in_a_row[s] = 0;
        CHECK(a != STALL);
        if (a != ACK || data1 != h->in1) continue;  // nothing, or the same once more
        h->in1 = !h->in1;
        uint32_t number;
        memcpy(&number, data, 4);
        bool again = h->restarted && lose_one_in && number + 1 == report_in[s];
        h->restarted = false;
        CHECK(len == 64 && (again || number == report_in[s]));
        for (int i = 4; i < 64; i++) CHECK(data[i] == (uint8_t)(number * 3 + (uint32_t)s));
        report_in[s] = number + 1;
        reports_read[s]++;
    }
}

static answer_t until_answered(uint8_t pid, uint8_t to, uint8_t ep, uint8_t* data, uint16_t* len, bool* data1)
{
    uint32_t in_a_row = 0;
    for (int i = 0; i < 20000; i++) {
        uint16_t size = *len;
        answer_t a = transaction(pid, to, ep, data, &size, data1);
        if (a == ACK || a == STALL) {
            *len = size;
            return a;
        }
        if (a == NAK) {
            naks++;
            in_a_row = 0;
        } else {
            silent(&in_a_row);
        }
        poll_reports();
    }
    CHECK(!"no answer");
    exit(1);
}

// Returns the length or -1 for a refusal
static int control(uint8_t to, uint8_t type, uint8_t request, uint16_t value, uint16_t index, uint16_t length, uint8_t* data)
{
    uint8_t setup[8] = { type, request, (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)index, (uint8_t)(index >> 8),
                         (uint8_t)length, (uint8_t)(length >> 8) };
    uint16_t len = 8;
    bool data1 = false;
    CHECK(until_answered(0x2D, to, 0, setup, &len, &data1) == ACK);
    int got = 0;
    bool expect1 = true;
    if (length && (type & 0x80)) {
        for (;;) {
            uint8_t packet[64];
            len = 0;
            if (until_answered(0x69, to, 0, packet, &len, &data1) == STALL) return -1;
            if (data1 != expect1) continue;  // it has not heard our ACK
            expect1 = !expect1;
            CHECK(got + len <= length);
            memcpy(data + got, packet, len);
            got += len;
            if (len < 64 || got == length) break;
        }
        len = 0;
        data1 = true;
        if (until_answered(0xE1, to, 0, NULL, &len, &data1) == STALL) return -1;
        return got;
    }
    while (got < length) {
        len = (uint16_t)(length - got > 64 ? 64 : length - got);
        data1 = expect1;
        if (until_answered(0xE1, to, 0, data + got, &len, &data1) == STALL) return -1;
        expect1 = !expect1;
        got += len;
    }
    uint8_t packet[64];
    len = 0;
    if (until_answered(0x69, to, 0, packet, &len, &data1) == STALL) return -1;
    CHECK(len == 0 && data1);
    return got;
}

static void bus_reset_by_host(void)
{
    model_address = 0;
    model_status |= USB_SIE_STATUS_BUS_RESET_BITS;
    model_done = 0;
    memset(host, 0, sizeof(host));
    now_us += 10000;
}

static uint8_t data[256];

// Time for both cores to do everything there is
static void settle(void)
{
    for (int i = 0; i < 60; i++) {
        serve(EVERYTHING);
        core0();
    }
}

// A SETUP that is not waited for
static answer_t knock(uint8_t address)
{
    uint8_t setup[8] = { 0x80, 6, 0, 1, 0, 0, 18, 0 };
    uint16_t len = 8;
    bool data1 = false;
    int miss = miss_one_in;
    miss_one_in = 0;
    answer_t a = transaction(0x2D, address, 0, setup, &len, &data1);
    miss_one_in = miss;
    return a;
}

// When a device does not hear that the host has got the last packet of this one request, it
// keeps its old address. Every device has that problem, and hosts try again.
static void set_address(uint8_t address)
{
    int lose = lose_one_in;
    lose_one_in = 0;
    CHECK(control(0, 0x00, 5, address, 0, 0, NULL) == 0);
    lose_one_in = lose;
    if (chance(2)) {
        settle();
        return;
    }
    // Core 0 may have no time now, but the host uses the address after two milliseconds
    core0_sleeps = true;
    serve(FRAME_WORK);
    CHECK(knock(0) == NOBODY && knock(address) == ACK);
    core0_sleeps = false;
}

static void enumerate_hub(uint8_t address)
{
    CHECK(control(0, 0x80, 6, 0x0100, 0, 64, data) == 18 && data[8] == 0x7E && data[10] == 0x68 && data[4] == 9);
    set_address(address);
    CHECK(control(address, 0x80, 6, 0x0100, 0, 18, data) == 18);
    CHECK(control(address, 0x80, 6, 0x0200, 0, 9, data) == 9 && data[2] == 25);
    CHECK(control(address, 0x80, 6, 0x0200, 0, 255, data) == 25 && data[20] == 0x8F);
    CHECK(control(address, 0x80, 6, 0x0302, 0x0409, 255, data) == 48 && data[2] == 'J' && data[46] == 'p');
    CHECK(control(address, 0x80, 6, 0x0600, 0, 10, data) == -1);
    CHECK(control(address, 0x00, 9, 1, 0, 0, NULL) == 0);
    CHECK(control(address, 0x80, 8, 0, 0, 1, data) == 1 && data[0] == 1);
    CHECK(control(address, 0xA0, 6, 0x2900, 0, 71, data) == 9 && data[2] == 2);
    CHECK(control(address, 0x80, 0, 0, 0, 2, data) == 2 && data[0] == 1);
    // May it wake the host? Only a device that says so in its configuration can be asked
    CHECK(!hub_usb_may_wake(HUB_SLOT_HUB));
    CHECK(control(address, 0x00, 3, 1, 0, 0, data) == (HUB_CAN_WAKE ? 0 : -1));
    CHECK(hub_usb_may_wake(HUB_SLOT_HUB) == (HUB_CAN_WAKE != 0) && !hub_usb_may_wake(HUB_SLOT_RIGHT));
    CHECK(control(address, 0x80, 0, 0, 0, 2, data) == 2 && data[0] == (HUB_CAN_WAKE ? 3 : 1));
    CHECK(control(address, 0x00, 3, 2, 0, 0, data) == -1);
    CHECK(control(address, 0x00, 1, 1, 0, 0, data) == (HUB_CAN_WAKE ? 0 : -1));
    CHECK(!hub_usb_may_wake(HUB_SLOT_HUB) && control(address, 0x80, 0, 0, 0, 2, data) == 2 && data[0] == 1);
    CHECK(control(address, 0xA0, 0, 0, 0, 4, data) == 4 && !data[0] && !data[2]);
    host[HUB_SLOT_HUB] = (host_device_t){ .address = address };
}

static uint8_t read_changes(void)
{
    uint8_t change[64];
    uint16_t len = 0;
    bool data1;
    do {
        CHECK(until_answered(0x69, host[0].address, 15, change, &len, &data1) == ACK);
    } while (data1 != host[0].change);
    host[0].change = !data1;
    CHECK(len == 1);
    return change[0];
}

static uint32_t port_status(int port)
{
    CHECK(control(host[0].address, 0xA3, 0, 0, (uint16_t)port, 4, data) == 4);
    return (uint32_t)(data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24);
}

static void enumerate_half(int port, uint8_t address)
{
    uint8_t hub = host[0].address;
    host[port] = (host_device_t){ 0 };
    uint32_t reset_us = now_us;
    CHECK(control(hub, 0x23, 3, 4, (uint16_t)port, 0, NULL) == 0);  // reset
    while (!(port_status(port) & 0x00100000)) poll_reports();
    CHECK(now_us - reset_us >= 10000);
    CHECK((port_status(port) & 0xFFFF) == 0x0103);  // power, enabled, connected, full speed
    CHECK(control(hub, 0x23, 1, 20, (uint16_t)port, 0, NULL) == 0);
    CHECK(!(port_status(port) & 0x00100000));

    int length = control(0, 0x80, 6, 0x0100, 0, 64, data);
    CHECK(length == 18 && data[0] == (uint8_t)(port * 50 + 7));
    set_address(address);
    static const int lengths[] = { 18, 80, 97, 64, 128, 0 };
    for (int i = 0; i < 6; i++) {
        CHECK(control(address, 0x80, 6, (uint16_t)(0x0200 | i), 0, 255, data) == lengths[i]);
        for (int k = 0; k < lengths[i]; k++) CHECK(data[k] == (uint8_t)(port * 50 + 14 + i * 31 + k));
        if (lengths[i]) CHECK(control(address, 0x80, 6, (uint16_t)(0x0200 | i), 0, (uint16_t)lengths[i], data) == lengths[i]);
    }
    CHECK(control(address, 0x81, 6, 0x2202, 0, 97, data) == 97);
    CHECK(control(address, 0x80, 6, 0x0900, 0, 255, data) == -1);
    CHECK(control(address, 0x00, 9, 1, 0, 0, NULL) == 0);
    host[port] = (host_device_t){ .address = address, .streaming = true };
    CHECK(control(address, 0x21, 10, 0, 0, 0, NULL) == 0);           // SET_IDLE
    CHECK(control(address, 0xA1, 1, 0x0108, 0, 64, data) == -1);     // GET_REPORT is not offered
    CHECK(control(address, 0xC0, 3, 0, 0, 64, data) == 64 && data[1] == 3 + port);
    CHECK(control(address, 0xC0, 9, 0, 0, 64, data) == -1);
    CHECK(control(address, 0x40, 4, 0, 0, 0, NULL) == 0);
    CHECK(control(address, 0x40, 4, 0, 0, 100, data) == 100);
    CHECK(control(address, 0x40, 5, 0, 0, 0, NULL) == -1);
}

static void output(int s)
{
    host_device_t* h = &host[s];
    // This endpoint is asked once in a frame, so at least one frame has begun since the last time.
    // So many may wait for core 0. One more can get lost: that is vibration, and late anyway.
    for (int i = 0; outputs_sent[s] - outputs_got[s] >= HUB_PLACES && i < 1000; i++) core0();
    serve(FRAME_WORK);
    uint8_t report[64];
    uint16_t len = (uint16_t)(chance(2) ? 64 : 17);
    uint32_t number = outputs_sent[s]++;
    memcpy(report, &number, 4);
    report[4] = (uint8_t)s;
    for (int i = 5; i < 64; i++) report[i] = (uint8_t)(number + (uint32_t)i);
    CHECK(until_answered(0xE1, h->address, 1, report, &len, &h->out1) == ACK);
    h->out1 = !h->out1;
}

static void command(int s)
{
    host_device_t* h = &host[s];
    uint8_t request[16] = { (uint8_t)(8 + chance(89)), (uint8_t)s, (uint8_t)chance(256) }, packet[64];
    uint16_t len = 16;
    CHECK(until_answered(0xE1, h->address, 2, request, &len, &h->out2) == ACK);
    h->out2 = !h->out2;
    int got = 0;
    while (got < request[0]) {
        bool data1;
        len = 0;
        CHECK(until_answered(0x69, h->address, 2, packet, &len, &data1) == ACK);
        if (data1 != h->in2) continue;
        h->in2 = !h->in2;
        CHECK(len == (request[0] - got > 64 ? 64 : request[0] - got));
        for (int i = 0; i < len; i++) CHECK(packet[i] == (uint8_t)(request[2] + got + i + s));
        got += len;
    }
}

static void piece(int s)
{
    host_device_t* h = &host[s];
    uint8_t data[64] = { 0, (uint8_t)s, (uint8_t)pieces_sent[s] };
    uint16_t len = pieces_sent[s]++ & 1 ? 16 : 64;
    CHECK(until_answered(0xE1, h->address, 2, data, &len, &h->out2) == ACK);
    h->out2 = !h->out2;
}

static void enumerate(uint8_t hub, uint8_t right, uint8_t left)
{
    bus_reset_by_host();
    if (chance(2)) settle();
    else serve(EVERYTHING);  // the host waits only until somebody answers
    enumerate_hub(hub);
    for (uint16_t port = 1; port <= 2; port++) CHECK(control(hub, 0x23, 3, 8, port, 0, NULL) == 0);
    uint8_t changed = 0;
    while (changed != 6) changed |= read_changes();
    for (int port = 1; port <= 2; port++) {
        CHECK(port_status(port) == 0x00010101);
        CHECK(control(hub, 0x23, 1, 16, (uint16_t)port, 0, NULL) == 0);
        CHECK(port_status(port) == 0x00000101);
        enumerate_half(port, port == 1 ? right : left);
    }
}

// ============================================================================
// TESTS
// ============================================================================

static void test_wire(void)
{
    // The kinds as the USB specification writes them, sent after the sync pattern
    CHECK(hub_wire_levels(0xE1, 8, 0, 1, 8) == HUB_WIRE_OUT);
    CHECK(hub_wire_levels(0x69, 8, 0, 1, 8) == HUB_WIRE_IN);
    CHECK(hub_wire_levels(0x2D, 8, 0, 1, 8) == HUB_WIRE_SETUP);
    CHECK(hub_wire_levels(0xA5, 8, 0, 1, 8) == HUB_WIRE_SOF);
    CHECK(hub_wire_levels(0xC3, 8, 0, 1, 8) == HUB_WIRE_DATA0);
    CHECK(hub_wire_levels(0x4B, 8, 0, 1, 8) == HUB_WIRE_DATA1);
    CHECK(hub_wire_levels(0xD2, 8, 0, 1, 8) == HUB_WIRE_ACK);
    CHECK(hub_wire_levels(0x5A, 8, 0, 1, 8) == HUB_WIRE_NAK);
    CHECK(hub_wire_levels(0x1E, 8, 0, 1, 8) == HUB_WIRE_STALL);
    CHECK(hub_wire_levels(0x80, 8, 1, 0, 8) == 0x54);  // the sync pattern itself
    CHECK(hub_wire_levels(0x7F, 7, 0, 0, 7) == 0x01);  // six ones, then the extra change

    static const uint8_t pids[3] = { 0xE1, 0x69, 0x2D };
    uint32_t apart = 0, together = 0;
    for (int a = 0; a < 128; a++) {
        for (int b = 0; b < 128; b++) {
            if (a == b) continue;
            hub_route_t r;
            hub_route_build(&r, (uint8_t[HUB_SLOTS]){ (uint8_t)a, HUB_NO_ADDRESS, (uint8_t)b });
            for (int k = 0; k < 3; k++) {
                uint32_t la = levels_of(pids[k], (uint8_t)a), lb = levels_of(pids[k], (uint8_t)b);
                uint8_t sa = r.slot[k != 0][(la & 127) >> (7 - r.levels)], sb = r.slot[k != 0][(lb & 127) >> (7 - r.levels)];
                if ((la & 127) == (lb & 127)) {
                    CHECK(sa == HUB_NO_SLOT && (a ^ b) == 64);
                    together++;
                } else {
                    CHECK(sa == HUB_SLOT_HUB && sb == HUB_SLOT_LEFT);
                    apart++;
                }
            }
        }
    }
    printf("hub: %u pairs of addresses told apart, %u not\n", apart, together);

    // Three addresses in a row, as a host usually gives them, take two levels or a few more
    uint32_t sum = 0;
    for (int a = 1; a < 126; a++) {
        hub_route_t r;
        hub_route_build(&r, (uint8_t[HUB_SLOTS]){ (uint8_t)a, (uint8_t)(a + 1), (uint8_t)(a + 2) });
        CHECK(r.levels >= 2 && r.levels <= 7);
        sum += r.levels;
        for (int k = 0; k < 3; k++) {
            for (int s = 0; s < HUB_SLOTS; s++) {
                uint32_t l = levels_of(pids[k], (uint8_t)(a + s)) & 127;
                CHECK(r.slot[k != 0][l >> (7 - r.levels)] == s);
            }
        }
    }
    CHECK(sum < 125 * 3);
    hub_route_t r;
    hub_route_build(&r, (uint8_t[HUB_SLOTS]){ 5, 6, 7 });
    CHECK(r.levels == 2);
    hub_route_build(&r, (uint8_t[HUB_SLOTS]){ 0, HUB_NO_ADDRESS, HUB_NO_ADDRESS });
    CHECK(r.levels == 1);
}

static void test_life(int miss, int lose, uint32_t first_seed)
{
    seed = first_seed;
    miss_one_in = lose_one_in = 0;
    enumerate(5, 6, 7);  // in peace
    miss_one_in = miss;
    lose_one_in = lose;
    int before = failures;
    for (int round = 0; round < 6; round++) {
        uint8_t hub = (uint8_t)(1 + chance(30)), right = (uint8_t)(31 + chance(30)), left = (uint8_t)(62 + chance(3));
        enumerate(hub, right, left);
        uint32_t read_before[HUB_SLOTS];
        memcpy(read_before, reports_read, sizeof(read_before));
        for (int i = 0; i < 1500; i++) {
            int s = 1 + (int)chance(2);
            switch (chance(8)) {
                case 0: {
                    // Now and then a token for somebody else: nobody answers and nothing changes
                    uint8_t stranger = (uint8_t)chance(128), packet[64];
                    uint16_t none = 0;
                    bool data1 = false;
                    if (stranger && stranger != hub && stranger != right && stranger != left)
                        CHECK(transaction(0x69, stranger, 1, packet, &none, &data1) == NOBODY);
                    output(s);
                    break;
                }
                case 1: command(s); break;
                case 2: CHECK(port_status(s) == 0x00000103); break;
                case 3: CHECK(control(host[s].address, 0xC0, 3, 0, 0, 64, data) == 64 && data[2] == 6 + s); break;
                case 4: {  // the host gives up in the middle
                    uint8_t setup[8] = { 0x80, 6, 2, 2, 0, 0, 255, 0 };
                    uint16_t len = 8;
                    bool data1 = false;
                    until_answered(0x2D, host[s].address, 0, setup, &len, &data1);
                    for (uint32_t k = chance(4); k; k--) {
                        uint8_t packet[64];
                        transaction(0x69, host[s].address, 0, packet, &len, &data1);
                    }
                    break;
                }
                default: poll_reports(); break;
            }
            if (!chance(700)) {  // the endpoint starts over with DATA0
                host[s].streaming = false;  // a host asks an endpoint for nothing while it does this
                CHECK(control(host[s].address, 0x02, 1, 0, 0x81, 0, NULL) == 0);
                host[s].in1 = false;
                host[s].streaming = host[s].restarted = true;
                CHECK(control(host[s].address, 0x02, 1, 0, 0x02, 0, NULL) == 0);
                host[s].out2 = false;
            }
            if (!chance(900)) {
                CHECK(control(host[s].address, 0x02, 3, 0, 0x82, 0, NULL) == 0);
                CHECK(control(host[s].address, 0x82, 0, 0, 0x82, 2, data) == 2 && data[0] == 1);
                uint8_t packet[64];
                uint16_t len = 0;
                bool data1;
                CHECK(until_answered(0x69, host[s].address, 2, packet, &len, &data1) == STALL);
                CHECK(control(host[s].address, 0x02, 1, 0, 0x82, 0, NULL) == 0);
                host[s].in2 = false;
            }
            if (!chance(1200)) enumerate_half(s, host[s].address ? host[s].address : 9);
        }
        settle();
        for (int s = 1; s <= 2; s++) {
            CHECK(outputs_got[s] == outputs_sent[s]);
            CHECK(reports_read[s] > read_before[s] + 500);
        }
    }
    CHECK(!hub_sie_failed());
    if (failures != before) printf("hub: one token in %d missed, one answer in %d lost, seed %u\n", miss, lose, first_seed);
}

static void test_core0_asleep(void)
{
    // Writing settings stops core 0 for long: the reports stop, nothing else happens
    miss_one_in = lose_one_in = 0;
    seed = 77;
    enumerate(3, 4, 5);
    core0_sleeps = true;
    uint32_t before = silences;
    uint8_t packet[64];
    uint16_t len;
    bool data1;
    for (int i = 0; i < 20000; i++) {
        for (int s = 1; s <= 2; s++) {
            answer_t a = transaction(0x69, host[s].address, 1, packet, &len, &data1);
            CHECK(a == NAK || (a == ACK && i < 3));
            if (a == ACK) {
                host[s].in1 = !data1;
                report_in[s]++;
            }
        }
        CHECK(transaction(0x69, host[0].address, 15, packet, &len, &data1) == NAK || !i);
    }
    CHECK(silences == before);
    core0_sleeps = false;
    for (int i = 0; i < 3000; i++) poll_reports();
    CHECK(!hub_sie_failed());
}

// The host resets the bus while core 0 has no time: the old addresses must not get in the way
static void test_reset_unnoticed(void)
{
    miss_one_in = lose_one_in = 0;
    for (uint32_t s = 1; s <= 300; s++) {
        seed = s * 7919;
        uint8_t hub = (uint8_t)(1 + chance(9)), right = (uint8_t)(hub + 1 + chance(3)), left = (uint8_t)(right + 1 + chance(3));
        enumerate(hub, right, left);
        for (int i = chance(60); i; i--) poll_reports();
        if (chance(2)) output(1);
        core0_sleeps = true;
        bus_reset_by_host();
        serve(EVERYTHING);
        for (int i = 0; i < 20; i++) {
            CHECK(knock(0) == ACK);
            CHECK(knock(hub) == NOBODY && knock(right) == NOBODY && knock(left) == NOBODY);
        }
        core0_sleeps = false;
    }
    enumerate(3, 4, 5);
    for (int i = 0; i < 100; i++) poll_reports();
    CHECK(!hub_sie_failed());
}

// The host does not get through with one half and gives it up at address 0: the other one works
static void test_half_given_up(void)
{
    enumerate(3, 4, 5);
    host[1].streaming = host[2].streaming = false;
    for (int port = 1; port <= 2; port++) {
        CHECK(control(3, 0x23, 3, 4, (uint16_t)port, 0, NULL) == 0);
        while (!(port_status(port) & 0x00100000)) {}
        CHECK(control(3, 0x23, 1, 20, (uint16_t)port, 0, NULL) == 0);
        CHECK(control(0, 0x80, 6, 0x0100, 0, 18, data) == 18 && data[0] == (uint8_t)(port * 50 + 7));
        enumerate_half(3 - port, (uint8_t)(7 + port));
        CHECK((port_status(port) & 0xFFFF) == 0x0101);  // connected, not enabled
        for (int i = 0; i < 100; i++) poll_reports();
        command(3 - port);
        host[3 - port].streaming = false;
    }
}

// After SET_INTERFACE both sides start with DATA0 again
static void test_set_interface(void)
{
    for (int i = 0; i < 40; i++) {
        seed = 1000 + (uint32_t)i;
        if (!(i % 10)) enumerate(3, 4, 5);
        int s = 1 + (int)chance(2);
        for (uint32_t k = chance(4); k; k--) command(s);
        for (uint32_t k = chance(4); k; k--) output(s);
        settle();
        uint16_t interface = (uint16_t)chance(2);
        host[s].streaming = false;  // a report that is lost now is no mistake of ours
        CHECK(control(host[s].address, 0x01, 11, 0, interface, 0, NULL) == 0);
        if (interface) host[s].in2 = host[s].out2 = false;
        else host[s].in1 = host[s].out1 = false;
        host[s].streaming = true;
        for (int k = 0; k < 20; k++) poll_reports();
        command(s);
        output(s);
        settle();
        CHECK(outputs_got[s] == outputs_sent[s]);
    }
    CHECK(control(4, 0x01, 11, 1, 0, 0, NULL) == -1 && control(4, 0x01, 11, 0, 2, 0, NULL) == -1);
    CHECK(control(3, 0x01, 11, 0, 0, 0, NULL) == 0);
    host[0].change = false;
}

// Commands of two packets for both halves at the same time, in every order. One half's packet must
// not be taken for a repeat of the other one's
static void test_long_commands(int lose)
{
    miss_one_in = lose_one_in = 0;
    seed = 4711 + (uint32_t)lose;
    enumerate(3, 4, 5);
    lose_one_in = lose;
    for (int i = 0; i < 6000; i++) {
        if (!chance(3)) command(1 + (int)chance(2));  // that changes who is at which number
        settle();
        core0_sleeps = chance(2);  // so many packets are taken without it
        uint8_t left[HUB_SLOTS] = { 0, HUB_PLACES, HUB_PLACES };
        while (left[1] + left[2]) {
            int s = 1 + (int)chance(2);
            if (!left[s]) continue;
            left[s]--;
            piece(s);
            for (uint32_t n = chance(3); n; n--) poll_reports();
        }
        core0_sleeps = false;
        settle();  // the host waits for the replies
        CHECK(pieces_got[1] == pieces_sent[1] && pieces_got[2] == pieces_sent[2]);
    }
    lose_one_in = 0;
    CHECK(!hub_sie_failed());
}

// Every event there is, not only the first few
static void core0_all(void)
{
    for (int i = 0; i < 60; i++) core0();
}

static void test_unplugged(void)
{
    enumerate(3, 4, 5);
    settle();
    model_status |= USB_SIE_STATUS_SUSPENDED_BITS;
    serve(EVERYTHING);
    core0_all();
    CHECK(hub_usb_suspended());
    model_status |= USB_SIE_STATUS_RESUME_BITS;
    serve(EVERYTHING);
    core0_all();
    CHECK(!hub_usb_suspended());
    model_status |= USB_SIE_STATUS_SUSPENDED_BITS;
    serve(EVERYTHING);
    core0_all();
    CHECK(hub_usb_suspended());
    CHECK(control(3, 0x80, 0, 0, 0, 2, data) == 2 && !hub_usb_suspended());
    model_status |= USB_SIE_STATUS_SUSPENDED_BITS;
    serve(EVERYTHING);
    core0_all();
    CHECK(hub_usb_suspended());  // after our own signal the host may only go on with the reports
    for (int i = 0; i < 20; i++) poll_reports();
    settle();
    CHECK(!hub_usb_suspended());

    // The host switches a port off and on
    CHECK(control(3, 0x23, 1, 8, 2, 0, NULL) == 0);
    host[2].streaming = false;
    CHECK(!hub_usb_configured(HUB_SLOT_LEFT) && hub_usb_configured(HUB_SLOT_RIGHT));
    uint8_t packet[64];
    uint16_t len = 0;
    bool data1;
    CHECK(transaction(0x69, 5, 1, packet, &len, &data1) == NOBODY);
    CHECK(control(3, 0x23, 3, 8, 2, 0, NULL) == 0);
    while (!(port_status(2) & 1)) {}
    enumerate_half(2, 8);
    for (int i = 0; i < 100; i++) poll_reports();
    for (int i = 0; i < 20; i++) command(2);

    CHECK(control(3, 0x23, 3, 99, 1, 0, NULL) == -1);
    CHECK(control(3, 0x23, 3, 8, 3, 0, NULL) == -1);
}

int main(void)
{
    (void)mirror;
    test_wire();
    ready = true;
    hub_route_build(&routes[ROUTE_START], (uint8_t[HUB_SLOTS]){ 0, HUB_NO_ADDRESS, HUB_NO_ADDRESS });
    route = &routes[ROUTE_START];
    pipes_of = NONE;
    hub_usb_init();

    for (uint32_t s = 1; s <= 12; s++) test_life(0, 0, s);
    CHECK(silences == 0);  // whoever is asked answers, whatever core 0 does
    for (uint32_t s = 1; s <= 12; s++) test_life(0, 40, 100 + s);
    for (uint32_t s = 1; s <= 12; s++) test_life(50, 40, 200 + s);
    test_core0_asleep();
    test_reset_unnoticed();
    test_half_given_up();
    test_set_interface();
    test_long_commands(0);
    test_long_commands(40);
    test_unplugged();
    printf("hub: %u tokens, %u reports right, %u left, %d checks, %d failed\n",
           bus_tokens, reports_read[1], reports_read[2], checks, failures);
    return failures != 0;
}
