// test_joycon2_pipe.c - PC tests for src/usb/usbd/joycon2/joycon2_pipe.c
// SPDX-License-Identifier: Apache-2.0
// Run: make -C tests

#include "joycon2_pipe.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;
#define CHECK(condition) do { \
    checks++; \
    if (!(condition)) { \
        failures++; \
        printf("%s:%d: %s\n", __FILE__, __LINE__, #condition); \
    } \
} while (0)

static joycon2_pipe_t pipe;

// Sends a command as a host does, in packets. Returns how many commands came out and checks the last one.
static int send(const uint8_t* command, uint16_t len)
{
    int out = 0;
    for (uint16_t at = 0; at < len; at = (uint16_t)(at + 64)) {
        uint8_t* packet = malloc(64);  // reading behind it would be noticed
        uint16_t part = (uint16_t)(len - at > 64 ? 64 : len - at);
        memcpy(packet, &command[at], part);
        uint16_t got = joycon2_pipe_packet(&pipe, packet, part);
        free(packet);
        if (!got) continue;
        out++;
        CHECK(got == len && !memcmp(pipe.command, command, len));
        CHECK(at + part == len);
    }
    return out;
}

static void test_lengths(void)
{
    uint8_t command[8 + 255];
    for (unsigned i = 0; i < sizeof(command); i++) command[i] = (uint8_t)(i * 7 + 1);
    joycon2_pipe_reset(&pipe);
    for (int round = 0; round < 3; round++) {
        for (int data = 0; data <= 255; data++) {
            command[5] = (uint8_t)data;
            CHECK(send(command, (uint16_t)(8 + data)) == 1);
        }
    }
    CHECK(send(command, 4) == 1);  // only the first half of a header: up to joycon2_command()
}

// The header promises more than comes: the short packet is the end, and the next command is whole again
static void test_too_short(void)
{
    uint8_t command[80] = { 0x02, 0x91, 0x00, 0x05, 0x00, 200 };
    joycon2_pipe_reset(&pipe);
    CHECK(send(command, 80) == 1);
    CHECK(send(command, 20) == 1);
    command[5] = 0;
    CHECK(send(command, 8) == 1);
    // ... or never: the host sets the interface up again
    command[5] = 72;
    CHECK(!joycon2_pipe_packet(&pipe, command, 64));
    joycon2_pipe_reset(&pipe);
    command[5] = 0;
    CHECK(send(command, 8) == 1);
}

static void test_replies(void)
{
    const uint8_t* reply = NULL;
    joycon2_pipe_reset(&pipe);
    CHECK(!joycon2_pipe_next(&pipe, &reply));
    joycon2_pipe_sent(&pipe);  // nothing there, nothing happens
    unsigned in = 0, out = 0;
    srand(1);
    for (int i = 0; i < 20000; i++) {
        if (rand() % 2) {
            uint8_t* to = joycon2_pipe_reply(&pipe);
            CHECK(!to == (in - out == JOYCON2_REPLIES));
            if (!to) {
                joycon2_pipe_replied(&pipe, 5);  // does nothing
            } else {
                memset(to, (uint8_t)in, JOYCON2_REPLY_MAX);
                if (rand() % 8 == 0) {
                    joycon2_pipe_replied(&pipe, 0);  // this command has no reply
                } else {
                    joycon2_pipe_replied(&pipe, (uint16_t)(1 + in % JOYCON2_REPLY_MAX));
                    in++;
                }
            }
        }
        uint16_t len = joycon2_pipe_next(&pipe, &reply);
        CHECK(!len == (in == out));
        if (!len) continue;
        CHECK(len == 1 + out % JOYCON2_REPLY_MAX && reply[0] == (uint8_t)out && reply[len - 1] == (uint8_t)out);
        if (rand() % 2) continue;
        joycon2_pipe_sent(&pipe);
        out++;
    }
    CHECK(in > 5000);
    joycon2_pipe_reset(&pipe);
    CHECK(!joycon2_pipe_next(&pipe, &reply));
}

// Two commands at once, one of them long: both get their replies, in this order
static void test_with_protocol(void)
{
    static const uint8_t address[6] = { 1, 2, 3, 4, 5, 6 };
    joycon2_t joycon = { 0 };
    joycon2_init_half(&joycon, address, true);
    joycon2_pipe_reset(&pipe);
    uint8_t write[80] = { 0x02, 0x91, 0x00, 0x05, 0x00, 72, 0, 0, 0x40, 0x7E, 0, 0, 0x00, 0xC0, 0x1F, 0x00 };
    uint8_t version[8] = { 0x10, 0x91, 0x00, 0x01 };
    memset(&write[64], 0x91, 16);  // looks like nothing known, and must not be taken for a command
    for (int i = 0; i < 2; i++) {
        CHECK(send(write, 80) == 1);
        joycon2_pipe_replied(&pipe, joycon2_command(&joycon, pipe.command, 80, joycon2_pipe_reply(&pipe)));
        CHECK(send(version, 8) == 1);
        joycon2_pipe_replied(&pipe, joycon2_command(&joycon, pipe.command, 8, joycon2_pipe_reply(&pipe)));
    }
    for (int i = 0; i < 4; i++) {
        const uint8_t* reply = NULL;
        uint16_t len = joycon2_pipe_next(&pipe, &reply);
        CHECK(i & 1 ? len == 20 && reply[0] == 0x10 && reply[3] == 0x01
                    : len == 16 && reply[0] == 0x02 && reply[3] == 0x05 && reply[13] == 0xC0 && reply[14] == 0x1F);
        joycon2_pipe_sent(&pipe);
    }
}

int main(void)
{
    test_lengths();
    test_too_short();
    test_replies();
    test_with_protocol();
    printf("joycon2_pipe: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
