// joycon2_pipe.h - commands and replies on the bulk interface of a Joy-Con 2
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic, tested on a PC: tests/test_joycon2_pipe.c.
//
// A command can be longer than a packet: writing to the flash takes 80 bytes. Its header says how
// much is to come (byte 5, github.com/ndeadly/switch2_controller_research). And the host may send
// the next command before it has fetched the reply to the last one: none of them may be lost.

#ifndef JOYCON2_PIPE_H
#define JOYCON2_PIPE_H

#include "joycon2_proto.h"

#define JOYCON2_PACKET       64
#define JOYCON2_LONG_COMMAND (8 + 255)
#define JOYCON2_REPLIES      4   // that can wait

typedef struct {
    uint8_t  command[JOYCON2_LONG_COMMAND + JOYCON2_PACKET];
    uint16_t have, want;         // 0 = nothing begun
    uint8_t  replies[JOYCON2_REPLIES][JOYCON2_REPLY_MAX];
    uint16_t reply_len[JOYCON2_REPLIES];
    uint8_t  first, waiting;
} joycon2_pipe_t;

// The host starts over
void joycon2_pipe_reset(joycon2_pipe_t* p);

// A packet from the host. Returns the length of the command in p->command when it is complete, else 0.
uint16_t joycon2_pipe_packet(joycon2_pipe_t* p, const uint8_t* data, uint16_t len);

// Where the next reply may be written, NULL = too many wait. It counts after joycon2_pipe_replied().
uint8_t* joycon2_pipe_reply(joycon2_pipe_t* p);
void     joycon2_pipe_replied(joycon2_pipe_t* p, uint16_t len);

// The oldest reply that waits, its length, 0 = none
uint16_t joycon2_pipe_next(const joycon2_pipe_t* p, const uint8_t** reply);
void     joycon2_pipe_sent(joycon2_pipe_t* p);

#endif // JOYCON2_PIPE_H
