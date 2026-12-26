// joycon2_pipe.c - commands and replies on the bulk interface of a Joy-Con 2 (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "joycon2_pipe.h"
#include <string.h>

#define HEADER_LEN 8
#define LENGTH_AT  5  // how much follows the header

void joycon2_pipe_reset(joycon2_pipe_t* p)
{
    p->have = p->want = 0;
    p->first = p->waiting = 0;
}

uint16_t joycon2_pipe_packet(joycon2_pipe_t* p, const uint8_t* data, uint16_t len)
{
    if (len > JOYCON2_PACKET) len = JOYCON2_PACKET;
    if (!p->have) p->want = len < HEADER_LEN ? len : (uint16_t)(HEADER_LEN + data[LENGTH_AT]);
    memcpy(&p->command[p->have], data, len);
    p->have = (uint16_t)(p->have + len);
    // A packet that is not full is the last one, whatever the header says
    if (len == JOYCON2_PACKET && p->have < p->want) return 0;
    uint16_t all = p->have;
    p->have = p->want = 0;
    return all;
}

uint8_t* joycon2_pipe_reply(joycon2_pipe_t* p)
{
    return p->waiting == JOYCON2_REPLIES ? NULL : p->replies[(p->first + p->waiting) % JOYCON2_REPLIES];
}

void joycon2_pipe_replied(joycon2_pipe_t* p, uint16_t len)
{
    if (!len || p->waiting == JOYCON2_REPLIES) return;
    p->reply_len[(p->first + p->waiting) % JOYCON2_REPLIES] = len;
    p->waiting++;
}

uint16_t joycon2_pipe_next(const joycon2_pipe_t* p, const uint8_t** reply)
{
    if (!p->waiting) return 0;
    *reply = p->replies[p->first];
    return p->reply_len[p->first];
}

void joycon2_pipe_sent(joycon2_pipe_t* p)
{
    if (!p->waiting) return;
    p->first = (uint8_t)((p->first + 1) % JOYCON2_REPLIES);
    p->waiting--;
}
