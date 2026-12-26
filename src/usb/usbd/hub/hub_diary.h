// hub_diary.h - what happened between the console and the pair, kept in the flash
// SPDX-License-Identifier: Apache-2.0
//
// Only for builds with CONFIG_JOYCON2_PAIR_DIARY. Nobody can watch the board at a console, so
// it writes down what the console asks for, when the bus goes to sleep, and what the board
// tried. Every start of the board has a page of its own, and the last eight are kept. A PC
// reads them as USB strings, see hub_diary_text(). Keys of a pairing are never written down.

#ifndef HUB_DIARY_H
#define HUB_DIARY_H

#ifdef CONFIG_JOYCON2_PAIR_DIARY

#include <stdbool.h>
#include <stdint.h>

// Kinds: from the host R reset, Z suspend, W resume, S setup, X refused setup, C command
//        by us    r resume signal, d left the bus, c came back, B a start and its reason, F core 1 has failed,
//                 M the mode changes, L the host does not use the halves any more, A it does again, Q counters of core 1 have changed
//        controller  N on, G gone, K Steam + Y held, O switch-off command, o it was delivered, H Home
#define HUB_DIARY_DATA 9
void hub_diary(char kind, uint8_t slot, const void* data, uint8_t len);
void hub_diary_init(void);
void hub_diary_task(bool host_active);
void hub_diary_save(void);                  // at once: the board is about to start again
const char* hub_diary_text(uint8_t index);  // NULL = not one of ours

#else
#define hub_diary(kind, slot, data, len) ((void)0)
#endif

#endif // HUB_DIARY_H
