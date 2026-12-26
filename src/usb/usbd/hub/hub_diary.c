// hub_diary.c - what happened between the console and the pair (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "hub_diary.h"
#include "hub_sie.h"
#include "hardware/flash.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"
#include "platform/platform.h"
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t ms;
    char     kind;
    uint8_t  slot, repeats;
    uint8_t  data[HUB_DIARY_DATA];
} entry_t;
_Static_assert(sizeof(entry_t) == 16, "an entry is one line of text");

#define PAGES 8
#define FIRST 90   // how it began, stays
#define LAST  421  // how it went on, the oldest make room
#define SECTORS 2
#define PARTS   (SECTORS * 4)
typedef struct {
    uint32_t magic, start, first, last;  // last counts on, also when the oldest have gone
    entry_t  entries[FIRST + LAST];
} page_t;
_Static_assert(sizeof(page_t) == SECTORS * FLASH_SECTOR_SIZE, "a page is whole sectors");

#define MAGIC 0x32414944u  // "DIA2"
#define OFFSET (1024u * 1024u)  // behind the firmware, far before the settings
#define KEPT ((const page_t*)(XIP_BASE + OFFSET))
extern char __flash_binary_end;

static page_t page;
static uint32_t place;
static uint32_t save_at, noted_ms;
static bool must_save, active;
static uint8_t to_write;   // sectors that are left, the first one last

void hub_diary_init(void)
{
    memset(&page, 0, sizeof(page));
    page.magic = MAGIC;
    page.start = 1;
    for (uint32_t i = 0; i < PAGES; i++) {
        if (KEPT[i].magic != MAGIC || KEPT[i].start < page.start) continue;
        page.start = KEPT[i].start + 1;
        place = (i + 1) % PAGES;
    }
    uint32_t reset = powman_hw->chip_reset >> 16;  // power, a dip of it, the RESET button, the watchdog ...
    uint8_t why[3] = { (uint8_t)reset, (uint8_t)(reset >> 8), (uint8_t)watchdog_hw->reason };
    hub_diary('B', 0, why, sizeof(why));
}

// Asked for all the time and not worth a line: descriptors and states
static bool routine(const uint8_t* setup)
{
    return (setup[0] & 0x80) && (setup[1] == 6 || setup[1] == 0);
}

void hub_diary(char kind, uint8_t slot, const void* data, uint8_t len)
{
    static entry_t* before;
    entry_t e = { .ms = platform_time_ms(), .kind = kind, .slot = slot };
    noted_ms = e.ms;
    memcpy(e.data, data, len < HUB_DIARY_DATA ? len : HUB_DIARY_DATA);
    if (kind == 'S' && page.first == FIRST && routine(e.data)) return;
    if (before && before->kind == kind && before->slot == slot && !memcmp(before->data, e.data, HUB_DIARY_DATA)) {
        if (before->repeats < UINT8_MAX) before->repeats++;
        return;
    }
    if (page.first < FIRST) before = &page.entries[page.first++];
    else before = &page.entries[FIRST + page.last++ % LAST];
    *before = e;
    if (strchr("RZWrdcNGOoLAQ", kind)) {
        must_save = true;
        save_at = e.ms + (active ? 10000 : 2000);  // writing takes longer than a controller may be silent
    }
}

static void write_sector(uint32_t sector)
{
    uint32_t part = sector * FLASH_SECTOR_SIZE, to = OFFSET + place * sizeof(page) + part;
    uint32_t state = save_and_disable_interrupts();  // core 1 never uses the flash
    flash_range_erase(to, FLASH_SECTOR_SIZE);
    flash_range_program(to, (const uint8_t*)&page + part, FLASH_SECTOR_SIZE);
    restore_interrupts(state);
}

static bool room(void)
{
    return (uintptr_t)&__flash_binary_end - XIP_BASE <= OFFSET;
}

void hub_diary_save(void)
{
    for (uint32_t sector = SECTORS; sector-- && room();) write_sector(sector);
}

// How well core 1 follows, when that has changed
#define COUNTERS_MS 10000
static uint8_t most(uint32_t count)
{
    return count < UINT8_MAX ? (uint8_t)count : UINT8_MAX;
}

static void note_counters(uint32_t now)
{
    static uint32_t looked_ms, pauses, unknown, trouble;
    if (now - looked_ms < COUNTERS_MS) return;
    looked_ms = now;
    volatile hub_sie_stats_t* s = &hub_sie_stats;
    uint32_t all = s->tight + s->late + s->blind + s->overtime;
    if (all != trouble || s->pauses != pauses) {
        uint8_t data[HUB_DIARY_DATA] = {
            most(s->pauses - pauses), most(s->longest_pause / HUB_CLOCK_KHZ), most(s->tight), most(s->late), most(s->blind),
            most(s->overtime), most(s->unknown - unknown), s->phase, s->levels,
        };
        hub_diary('Q', 0, data, sizeof(data));
        s->longest_pause = 0;
    }
    trouble = all;
    pauses = s->pauses;
    unknown = s->unknown;
}

void hub_diary_task(bool host_active)
{
    active = host_active;
    uint32_t now = platform_time_ms();
    note_counters(now);
    if ((!must_save && !to_write) || (int32_t)(now - save_at) < 0) return;
    if (!to_write) {
        if (now - noted_ms < 1500 && now - save_at < 20000) return;  // not while the host talks to us
        if (!room()) return;
        must_save = false;
        to_write = SECTORS;
    }
    to_write--;
    if (to_write) save_at = now + 200;  // one at a time, the controller waits meanwhile
    write_sector(to_write);
}

const char* hub_diary_text(uint8_t index)
{
    static char text[40];
    static uint32_t which, part;
    if (index >= 0xC0 && index < 0xC0 + PAGES) {  // a page ...
        which = index - 0xC0u;
        return "page";
    }
    if (index >= 0xD0 && index < 0xD0 + PARTS) {  // ... a part of it ...
        part = index - 0xD0u;
        return "part";
    }
    if (index < 0x80 || index >= 0xC0) return NULL;   // ... and its lines
    const uint32_t* w = (const uint32_t*)&KEPT[which] + (part * 64 + index - 0x80u) * 4;
    snprintf(text, sizeof(text), "%08lx%08lx%08lx%08lx", (unsigned long)w[0], (unsigned long)w[1], (unsigned long)w[2], (unsigned long)w[3]);
    return text;
}
