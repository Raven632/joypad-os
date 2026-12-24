// hub_diary.c - what happened between the console and the pair (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "hub_diary.h"
#include "hardware/flash.h"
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
#define LAST  165  // how it went on, the oldest make room
typedef struct {
    uint32_t magic, start, first, last;  // last counts on, also when the oldest have gone
    entry_t  entries[FIRST + LAST];
} page_t;
_Static_assert(sizeof(page_t) == FLASH_SECTOR_SIZE, "a page is one sector");

#define MAGIC 0x31414944u  // "DIA1"
#define OFFSET (1024u * 1024u)  // behind the firmware, far before the settings
#define KEPT ((const page_t*)(XIP_BASE + OFFSET))
extern char __flash_binary_end;

static page_t page;
static uint32_t place;
static uint32_t save_at, noted_ms;
static bool must_save, active;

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
}

void hub_diary(char kind, uint8_t slot, const void* data, uint8_t len)
{
    static entry_t* before;
    entry_t e = { .ms = platform_time_ms(), .kind = kind, .slot = slot };
    noted_ms = e.ms;
    memcpy(e.data, data, len < HUB_DIARY_DATA ? len : HUB_DIARY_DATA);
    if (before && before->kind == kind && before->slot == slot && !memcmp(before->data, e.data, HUB_DIARY_DATA)) {
        if (before->repeats < UINT8_MAX) before->repeats++;
        return;
    }
    if (page.first < FIRST) before = &page.entries[page.first++];
    else before = &page.entries[FIRST + page.last++ % LAST];
    *before = e;
    if (strchr("RZWrdcNGOo", kind)) {
        must_save = true;
        save_at = e.ms + (active ? 10000 : 2000);  // writing takes longer than a controller may be silent
    }
}

void hub_diary_task(bool host_active)
{
    active = host_active;
    uint32_t now = platform_time_ms();
    if (!must_save || (int32_t)(now - save_at) < 0) return;
    if (now - noted_ms < 1500 && now - save_at < 20000) return;  // not while the host talks to us
    must_save = false;
    uint32_t to = OFFSET + place * FLASH_SECTOR_SIZE;
    if ((uintptr_t)&__flash_binary_end - XIP_BASE > OFFSET) return;
    uint32_t state = save_and_disable_interrupts();  // core 1 never uses the flash
    flash_range_erase(to, FLASH_SECTOR_SIZE);
    flash_range_program(to, (const uint8_t*)&page, FLASH_SECTOR_SIZE);
    restore_interrupts(state);
}

const char* hub_diary_text(uint8_t index)
{
    static char text[40];
    static uint32_t part;
    if (index >= 0xC0 && index < 0xC0 + PAGES * 4) {  // a quarter of a page ...
        part = index - 0xC0u;
        return "part";
    }
    if (index < 0x80 || index >= 0xC0) return NULL;   // ... and its lines
    const uint32_t* w = (const uint32_t*)KEPT + (part * 64 + index - 0x80u) * 4;
    snprintf(text, sizeof(text), "%08lx%08lx%08lx%08lx", (unsigned long)w[0], (unsigned long)w[1], (unsigned long)w[2], (unsigned long)w[3]);
    return text;
}
