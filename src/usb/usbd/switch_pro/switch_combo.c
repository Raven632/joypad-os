// switch_combo.c - the buttons that switch between Pro Controller and mouse (see the header)
// SPDX-License-Identifier: Apache-2.0

#include "switch_combo.h"
#include "core/buttons.h"

#define BACK_BUTTONS (JP_BUTTON_L4 | JP_BUTTON_R4 | JP_BUTTON_L5 | JP_BUTTON_R5)

void switch_combo_init(switch_combo_t* c)
{
    c->down = true;
    c->hidden = true;
}

bool switch_combo_update(switch_combo_t* c, uint32_t buttons)
{
    bool was_down = c->down;
    c->down = (buttons & JP_BUTTON_A2) != 0;
    if (!c->down) c->hidden = false;
    if (!c->down || was_down) return false;
    c->hidden = (buttons & BACK_BUTTONS) != 0;
    return c->hidden;
}

uint32_t switch_combo_filter(const switch_combo_t* c, uint32_t buttons)
{
    return c->hidden ? buttons & ~(uint32_t)JP_BUTTON_A2 : buttons;
}
