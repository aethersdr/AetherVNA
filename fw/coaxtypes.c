/* AetherVNA firmware: coax velocity-factor presets. See coaxtypes.h.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#include "coaxtypes.h"

/* Nominal velocity factors (approximate; solid vs foam and maker vary). */
const coax_t coax_types[] = {
    { "rg58",     0.66f },
    { "rg8",      0.66f },
    { "rg213",    0.66f },
    { "rg8x",     0.82f },
    { "lmr400",   0.85f },
    { "rg6",      0.75f },
    { "rg174",    0.66f },
    { "rg59",     0.66f },
    { "rg11",     0.66f },
    { "ladder450",0.91f },
    { "twin300",  0.82f },
};
const int coax_types_n = (int)(sizeof coax_types / sizeof coax_types[0]);

static int streq_(const char *a, const char *b)
{
    while (*a && *a == *b) a++, b++;
    return *a == *b;
}

int coax_find(const char *name)
{
    for (int k = 0; k < coax_types_n; k++) if (streq_(name, coax_types[k].name)) return k;
    return -1;
}
