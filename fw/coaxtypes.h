/* AetherVNA firmware: coax velocity-factor presets for Cable Check.
 *
 * Nominal velocity factors for common feedlines (approximate; foam/solid and
 * maker vary). Used to turn an electrical delay into a physical length.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once

typedef struct { const char *name; float vf; } coax_t;

extern const coax_t coax_types[];
extern const int coax_types_n;

int coax_find(const char *name);     /* index, or -1 */
