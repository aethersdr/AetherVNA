/* AetherVNA firmware: amateur band plan for Antenna Check.
 *
 * Band presets and per-mode target segments. Seeded with IARU Region 2 (North
 * America) values and meant to be checked/extended on the bench, in the spirit
 * of the project's staged notes. Reimplemented from public band-plan data (no
 * code from any other firmware). SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>

enum { AC_MODE_CW, AC_MODE_DATA, AC_MODE_SSB, AC_MODE_AM, AC_MODE_FM, AC_MODE_N };

typedef struct {
    const char *name;
    uint32_t lo, hi;                 /* Hz, band extent */
    uint32_t seg[AC_MODE_N];         /* target centre per mode, 0 = not applicable */
} ac_band_t;

extern const ac_band_t ham_bands[];
extern const int ham_bands_n;
extern const char *const ac_mode_name[AC_MODE_N];

int      bandplan_find(const char *name);                   /* index, or -1 */
uint32_t bandplan_target(int band, int region, int mode);   /* Hz; band midpoint if n/a */
