/* AetherVNA firmware: amateur band plan for Antenna Check. See bandplan.h.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#include "bandplan.h"

const char *const ac_mode_name[AC_MODE_N] = { "cw", "data", "ssb", "am", "fm" };

/* seg[] order: CW, DATA, SSB, AM, FM.  0 = that mode is not used on the band.
 * Centres are typical IARU Region 2 (North America) activity; `region` is
 * recorded now and will refine the HF phone segments in a later step. */
const ac_band_t ham_bands[] = {
    { "160m",  1800000,   2000000,   { 1820000,  1840000,  1900000,  1885000,  0        } },
    { "80m",   3500000,   4000000,   { 3550000,  3580000,  3800000,  3885000,  0        } },
    { "60m",   5330500,   5406500,   { 5332000,  5358500,  5358500,  0,        0        } },
    { "40m",   7000000,   7300000,   { 7030000,  7040000,  7200000,  7290000,  0        } },
    { "30m",   10100000,  10150000,  { 10120000, 10140000, 0,        0,        0        } },
    { "20m",   14000000,  14350000,  { 14030000, 14070000, 14250000, 0,        0        } },
    { "17m",   18068000,  18168000,  { 18080000, 18100000, 18130000, 0,        0        } },
    { "15m",   21000000,  21450000,  { 21030000, 21070000, 21300000, 0,        0        } },
    { "12m",   24890000,  24990000,  { 24900000, 24920000, 24950000, 0,        0        } },
    { "10m",   28000000,  29700000,  { 28030000, 28120000, 28400000, 29000000, 29600000 } },
    { "6m",    50000000,  54000000,  { 50090000, 50300000, 50125000, 0,        52525000 } },
    { "2m",    144000000, 148000000, { 144100000,144150000,144200000,0,        146520000 } },
    { "70cm",  420000000, 450000000, { 432100000,432300000,432100000,0,        446000000 } },
    { "lora433",433050000,434790000, { 0,        433900000,0,        0,        0        } },
    { "lora915",902000000,928000000, { 0,        915000000,0,        0,        0        } },
};
const int ham_bands_n = (int)(sizeof ham_bands / sizeof ham_bands[0]);

static int streq_(const char *a, const char *b)
{
    while (*a && *a == *b) a++, b++;
    return *a == *b;
}

int bandplan_find(const char *name)
{
    for (int k = 0; k < ham_bands_n; k++) if (streq_(name, ham_bands[k].name)) return k;
    return -1;
}

uint32_t bandplan_target(int band, int region, int mode)
{
    (void)region;                                        /* reserved; see note above */
    if (band < 0 || band >= ham_bands_n) return 0;
    const ac_band_t *b = &ham_bands[band];
    if (mode >= 0 && mode < AC_MODE_N && b->seg[mode]) return b->seg[mode];
    return (uint32_t)(((uint64_t)b->lo + b->hi) / 2);    /* band midpoint */
}
