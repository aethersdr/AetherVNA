/* AetherVNA firmware: Antenna Check computations.
 *
 * A handheld-analyzer "Antenna Check" readout (SWR at a target, rating, 2:1
 * bandwidth, the resonance dip and a lengthen/shorten hint), reimplemented from
 * the design of NanoVNA-DipStick's Antenna Check screen (see README/NOTES: a
 * clean-room reimplementation, no code copied).
 *
 * These functions are hardware-free so a host test can link them: they use only
 * the complex helpers in vna.h and c_abs()/c_db() (which the host test stubs).
 * SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdint.h>
#include "vna.h"            /* cpx and the inline complex helpers; c_abs, c_db */

enum { AC_HINT_NONE, AC_HINT_GOOD, AC_HINT_SHORTEN, AC_HINT_LENGTHEN };

typedef struct {
    int      have;          /* 1 once computed from >= 2 points */
    uint64_t target;        /* Hz, as requested */
    int      in_range;      /* target within the swept span */
    float    swr;           /* SWR at the target */
    float    r, x, absz;    /* ohm: resistance, reactance, |Z| at the target */
    float    rl;            /* return loss at the target, dB, >= 0 */
    int      rating;        /* 1..5, 0 = no data */
    float    minswr;        /* best (lowest) SWR across the band */
    uint64_t minswr_f;      /* where the dip is, Hz */
    int      bw_ok;         /* both 2:1 crossings found inside the span */
    int      bw_edge;       /* SWR <= 2 at a span end: the 2:1 band runs past the sweep */
    uint64_t bw_lo, bw_hi;  /* the 2:1 bandwidth edges, Hz (clamped to the span) */
    float    edge_lo, edge_hi;   /* SWR at the span ends */
    int      hint;          /* AC_HINT_* */
} ac_result_t;

/* Accessors over an opaque sweep: calibrated reflection coefficient and the
 * tuned frequency at point i. */
typedef cpx      (*ac_gamma_fn)(int i, void *ctx);
typedef uint64_t (*ac_freq_fn)(int i, void *ctx);

float ac_swr_of(cpx gamma);
void  ac_z_of(cpx gamma, float *r, float *x);     /* 50-ohm system */
int   ac_rating(float swr);
void  ac_compute(ac_gamma_fn gf, ac_freq_fn ff, int n, void *ctx,
                 uint64_t target, ac_result_t *out);
