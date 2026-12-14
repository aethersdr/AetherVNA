/* Host test for the Antenna Check math (fw/antcheck.c). Builds with the host
 * gcc, no hardware. It stubs c_abs()/c_db() (which the firmware provides in
 * vna.c) so antcheck.c links on its own.
 *
 *   cc -I fw -Wall -Wextra -o antcheck_test fw/antcheck.c fw/test/antcheck_test.c -lm
 *
 * SPDX-License-Identifier: GPL-3.0-or-later */
#include "antcheck.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* --- stubs for the two extern complex helpers antcheck.c uses --- */
float c_abs(cpx a) { return sqrtf(a.re * a.re + a.im * a.im); }
float c_db(cpx a)  { float m = c_abs(a); return m > 0 ? 20.0f * log10f(m) : -999.0f; }
float c_deg(cpx a) { return atan2f(a.im, a.re) * 57.29578f; }   /* unused, for completeness */

/* --- a synthetic series-resonant antenna: Z(f) = R + jX0 (f/fr - fr/f) --- */
#define N 101
static cpx   g_arr[N];
static uint64_t f_arr[N];

static void build(double lo, double hi, double fr, double R, double X0)
{
    for (int i = 0; i < N; i++) {
        double f = lo + (hi - lo) * i / (N - 1);
        f_arr[i] = (uint64_t)(f + 0.5);
        double X = (fr > 0) ? X0 * (f / fr - fr / f) : 0.0;
        double zr = R, zx = X;                          /* Z */
        double dr = zr + 50.0, di = zx;                 /* Z + 50 */
        double nr = zr - 50.0, ni = zx;                 /* Z - 50 */
        double den = dr * dr + di * di;                 /* G = (Z-50)/(Z+50) */
        g_arr[i].re = (float)((nr * dr + ni * di) / den);
        g_arr[i].im = (float)((ni * dr - nr * di) / den);
    }
}
static cpx      gf(int i, void *c) { (void)c; return g_arr[i]; }
static uint64_t ff(int i, void *c) { (void)c; return f_arr[i]; }

static int fails;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

int main(void)
{
    ac_result_t r;
    const double LO = 14.0e6, HI = 14.35e6;

    /* 1) resonant exactly at the target (the mid grid point): perfect match */
    build(LO, HI, LO + (HI - LO) * 50 / (N - 1), 50.0, 3000.0);
    uint64_t target = f_arr[50];
    ac_compute(gf, ff, N, 0, target, &r);
    CHECK(r.have, "case1 have");
    CHECK(r.in_range, "case1 in_range");
    CHECK(fabsf(r.swr - 1.0f) < 0.02f, "case1 swr=%.3f (want ~1.0)", r.swr);
    CHECK(r.rating == 5, "case1 rating=%d (want 5)", r.rating);
    CHECK(r.hint == AC_HINT_GOOD, "case1 hint=%d (want GOOD)", r.hint);
    CHECK(r.minswr_f == target, "case1 minswr_f=%llu (want %llu)",
          (unsigned long long)r.minswr_f, (unsigned long long)target);
    CHECK(r.bw_ok, "case1 bw_ok");
    CHECK(r.bw_lo < target && r.bw_hi > target, "case1 bw brackets target");
    CHECK(fabsf(r.r - 50.0f) < 1.0f && fabsf(r.x) < 2.0f, "case1 Z=%.1f%+.1fj (want ~50+0j)", r.r, r.x);

    /* 2) resonance below the target -> antenna too long -> SHORTEN */
    build(LO, HI, f_arr[40], 50.0, 3000.0);             /* dip at grid point 40 */
    ac_compute(gf, ff, N, 0, f_arr[50], &r);
    CHECK(r.minswr_f == f_arr[40], "case2 dip at 40");
    CHECK(r.hint == AC_HINT_SHORTEN, "case2 hint=%d (want SHORTEN)", r.hint);

    /* 3) resonance above the target -> antenna too short -> LENGTHEN */
    build(LO, HI, f_arr[60], 50.0, 3000.0);
    ac_compute(gf, ff, N, 0, f_arr[50], &r);
    CHECK(r.minswr_f == f_arr[60], "case3 dip at 60");
    CHECK(r.hint == AC_HINT_LENGTHEN, "case3 hint=%d (want LENGTHEN)", r.hint);

    /* 4) flat bad match (R=200, no resonance): rating 1, no 2:1 bandwidth */
    build(LO, HI, 0, 200.0, 0.0);
    ac_compute(gf, ff, N, 0, f_arr[50], &r);
    CHECK(fabsf(r.swr - 4.0f) < 0.05f, "case4 swr=%.3f (want ~4.0)", r.swr);
    CHECK(r.rating == 1, "case4 rating=%d (want 1)", r.rating);
    CHECK(!r.bw_ok && !r.bw_edge, "case4 no 2:1 bandwidth at all");

    /* 5) target outside the swept span -> in_range=0 (clamped to the edge) */
    build(LO, HI, f_arr[50], 50.0, 3000.0);
    ac_compute(gf, ff, N, 0, 20000000, &r);             /* 20 MHz, above the band */
    CHECK(!r.in_range, "case5 in_range=0");
    CHECK(r.have, "case5 have");

    /* 6) a fair match at the dip (R=30 -> SWR 1.667 at resonance): rating 3 */
    build(LO, HI, f_arr[50], 30.0, 3000.0);
    ac_compute(gf, ff, N, 0, f_arr[50], &r);
    CHECK(fabsf(r.minswr - 1.667f) < 0.03f, "case6 minswr=%.3f (want ~1.667)", r.minswr);
    CHECK(r.rating == 3, "case6 rating=%d (want 3)", r.rating);

    /* 7) flat good match (R=50 everywhere, no resonance): <=2:1 across the sweep */
    build(LO, HI, 0, 50.0, 0.0);
    ac_compute(gf, ff, N, 0, f_arr[50], &r);
    CHECK(r.minswr < 1.05f, "case7 minswr=%.3f (want ~1.0)", r.minswr);
    CHECK(!r.bw_ok && r.bw_edge, "case7 bw_edge (<=2:1 across the whole span)");

    if (fails) { printf("%d check(s) FAILED\n", fails); return 1; }
    printf("antcheck_test: all checks passed\n");
    return 0;
}
