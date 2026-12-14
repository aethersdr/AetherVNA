/* AetherVNA firmware: Antenna Check computations. See antcheck.h.
 * SPDX-License-Identifier: GPL-3.0-or-later */
#include "antcheck.h"

#define SWR_INF 999.0f

float ac_swr_of(cpx g)
{
    float m = c_abs(g);
    return m < 0.999f ? (1 + m) / (1 - m) : SWR_INF;   /* matches fmt_val(F_SWR) */
}

void ac_z_of(cpx g, float *r, float *x)                /* Z = 50 (1+G)/(1-G) */
{
    cpx one = c_mk(1, 0), d = c_sub(one, g);
    if (c_abs2(d) < 1e-12f) { *r = 1e6f; *x = 0; return; }
    cpx z = c_div(c_add(one, g), d);
    *r = 50.0f * z.re; *x = 50.0f * z.im;
}

int ac_rating(float swr)                               /* five-square rating */
{
    if (swr <= 1.2f) return 5;
    if (swr <= 1.5f) return 4;
    if (swr <= 2.0f) return 3;
    if (swr <= 3.0f) return 2;
    return 1;
}

static cpx interp_gamma(ac_gamma_fn gf, ac_freq_fn ff, int n, void *ctx, uint64_t f)
{
    if (f <= ff(0, ctx)) return gf(0, ctx);
    if (f >= ff(n - 1, ctx)) return gf(n - 1, ctx);
    int i = 0;
    while (i < n - 2 && ff(i + 1, ctx) <= f) i++;       /* ff(i) <= f <= ff(i+1) */
    uint64_t fa = ff(i, ctx), fb = ff(i + 1, ctx);
    float u = fb > fa ? (float)(f - fa) / (float)(fb - fa) : 0;
    cpx a = gf(i, ctx), b = gf(i + 1, ctx);
    return c_mk(a.re + u * (b.re - a.re), a.im + u * (b.im - a.im));
}

/* linear interpolation of the frequency where SWR crosses 2 between two points */
static uint64_t cross2(uint64_t fa, uint64_t fb, float sa, float sb)
{
    if (sb == sa) return fa;
    float u = (2.0f - sa) / (sb - sa);
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    return fa + (uint64_t)(u * (float)(fb - fa));
}

void ac_compute(ac_gamma_fn gf, ac_freq_fn ff, int n, void *ctx,
                uint64_t target, ac_result_t *out)
{
    for (unsigned k = 0; k < sizeof *out; k++) ((char *)out)[k] = 0;
    if (n < 2) return;
    uint64_t f0 = ff(0, ctx), fN = ff(n - 1, ctx);

    out->target = target;
    uint64_t tgt = target;
    out->in_range = 1;
    if (target < f0) { tgt = f0; out->in_range = 0; }
    else if (target > fN) { tgt = fN; out->in_range = 0; }

    cpx gt = interp_gamma(gf, ff, n, ctx, tgt);
    out->swr = ac_swr_of(gt);
    ac_z_of(gt, &out->r, &out->x);
    { cpx one = c_mk(1, 0), d = c_sub(one, gt);
      out->absz = c_abs2(d) < 1e-12f ? 1e6f : 50.0f * c_abs(c_div(c_add(one, gt), d)); }
    out->rl = -c_db(gt);                                 /* c_db = 20 log10|G| */
    if (out->rl < 0) out->rl = 0;
    if (out->rl > 99) out->rl = 99;
    out->rating = ac_rating(out->swr);

    int imin = 0; float smin = SWR_INF + 1;
    for (int i = 0; i < n; i++) {
        float s = ac_swr_of(gf(i, ctx));
        if (i == 0) out->edge_lo = s;
        if (i == n - 1) out->edge_hi = s;
        if (s < smin) { smin = s; imin = i; }
    }
    out->minswr = smin; out->minswr_f = ff(imin, ctx);

    if (smin <= 2.0f) {
        uint64_t lo = f0, hi = fN; int lok = 0, hok = 0;
        for (int i = imin; i > 0; i--) {
            float s1 = ac_swr_of(gf(i, ctx)), s0 = ac_swr_of(gf(i - 1, ctx));
            if (s0 > 2.0f) { lo = cross2(ff(i - 1, ctx), ff(i, ctx), s0, s1); lok = 1; break; }
        }
        for (int i = imin; i < n - 1; i++) {
            float s0 = ac_swr_of(gf(i, ctx)), s1 = ac_swr_of(gf(i + 1, ctx));
            if (s1 > 2.0f) { hi = cross2(ff(i, ctx), ff(i + 1, ctx), s0, s1); hok = 1; break; }
        }
        out->bw_lo = lo; out->bw_hi = hi;
        out->bw_ok = lok && hok;          /* fully inside the sweep */
        out->bw_edge = !(lok && hok);     /* <= 2 right out to a sweep end */
    }

    /* Direction to move the dip toward the target. A match that is already
     * excellent at the target (SWR <= 1.2) is just "good"; otherwise point the
     * way, unless the dip already sits on the target (within a guard). */
    if (out->swr <= 1.2f) out->hint = AC_HINT_GOOD;
    else if (out->minswr_f + 2000 < tgt) out->hint = AC_HINT_SHORTEN;   /* dip below -> too long */
    else if (out->minswr_f > tgt + 2000) out->hint = AC_HINT_LENGTHEN;  /* dip above -> too short */
    else out->hint = AC_HINT_GOOD;
    out->have = 1;
}
