// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    pywfs_fft_avx512.h
 * @brief   16-wide vertical AVX-512 Stockham 1D/2D FFT primitives & fast sincos for PyWFS
 *
 * Supports 3-stage and 4-stage Stockham transforms for all standard AO Pyramid WFS grid sizes:
 *   48  = 3 x 4 x 4       60  = 5 x 3 x 4       64  = 4 x 4 x 4       80  = 5 x 4 x 4
 *   96  = 3 x 4 x 8       120 = 5 x 3 x 8       128 = 4 x 4 x 8       160 = 5 x 4 x 8
 *   192 = 3 x 4 x 4 x 4   240 = 5 x 3 x 4 x 4   256 = 4 x 4 x 4 x 4   320 = 5 x 4 x 4 x 4
 *   384 = 3 x 4 x 4 x 8
 *
 * Zero-input-pruned Stage-1 butterflies exploit pupil support `[N/4 .. 3N/4)` where valid.
 */

#ifndef PYWFS_FFT_AVX512_H
#define PYWFS_FFT_AVX512_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#if defined(__AVX512F__)
#    include <immintrin.h>
#endif

#ifndef M_PI
#    define M_PI 3.14159265358979323846
#endif

#define PYWFS_FFT_MAX_STAGES 4
#define PYWFS_FFT_MAX_N      384

#if defined(__AVX512F__)

static inline void pywfs_transpose16x16_ps(__m512 r[16])
{
    __m512 t[16];
    __m512 u[16];
    __m512 v[16];
    for (int k = 0; k < 16; k += 2)
    {
        t[k]     = _mm512_unpacklo_ps(r[k], r[k + 1]);
        t[k + 1] = _mm512_unpackhi_ps(r[k], r[k + 1]);
    }
    for (int b = 0; b < 16; b += 4)
    {
        u[b + 0] = _mm512_shuffle_ps(t[b + 0], t[b + 2], _MM_SHUFFLE(1, 0, 1, 0));
        u[b + 1] = _mm512_shuffle_ps(t[b + 0], t[b + 2], _MM_SHUFFLE(3, 2, 3, 2));
        u[b + 2] = _mm512_shuffle_ps(t[b + 1], t[b + 3], _MM_SHUFFLE(1, 0, 1, 0));
        u[b + 3] = _mm512_shuffle_ps(t[b + 1], t[b + 3], _MM_SHUFFLE(3, 2, 3, 2));
    }
    for (int c = 0; c < 4; c++)
    {
        v[0 + c]  = _mm512_shuffle_f32x4(u[0 + c], u[4 + c], _MM_SHUFFLE(2, 0, 2, 0));
        v[4 + c]  = _mm512_shuffle_f32x4(u[0 + c], u[4 + c], _MM_SHUFFLE(3, 1, 3, 1));
        v[8 + c]  = _mm512_shuffle_f32x4(u[8 + c], u[12 + c], _MM_SHUFFLE(2, 0, 2, 0));
        v[12 + c] = _mm512_shuffle_f32x4(u[8 + c], u[12 + c], _MM_SHUFFLE(3, 1, 3, 1));
    }
    for (int c = 0; c < 4; c++)
    {
        r[0 + c]  = _mm512_shuffle_f32x4(v[0 + c], v[8 + c], _MM_SHUFFLE(2, 0, 2, 0));
        r[4 + c]  = _mm512_shuffle_f32x4(v[4 + c], v[12 + c], _MM_SHUFFLE(2, 0, 2, 0));
        r[8 + c]  = _mm512_shuffle_f32x4(v[0 + c], v[8 + c], _MM_SHUFFLE(3, 1, 3, 1));
        r[12 + c] = _mm512_shuffle_f32x4(v[4 + c], v[12 + c], _MM_SHUFFLE(3, 1, 3, 1));
    }
}

static inline void pywfs_avx512_sincos_ps(__m512 x, __m512 *sin_out, __m512 *cos_out)
{
    const __m512 inv_pio2 = _mm512_set1_ps(0.63661977236758134308f);
    const __m512 pio2_hi  = _mm512_set1_ps(1.5707963705062866211f);
    const __m512 pio2_lo  = _mm512_set1_ps(-4.37113900018624283e-8f);

    __m512  qf = _mm512_roundscale_ps(_mm512_mul_ps(x, inv_pio2),
                                      _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    __m512i q  = _mm512_cvtps_epi32(qf);
    __m512  r  = _mm512_fnmadd_ps(qf, pio2_lo, _mm512_fnmadd_ps(qf, pio2_hi, x));
    __m512  r2 = _mm512_mul_ps(r, r);

    __m512 ps = _mm512_set1_ps(-1.9515295891e-4f);
    ps        = _mm512_fmadd_ps(ps, r2, _mm512_set1_ps(8.3321608736e-3f));
    ps        = _mm512_fmadd_ps(ps, r2, _mm512_set1_ps(-1.6666654611e-1f));
    ps        = _mm512_fmadd_ps(ps, _mm512_mul_ps(r2, r), r);

    __m512 pc = _mm512_set1_ps(2.443315711809948e-5f);
    pc        = _mm512_fmadd_ps(pc, r2, _mm512_set1_ps(-1.388731625493765e-3f));
    pc        = _mm512_fmadd_ps(pc, r2, _mm512_set1_ps(4.166664568298827e-2f));
    pc        = _mm512_fmadd_ps(pc, r2, _mm512_set1_ps(-0.5f));
    pc        = _mm512_fmadd_ps(pc, r2, _mm512_set1_ps(1.0f));

    __mmask16 swap_m = _mm512_test_epi32_mask(q, _mm512_set1_epi32(1));
    __m512    s      = _mm512_mask_blend_ps(swap_m, ps, pc);
    __m512    c      = _mm512_mask_blend_ps(swap_m, pc, ps);

    __mmask16 neg_s = _mm512_test_epi32_mask(q, _mm512_set1_epi32(2));
    __mmask16 neg_c =
        _mm512_test_epi32_mask(_mm512_add_epi32(q, _mm512_set1_epi32(1)), _mm512_set1_epi32(2));
    __m512i sign_bit = _mm512_set1_epi32((int) 0x80000000u);
    *sin_out         = _mm512_castsi512_ps(
        _mm512_mask_xor_epi32(_mm512_castps_si512(s), neg_s, _mm512_castps_si512(s), sign_bit));
    *cos_out = _mm512_castsi512_ps(
        _mm512_mask_xor_epi32(_mm512_castps_si512(c), neg_c, _mm512_castps_si512(c), sign_bit));
}

static inline __m512 pywfs_avx512_rcp_nr_ps(__m512 a)
{
    __m512 x = _mm512_rcp14_ps(a);
    return _mm512_mul_ps(x, _mm512_fnmadd_ps(a, x, _mm512_set1_ps(2.0f)));
}

static inline __m512 pywfs_avx512_exp_ps(__m512 x)
{
    /* Cody-Waite range reduction + degree-6 Horner polynomial + AVX-512F vscalefps (~1 ULP) */
    const __m512 log2e  = _mm512_set1_ps(1.4426950408889634f);
    const __m512 ln2_hi = _mm512_set1_ps(0.693145751953125f);
    const __m512 ln2_lo = _mm512_set1_ps(1.428606765330187e-6f);
    __m512       k = _mm512_roundscale_ps(_mm512_mul_ps(x, log2e), _MM_FROUND_TO_NEAREST_INT);
    __m512       r = _mm512_fnmadd_ps(k, ln2_hi, x);
    r              = _mm512_fnmadd_ps(k, ln2_lo, r);
    __m512       p = _mm512_set1_ps(1.38888889e-3f); /* 1/720 */
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(8.33333333e-3f)); /* 1/120 */
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(4.16666667e-2f)); /* 1/24  */
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(1.66666667e-1f)); /* 1/6   */
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(0.5f));
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(1.0f));
    p              = _mm512_fmadd_ps(p, r, _mm512_set1_ps(1.0f));
    return _mm512_scalef_ps(p, k);
}

typedef struct
{
    int    N;
    int    tw_off[PYWFS_FFT_MAX_STAGES];
    __m512 tw_re[PYWFS_FFT_MAX_N * 2];
    __m512 tw_im_fwd[PYWFS_FFT_MAX_N * 2];
    __m512 tw_im_inv[PYWFS_FFT_MAX_N * 2];
} pywfs_avx512_plan_t;

static inline int pywfs_avx512_size_supported(int N)
{
    switch (N)
    {
        case 48:
        case 60:
        case 64:
        case 80:
        case 96:
        case 120:
        case 128:
        case 160:
        case 192:
        case 240:
        case 256:
        case 320:
        case 384:
            return 1;
        default:
            return 0;
    }
}

static inline void pywfs_avx512_plan_init(pywfs_avx512_plan_t *pl, int N)
{
    pl->N = N;
    int rad[PYWFS_FFT_MAX_STAGES] = { 4, 4, 4, 1 };
    int nst = 3;
    switch (N)
    {
        case 48:  rad[0] = 3; rad[1] = 4; rad[2] = 4; nst = 3; break;
        case 60:  rad[0] = 5; rad[1] = 3; rad[2] = 4; nst = 3; break;
        case 64:  rad[0] = 4; rad[1] = 4; rad[2] = 4; nst = 3; break;
        case 80:  rad[0] = 5; rad[1] = 4; rad[2] = 4; nst = 3; break;
        case 96:  rad[0] = 3; rad[1] = 4; rad[2] = 8; nst = 3; break;
        case 120: rad[0] = 5; rad[1] = 3; rad[2] = 8; nst = 3; break;
        case 128: rad[0] = 4; rad[1] = 4; rad[2] = 8; nst = 3; break;
        case 160: rad[0] = 5; rad[1] = 4; rad[2] = 8; nst = 3; break;
        case 192: rad[0] = 3; rad[1] = 4; rad[2] = 4; rad[3] = 4; nst = 4; break;
        case 240: rad[0] = 5; rad[1] = 3; rad[2] = 4; rad[3] = 4; nst = 4; break;
        case 256: rad[0] = 4; rad[1] = 4; rad[2] = 4; rad[3] = 4; nst = 4; break;
        case 320: rad[0] = 5; rad[1] = 4; rad[2] = 4; rad[3] = 4; nst = 4; break;
        case 384: rad[0] = 3; rad[1] = 4; rad[2] = 4; rad[3] = 8; nst = 4; break;
        default:  rad[0] = 4; rad[1] = 4; rad[2] = 4; nst = 3; break;
    }
    int m   = 1;
    int off = 0;
    for (int st = 0; st < nst; st++)
    {
        int R          = rad[st];
        pl->tw_off[st] = off;
        if (m > 1)
        {
            for (int p = 0; p < m; p++)
            {
                for (int r = 1; r < R; r++)
                {
                    double ang         = -2.0 * M_PI * (double) (r * p) / (double) (R * m);
                    pl->tw_re[off]     = _mm512_set1_ps((float) cos(ang));
                    pl->tw_im_fwd[off] = _mm512_set1_ps((float) sin(ang));
                    pl->tw_im_inv[off] = _mm512_set1_ps((float) (-sin(ang)));
                    off++;
                }
            }
        }
        m *= R;
    }
}

static inline void pywfs_cmul_v(
    __m512 ar, __m512 ai, __m512 wr, __m512 wi, __m512 *or_, __m512 *oi_)
{
    *or_ = _mm512_fmsub_ps(ar, wr, _mm512_mul_ps(ai, wi));
    *oi_ = _mm512_fmadd_ps(ar, wi, _mm512_mul_ps(ai, wr));
}

static inline void pywfs_st_r3_m1(
    const __m512 *__restrict xr,
    const __m512 *__restrict xi,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int nsub,
    int inv)
{
    const __m512 half = _mm512_set1_ps(-0.5f);
    const __m512 s3   = _mm512_set1_ps(inv ? 0.86602540378443864676f : -0.86602540378443864676f);
    for (int s = 0; s < nsub; s++)
    {
        __m512 a0r  = xr[s], a0i = xi[s];
        __m512 a1r  = xr[s + nsub], a1i = xi[s + nsub];
        __m512 a2r  = xr[s + 2 * nsub], a2i = xi[s + 2 * nsub];
        __m512 sumr = _mm512_add_ps(a1r, a2r), sumi = _mm512_add_ps(a1i, a2i);
        __m512 difr = _mm512_sub_ps(a1r, a2r), difi = _mm512_sub_ps(a1i, a2i);
        __m512 midr = _mm512_fmadd_ps(half, sumr, a0r), midi = _mm512_fmadd_ps(half, sumi, a0i);
        yr[3 * s]     = _mm512_add_ps(a0r, sumr);
        yi[3 * s]     = _mm512_add_ps(a0i, sumi);
        yr[3 * s + 1] = _mm512_fnmadd_ps(s3, difi, midr);
        yi[3 * s + 1] = _mm512_fmadd_ps(s3, difr, midi);
        yr[3 * s + 2] = _mm512_fmadd_ps(s3, difi, midr);
        yi[3 * s + 2] = _mm512_fnmadd_ps(s3, difr, midi);
    }
}

static inline void pywfs_st_r3_m1_mid(
    const __m512 *__restrict xr_mid,
    const __m512 *__restrict xi_mid,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int nsub)
{
    const __m512 half = _mm512_set1_ps(-0.5f);
    const __m512 s3   = _mm512_set1_ps(-0.86602540378443864676f);
    for (int s = 0; s < nsub; s++)
    {
        __m512 a1r    = xr_mid[s], a1i = xi_mid[s];
        __m512 midr   = _mm512_mul_ps(half, a1r), midi = _mm512_mul_ps(half, a1i);
        yr[3 * s]     = a1r;
        yi[3 * s]     = a1i;
        yr[3 * s + 1] = _mm512_fnmadd_ps(s3, a1i, midr);
        yi[3 * s + 1] = _mm512_fmadd_ps(s3, a1r, midi);
        yr[3 * s + 2] = _mm512_fmadd_ps(s3, a1i, midr);
        yi[3 * s + 2] = _mm512_fnmadd_ps(s3, a1r, midi);
    }
}

/* Twiddled Radix-3 stage (used for N = 60 = 5x3x4 and N = 120 = 5x3x8) */
static inline void pywfs_st_r3_tw(
    const __m512 *__restrict xr,
    const __m512 *__restrict xi,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int m,
    int nsub,
    const __m512 *tw_re,
    const __m512 *tw_im,
    int inv)
{
    const __m512 half = _mm512_set1_ps(-0.5f);
    const __m512 s3   = _mm512_set1_ps(inv ? 0.86602540378443864676f : -0.86602540378443864676f);
    for (int p = 0; p < m; p++)
    {
        __m512 w1r = tw_re[2 * p + 0], w1i = tw_im[2 * p + 0];
        __m512 w2r = tw_re[2 * p + 1], w2i = tw_im[2 * p + 1];
        for (int s = 0; s < nsub; s++)
        {
            __m512 a0r = xr[s * m + p], a0i = xi[s * m + p];
            __m512 a1r, a1i, a2r, a2i;
            pywfs_cmul_v(xr[(s + nsub) * m + p], xi[(s + nsub) * m + p], w1r, w1i, &a1r, &a1i);
            pywfs_cmul_v(xr[(s + 2 * nsub) * m + p], xi[(s + 2 * nsub) * m + p], w2r, w2i, &a2r,
                         &a2i);
            __m512 sumr = _mm512_add_ps(a1r, a2r), sumi = _mm512_add_ps(a1i, a2i);
            __m512 difr = _mm512_sub_ps(a1r, a2r), difi = _mm512_sub_ps(a1i, a2i);
            __m512 midr = _mm512_fmadd_ps(half, sumr, a0r);
            __m512 midi = _mm512_fmadd_ps(half, sumi, a0i);
            int    o0   = (3 * s + 0) * m + p;
            int    o1   = (3 * s + 1) * m + p;
            int    o2   = (3 * s + 2) * m + p;
            yr[o0]      = _mm512_add_ps(a0r, sumr);
            yi[o0]      = _mm512_add_ps(a0i, sumi);
            yr[o1]      = _mm512_fnmadd_ps(s3, difi, midr);
            yi[o1]      = _mm512_fmadd_ps(s3, difr, midi);
            yr[o2]      = _mm512_fmadd_ps(s3, difi, midr);
            yi[o2]      = _mm512_fnmadd_ps(s3, difr, midi);
        }
    }
}

static inline void pywfs_st_r4_m1_mid(
    const __m512 *__restrict xr_mid,
    const __m512 *__restrict xi_mid,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int nsub)
{
    for (int s = 0; s < nsub; s++)
    {
        __m512 a1r    = xr_mid[s], a1i = xi_mid[s];
        __m512 a2r    = xr_mid[s + nsub], a2i = xi_mid[s + nsub];
        __m512 na2r   = _mm512_sub_ps(_mm512_setzero_ps(), a2r);
        __m512 na2i   = _mm512_sub_ps(_mm512_setzero_ps(), a2i);
        yr[4 * s]     = _mm512_add_ps(a2r, a1r);
        yi[4 * s]     = _mm512_add_ps(a2i, a1i);
        yr[4 * s + 2] = _mm512_sub_ps(a2r, a1r);
        yi[4 * s + 2] = _mm512_sub_ps(a2i, a1i);
        yr[4 * s + 1] = _mm512_add_ps(na2r, a1i);
        yi[4 * s + 1] = _mm512_sub_ps(na2i, a1r);
        yr[4 * s + 3] = _mm512_sub_ps(na2r, a1i);
        yi[4 * s + 3] = _mm512_add_ps(na2i, a1r);
    }
}

static inline void pywfs_st_r5_m1_mid3(
    const __m512 *__restrict xr_mid,
    const __m512 *__restrict xi_mid,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int nsub)
{
    const __m512 c1 = _mm512_set1_ps(0.30901699437494742410f);
    const __m512 c2 = _mm512_set1_ps(-0.80901699437494742410f);
    const __m512 s1 = _mm512_set1_ps(-0.95105651629515357212f);
    const __m512 s2 = _mm512_set1_ps(-0.58778525229247312917f);
    for (int s = 0; s < nsub; s++)
    {
        __m512 a1r    = xr_mid[s], a1i = xi_mid[s];
        __m512 a2r    = xr_mid[s + nsub], a2i = xi_mid[s + nsub];
        __m512 a3r    = xr_mid[s + 2 * nsub], a3i = xi_mid[s + 2 * nsub];
        __m512 t2r    = _mm512_add_ps(a2r, a3r), t2i = _mm512_add_ps(a2i, a3i);
        __m512 t4r    = _mm512_sub_ps(a2r, a3r), t4i = _mm512_sub_ps(a2i, a3i);
        __m512 m1r    = _mm512_fmadd_ps(c1, a1r, _mm512_mul_ps(c2, t2r));
        __m512 m1i    = _mm512_fmadd_ps(c1, a1i, _mm512_mul_ps(c2, t2i));
        __m512 m2r    = _mm512_fmadd_ps(c2, a1r, _mm512_mul_ps(c1, t2r));
        __m512 m2i    = _mm512_fmadd_ps(c2, a1i, _mm512_mul_ps(c1, t2i));
        __m512 o1r    = _mm512_fmadd_ps(s1, a1i, _mm512_mul_ps(s2, t4i));
        __m512 o1i    = _mm512_fmadd_ps(s1, a1r, _mm512_mul_ps(s2, t4r));
        __m512 o2r    = _mm512_fmsub_ps(s2, a1i, _mm512_mul_ps(s1, t4i));
        __m512 o2i    = _mm512_fmsub_ps(s2, a1r, _mm512_mul_ps(s1, t4r));
        yr[5 * s]     = _mm512_add_ps(a1r, t2r);
        yi[5 * s]     = _mm512_add_ps(a1i, t2i);
        yr[5 * s + 1] = _mm512_sub_ps(m1r, o1r);
        yi[5 * s + 1] = _mm512_add_ps(m1i, o1i);
        yr[5 * s + 4] = _mm512_add_ps(m1r, o1r);
        yi[5 * s + 4] = _mm512_sub_ps(m1i, o1i);
        yr[5 * s + 2] = _mm512_sub_ps(m2r, o2r);
        yi[5 * s + 2] = _mm512_add_ps(m2i, o2i);
        yr[5 * s + 3] = _mm512_add_ps(m2r, o2r);
        yi[5 * s + 3] = _mm512_sub_ps(m2i, o2i);
    }
}

static inline void pywfs_st_r5_m1(
    const __m512 *__restrict xr,
    const __m512 *__restrict xi,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int nsub,
    int inv)
{
    const __m512 c1 = _mm512_set1_ps(0.30901699437494742410f);
    const __m512 c2 = _mm512_set1_ps(-0.80901699437494742410f);
    const __m512 s1 = _mm512_set1_ps(inv ? 0.95105651629515357212f : -0.95105651629515357212f);
    const __m512 s2 = _mm512_set1_ps(inv ? 0.58778525229247312917f : -0.58778525229247312917f);
    for (int s = 0; s < nsub; s++)
    {
        __m512 a0r    = xr[s], a0i = xi[s];
        __m512 a1r    = xr[s + nsub], a1i = xi[s + nsub];
        __m512 a2r    = xr[s + 2 * nsub], a2i = xi[s + 2 * nsub];
        __m512 a3r    = xr[s + 3 * nsub], a3i = xi[s + 3 * nsub];
        __m512 a4r    = xr[s + 4 * nsub], a4i = xi[s + 4 * nsub];
        __m512 t1r    = _mm512_add_ps(a1r, a4r), t1i = _mm512_add_ps(a1i, a4i);
        __m512 t2r    = _mm512_add_ps(a2r, a3r), t2i = _mm512_add_ps(a2i, a3i);
        __m512 t3r    = _mm512_sub_ps(a1r, a4r), t3i = _mm512_sub_ps(a1i, a4i);
        __m512 t4r    = _mm512_sub_ps(a2r, a3r), t4i = _mm512_sub_ps(a2i, a3i);
        __m512 m1r    = _mm512_fmadd_ps(c1, t1r, _mm512_fmadd_ps(c2, t2r, a0r));
        __m512 m1i    = _mm512_fmadd_ps(c1, t1i, _mm512_fmadd_ps(c2, t2i, a0i));
        __m512 m2r    = _mm512_fmadd_ps(c2, t1r, _mm512_fmadd_ps(c1, t2r, a0r));
        __m512 m2i    = _mm512_fmadd_ps(c2, t1i, _mm512_fmadd_ps(c1, t2i, a0i));
        __m512 o1r    = _mm512_fmadd_ps(s1, t3i, _mm512_mul_ps(s2, t4i));
        __m512 o1i    = _mm512_fmadd_ps(s1, t3r, _mm512_mul_ps(s2, t4r));
        __m512 o2r    = _mm512_fmsub_ps(s2, t3i, _mm512_mul_ps(s1, t4i));
        __m512 o2i    = _mm512_fmsub_ps(s2, t3r, _mm512_mul_ps(s1, t4r));
        yr[5 * s]     = _mm512_add_ps(a0r, _mm512_add_ps(t1r, t2r));
        yi[5 * s]     = _mm512_add_ps(a0i, _mm512_add_ps(t1i, t2i));
        yr[5 * s + 1] = _mm512_sub_ps(m1r, o1r);
        yi[5 * s + 1] = _mm512_add_ps(m1i, o1i);
        yr[5 * s + 4] = _mm512_add_ps(m1r, o1r);
        yi[5 * s + 4] = _mm512_sub_ps(m1i, o1i);
        yr[5 * s + 2] = _mm512_sub_ps(m2r, o2r);
        yi[5 * s + 2] = _mm512_add_ps(m2i, o2i);
        yr[5 * s + 3] = _mm512_add_ps(m2r, o2r);
        yi[5 * s + 3] = _mm512_sub_ps(m2i, o2i);
    }
}

static inline void pywfs_st_r4(
    const __m512 *__restrict xr,
    const __m512 *__restrict xi,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int m,
    int nsub,
    const __m512 *tw_re,
    const __m512 *tw_im,
    int inv)
{
    if (m == 1)
    {
        for (int s = 0; s < nsub; s++)
        {
            __m512 a0r    = xr[s], a0i = xi[s];
            __m512 a1r    = xr[s + nsub], a1i = xi[s + nsub];
            __m512 a2r    = xr[s + 2 * nsub], a2i = xi[s + 2 * nsub];
            __m512 a3r    = xr[s + 3 * nsub], a3i = xi[s + 3 * nsub];
            __m512 t0r    = _mm512_add_ps(a0r, a2r), t0i = _mm512_add_ps(a0i, a2i);
            __m512 t1r    = _mm512_sub_ps(a0r, a2r), t1i = _mm512_sub_ps(a0i, a2i);
            __m512 t2r    = _mm512_add_ps(a1r, a3r), t2i = _mm512_add_ps(a1i, a3i);
            __m512 t3r    = _mm512_sub_ps(a1r, a3r), t3i = _mm512_sub_ps(a1i, a3i);
            yr[4 * s]     = _mm512_add_ps(t0r, t2r);
            yi[4 * s]     = _mm512_add_ps(t0i, t2i);
            yr[4 * s + 2] = _mm512_sub_ps(t0r, t2r);
            yi[4 * s + 2] = _mm512_sub_ps(t0i, t2i);
            if (!inv)
            {
                yr[4 * s + 1] = _mm512_add_ps(t1r, t3i);
                yi[4 * s + 1] = _mm512_sub_ps(t1i, t3r);
                yr[4 * s + 3] = _mm512_sub_ps(t1r, t3i);
                yi[4 * s + 3] = _mm512_add_ps(t1i, t3r);
            }
            else
            {
                yr[4 * s + 1] = _mm512_sub_ps(t1r, t3i);
                yi[4 * s + 1] = _mm512_add_ps(t1i, t3r);
                yr[4 * s + 3] = _mm512_add_ps(t1r, t3i);
                yi[4 * s + 3] = _mm512_sub_ps(t1i, t3r);
            }
        }
    }
    else if (nsub == 1)
    {
        for (int p = 0; p < m; p++)
        {
            __m512 a0r = xr[p], a0i = xi[p], a1r, a1i, a2r, a2i, a3r, a3i;
            pywfs_cmul_v(xr[m + p], xi[m + p], tw_re[3 * p + 0], tw_im[3 * p + 0], &a1r, &a1i);
            pywfs_cmul_v(xr[2 * m + p], xi[2 * m + p], tw_re[3 * p + 1], tw_im[3 * p + 1], &a2r,
                         &a2i);
            pywfs_cmul_v(xr[3 * m + p], xi[3 * m + p], tw_re[3 * p + 2], tw_im[3 * p + 2], &a3r,
                         &a3i);
            __m512 t0r    = _mm512_add_ps(a0r, a2r), t0i = _mm512_add_ps(a0i, a2i);
            __m512 t1r    = _mm512_sub_ps(a0r, a2r), t1i = _mm512_sub_ps(a0i, a2i);
            __m512 t2r    = _mm512_add_ps(a1r, a3r), t2i = _mm512_add_ps(a1i, a3i);
            __m512 t3r    = _mm512_sub_ps(a1r, a3r), t3i = _mm512_sub_ps(a1i, a3i);
            yr[p]         = _mm512_add_ps(t0r, t2r);
            yi[p]         = _mm512_add_ps(t0i, t2i);
            yr[2 * m + p] = _mm512_sub_ps(t0r, t2r);
            yi[2 * m + p] = _mm512_sub_ps(t0i, t2i);
            if (!inv)
            {
                yr[m + p]     = _mm512_add_ps(t1r, t3i);
                yi[m + p]     = _mm512_sub_ps(t1i, t3r);
                yr[3 * m + p] = _mm512_sub_ps(t1r, t3i);
                yi[3 * m + p] = _mm512_add_ps(t1i, t3r);
            }
            else
            {
                yr[m + p]     = _mm512_sub_ps(t1r, t3i);
                yi[m + p]     = _mm512_add_ps(t1i, t3r);
                yr[3 * m + p] = _mm512_add_ps(t1r, t3i);
                yi[3 * m + p] = _mm512_sub_ps(t1i, t3r);
            }
        }
    }
    else
    {
        for (int p = 0; p < m; p++)
        {
            __m512 w1r = tw_re[3 * p + 0], w1i = tw_im[3 * p + 0];
            __m512 w2r = tw_re[3 * p + 1], w2i = tw_im[3 * p + 1];
            __m512 w3r = tw_re[3 * p + 2], w3i = tw_im[3 * p + 2];
            for (int s = 0; s < nsub; s++)
            {
                __m512 a0r = xr[s * m + p], a0i = xi[s * m + p], a1r, a1i, a2r, a2i, a3r, a3i;
                pywfs_cmul_v(xr[(s + nsub) * m + p], xi[(s + nsub) * m + p], w1r, w1i, &a1r, &a1i);
                pywfs_cmul_v(xr[(s + 2 * nsub) * m + p], xi[(s + 2 * nsub) * m + p], w2r, w2i, &a2r,
                             &a2i);
                pywfs_cmul_v(xr[(s + 3 * nsub) * m + p], xi[(s + 3 * nsub) * m + p], w3r, w3i, &a3r,
                             &a3i);
                __m512 t0r = _mm512_add_ps(a0r, a2r), t0i = _mm512_add_ps(a0i, a2i);
                __m512 t1r = _mm512_sub_ps(a0r, a2r), t1i = _mm512_sub_ps(a0i, a2i);
                __m512 t2r = _mm512_add_ps(a1r, a3r), t2i = _mm512_add_ps(a1i, a3i);
                __m512 t3r = _mm512_sub_ps(a1r, a3r), t3i = _mm512_sub_ps(a1i, a3i);
                int    o0  = (4 * s) * m + p;
                int    o1  = (4 * s + 1) * m + p;
                int    o2  = (4 * s + 2) * m + p;
                int    o3  = (4 * s + 3) * m + p;
                yr[o0]     = _mm512_add_ps(t0r, t2r);
                yi[o0]     = _mm512_add_ps(t0i, t2i);
                yr[o2]     = _mm512_sub_ps(t0r, t2r);
                yi[o2]     = _mm512_sub_ps(t0i, t2i);
                if (!inv)
                {
                    yr[o1] = _mm512_add_ps(t1r, t3i);
                    yi[o1] = _mm512_sub_ps(t1i, t3r);
                    yr[o3] = _mm512_sub_ps(t1r, t3i);
                    yi[o3] = _mm512_add_ps(t1i, t3r);
                }
                else
                {
                    yr[o1] = _mm512_sub_ps(t1r, t3i);
                    yi[o1] = _mm512_add_ps(t1i, t3r);
                    yr[o3] = _mm512_add_ps(t1r, t3i);
                    yi[o3] = _mm512_sub_ps(t1i, t3r);
                }
            }
        }
    }
}

static inline void pywfs_st_r8_last(
    const __m512 *__restrict xr,
    const __m512 *__restrict xi,
    __m512 *__restrict yr,
    __m512 *__restrict yi,
    int m,
    const __m512 *tw_re,
    const __m512 *tw_im,
    int inv)
{
    const __m512 sq2 = _mm512_set1_ps(0.70710678118654752440f);
    for (int p = 0; p < m; p++)
    {
        __m512        a0r = xr[p], a0i = xi[p];
        __m512        a1r, a1i, a2r, a2i, a3r, a3i, a4r, a4i, a5r, a5i, a6r, a6i, a7r, a7i;
        const __m512 *tr = tw_re + 7 * p;
        const __m512 *ti = tw_im + 7 * p;
        pywfs_cmul_v(xr[1 * m + p], xi[1 * m + p], tr[0], ti[0], &a1r, &a1i);
        pywfs_cmul_v(xr[2 * m + p], xi[2 * m + p], tr[1], ti[1], &a2r, &a2i);
        pywfs_cmul_v(xr[3 * m + p], xi[3 * m + p], tr[2], ti[2], &a3r, &a3i);
        pywfs_cmul_v(xr[4 * m + p], xi[4 * m + p], tr[3], ti[3], &a4r, &a4i);
        pywfs_cmul_v(xr[5 * m + p], xi[5 * m + p], tr[4], ti[4], &a5r, &a5i);
        pywfs_cmul_v(xr[6 * m + p], xi[6 * m + p], tr[5], ti[5], &a6r, &a6i);
        pywfs_cmul_v(xr[7 * m + p], xi[7 * m + p], tr[6], ti[6], &a7r, &a7i);

        __m512 p0r = _mm512_add_ps(a0r, a4r), p0i = _mm512_add_ps(a0i, a4i);
        __m512 p1r = _mm512_sub_ps(a0r, a4r), p1i = _mm512_sub_ps(a0i, a4i);
        __m512 p2r = _mm512_add_ps(a2r, a6r), p2i = _mm512_add_ps(a2i, a6i);
        __m512 p3r = _mm512_sub_ps(a2r, a6r), p3i = _mm512_sub_ps(a2i, a6i);
        __m512 e0r = _mm512_add_ps(p0r, p2r), e0i = _mm512_add_ps(p0i, p2i);
        __m512 e2r = _mm512_sub_ps(p0r, p2r), e2i = _mm512_sub_ps(p0i, p2i);
        __m512 e1r, e1i, e3r, e3i;
        if (!inv)
        {
            e1r = _mm512_add_ps(p1r, p3i);
            e1i = _mm512_sub_ps(p1i, p3r);
            e3r = _mm512_sub_ps(p1r, p3i);
            e3i = _mm512_add_ps(p1i, p3r);
        }
        else
        {
            e1r = _mm512_sub_ps(p1r, p3i);
            e1i = _mm512_add_ps(p1i, p3r);
            e3r = _mm512_add_ps(p1r, p3i);
            e3i = _mm512_sub_ps(p1i, p3r);
        }

        __m512 q0r = _mm512_add_ps(a1r, a5r), q0i = _mm512_add_ps(a1i, a5i);
        __m512 q1r = _mm512_sub_ps(a1r, a5r), q1i = _mm512_sub_ps(a1i, a5i);
        __m512 q2r = _mm512_add_ps(a3r, a7r), q2i = _mm512_add_ps(a3i, a7i);
        __m512 q3r = _mm512_sub_ps(a3r, a7r), q3i = _mm512_sub_ps(a3i, a7i);
        __m512 d0r = _mm512_add_ps(q0r, q2r), d0i = _mm512_add_ps(q0i, q2i);
        __m512 d2r = _mm512_sub_ps(q0r, q2r), d2i = _mm512_sub_ps(q0i, q2i);
        __m512 d1r, d1i, d3r, d3i, u1r, u1i, u2r, u2i, u3r, u3i;
        if (!inv)
        {
            d1r = _mm512_add_ps(q1r, q3i);
            d1i = _mm512_sub_ps(q1i, q3r);
            d3r = _mm512_sub_ps(q1r, q3i);
            d3i = _mm512_add_ps(q1i, q3r);
            u1r = _mm512_mul_ps(sq2, _mm512_add_ps(d1r, d1i));
            u1i = _mm512_mul_ps(sq2, _mm512_sub_ps(d1i, d1r));
            u2r = d2i;
            u2i = _mm512_sub_ps(_mm512_setzero_ps(), d2r);
            u3r = _mm512_mul_ps(sq2, _mm512_sub_ps(d3i, d3r));
            u3i = _mm512_sub_ps(_mm512_setzero_ps(), _mm512_mul_ps(sq2, _mm512_add_ps(d3r, d3i)));
        }
        else
        {
            d1r = _mm512_sub_ps(q1r, q3i);
            d1i = _mm512_add_ps(q1i, q3r);
            d3r = _mm512_add_ps(q1r, q3i);
            d3i = _mm512_sub_ps(q1i, q3r);
            u1r = _mm512_mul_ps(sq2, _mm512_sub_ps(d1r, d1i));
            u1i = _mm512_mul_ps(sq2, _mm512_add_ps(d1r, d1i));
            u2r = _mm512_sub_ps(_mm512_setzero_ps(), d2i);
            u2i = d2r;
            u3r = _mm512_sub_ps(_mm512_setzero_ps(), _mm512_mul_ps(sq2, _mm512_add_ps(d3r, d3i)));
            u3i = _mm512_mul_ps(sq2, _mm512_sub_ps(d3r, d3i));
        }

        yr[0 * m + p] = _mm512_add_ps(e0r, d0r);
        yi[0 * m + p] = _mm512_add_ps(e0i, d0i);
        yr[4 * m + p] = _mm512_sub_ps(e0r, d0r);
        yi[4 * m + p] = _mm512_sub_ps(e0i, d0i);
        yr[1 * m + p] = _mm512_add_ps(e1r, u1r);
        yi[1 * m + p] = _mm512_add_ps(e1i, u1i);
        yr[5 * m + p] = _mm512_sub_ps(e1r, u1r);
        yi[5 * m + p] = _mm512_sub_ps(e1i, u1i);
        yr[2 * m + p] = _mm512_add_ps(e2r, u2r);
        yi[2 * m + p] = _mm512_add_ps(e2i, u2i);
        yr[6 * m + p] = _mm512_sub_ps(e2r, u2r);
        yi[6 * m + p] = _mm512_sub_ps(e2i, u2i);
        yr[3 * m + p] = _mm512_add_ps(e3r, u3r);
        yi[3 * m + p] = _mm512_add_ps(e3i, u3i);
        yr[7 * m + p] = _mm512_sub_ps(e3r, u3r);
        yi[7 * m + p] = _mm512_sub_ps(e3i, u3i);
    }
}

static inline void pywfs_fft1d_v16(
    const pywfs_avx512_plan_t *__restrict pl,
    __m512 *__restrict ar,
    __m512 *__restrict ai,
    __m512 *__restrict br,
    __m512 *__restrict bi,
    int inv,
    int mid_pruned,
    __m512 **out_r,
    __m512 **out_i)
{
    const __m512 *tw_i = inv ? pl->tw_im_inv : pl->tw_im_fwd;
    const __m512 *tw_r = pl->tw_re;
    switch (pl->N)
    {
        case 48:
            /* Note: radix-3 middle third [16..32) is narrower than pupil [12..36), so always
             * run the full radix-3 Stage-1 butterfly even when mid_pruned == 1. */
            (void) mid_pruned;
            pywfs_st_r3_m1(ar, ai, br, bi, 16, inv);
            pywfs_st_r4(br, bi, ar, ai, 3, 4, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 12, 1, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 60:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 12, ai + 12, br, bi, 12);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 12, inv);
            pywfs_st_r3_tw(br, bi, ar, ai, 5, 4, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 15, 1, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 64:
            if (mid_pruned) pywfs_st_r4_m1_mid(ar + 16, ai + 16, br, bi, 16);
            else            pywfs_st_r4(ar, ai, br, bi, 1, 16, NULL, NULL, inv);
            pywfs_st_r4(br, bi, ar, ai, 4, 4, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 16, 1, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 80:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 16, ai + 16, br, bi, 16);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 16, inv);
            pywfs_st_r4(br, bi, ar, ai, 5, 4, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 20, 1, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 96:
            /* Note: radix-3 middle third [32..64) is narrower than pupil [24..72), so always
             * run the full radix-3 Stage-1 butterfly even when mid_pruned == 1. */
            (void) mid_pruned;
            pywfs_st_r3_m1(ar, ai, br, bi, 32, inv);
            pywfs_st_r4(br, bi, ar, ai, 3, 8, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r8_last(ar, ai, br, bi, 12, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 120:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 24, ai + 24, br, bi, 24);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 24, inv);
            pywfs_st_r3_tw(br, bi, ar, ai, 5, 8, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r8_last(ar, ai, br, bi, 15, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 128:
            if (mid_pruned) pywfs_st_r4_m1_mid(ar + 32, ai + 32, br, bi, 32);
            else            pywfs_st_r4(ar, ai, br, bi, 1, 32, NULL, NULL, inv);
            pywfs_st_r4(br, bi, ar, ai, 4, 8, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r8_last(ar, ai, br, bi, 16, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 160:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 32, ai + 32, br, bi, 32);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 32, inv);
            pywfs_st_r4(br, bi, ar, ai, 5, 8, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r8_last(ar, ai, br, bi, 20, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            *out_r = br;
            *out_i = bi;
            return;
        case 192:
            /* Radix-3 middle third [64..128) is narrower than pupil [48..144) -> full Stage 1 */
            (void) mid_pruned;
            pywfs_st_r3_m1(ar, ai, br, bi, 64, inv);
            pywfs_st_r4(br, bi, ar, ai, 3, 16, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 12, 4, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            pywfs_st_r4(br, bi, ar, ai, 48, 1, tw_r + pl->tw_off[3], tw_i + pl->tw_off[3], inv);
            *out_r = ar;
            *out_i = ai;
            return;
        case 240:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 48, ai + 48, br, bi, 48);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 48, inv);
            pywfs_st_r3_tw(br, bi, ar, ai, 5, 16, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 15, 4, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            pywfs_st_r4(br, bi, ar, ai, 60, 1, tw_r + pl->tw_off[3], tw_i + pl->tw_off[3], inv);
            *out_r = ar;
            *out_i = ai;
            return;
        case 256:
            if (mid_pruned) pywfs_st_r4_m1_mid(ar + 64, ai + 64, br, bi, 64);
            else            pywfs_st_r4(ar, ai, br, bi, 1, 64, NULL, NULL, inv);
            pywfs_st_r4(br, bi, ar, ai, 4, 16, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 16, 4, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            pywfs_st_r4(br, bi, ar, ai, 64, 1, tw_r + pl->tw_off[3], tw_i + pl->tw_off[3], inv);
            *out_r = ar;
            *out_i = ai;
            return;
        case 320:
            if (mid_pruned) pywfs_st_r5_m1_mid3(ar + 64, ai + 64, br, bi, 64);
            else            pywfs_st_r5_m1(ar, ai, br, bi, 64, inv);
            pywfs_st_r4(br, bi, ar, ai, 5, 16, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 20, 4, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            pywfs_st_r4(br, bi, ar, ai, 80, 1, tw_r + pl->tw_off[3], tw_i + pl->tw_off[3], inv);
            *out_r = ar;
            *out_i = ai;
            return;
        case 384:
            /* Radix-3 middle third [128..256) is narrower than pupil [96..288) -> full Stage 1 */
            (void) mid_pruned;
            pywfs_st_r3_m1(ar, ai, br, bi, 128, inv);
            pywfs_st_r4(br, bi, ar, ai, 3, 32, tw_r + pl->tw_off[1], tw_i + pl->tw_off[1], inv);
            pywfs_st_r4(ar, ai, br, bi, 12, 8, tw_r + pl->tw_off[2], tw_i + pl->tw_off[2], inv);
            pywfs_st_r8_last(br, bi, ar, ai, 48, tw_r + pl->tw_off[3], tw_i + pl->tw_off[3], inv);
            *out_r = ar;
            *out_i = ai;
            return;
        default:
            *out_r = ar;
            *out_i = ai;
            return;
    }
}

#endif /* __AVX512F__ */
#endif /* PYWFS_FFT_AVX512_H */
