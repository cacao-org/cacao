// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    measure_dyn_resp_util.c
 * @brief   High-precision timing, semaphore wait, phase/mode schedule ordering,
 *          PRNG, and filesystem helpers for cacaoac-measdynresp.
 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "measure_dyn_resp_internal.h"

void mdr_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *processinfo)
{
    uint64_t now = mdr_now_ns();
    if (now >= target_ns)
    {
        return;
    }

    uint64_t spin_ns = (uint64_t) spin_us * 1000ULL;
    if (target_ns - now > spin_ns)
    {
        uint64_t        wake_ns = target_ns - spin_ns;
        struct timespec ts_wake;
        ts_wake.tv_sec  = (time_t) (wake_ns / 1000000000ULL);
        ts_wake.tv_nsec = (long) (wake_ns % 1000000000ULL);

        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts_wake, NULL) == EINTR)
        {
            if (mdr_exit_requested(processinfo))
            {
                return;
            }
        }
    }

    while (mdr_now_ns() < target_ns)
    {
        if (mdr_exit_requested(processinfo))
        {
            return;
        }
        MDR_CPU_PAUSE();
    }
}

int mdr_semwait_timeout(IMAGE *im, int semidx, double timeout_s, PROCESSINFO *processinfo)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t add_ns = (uint64_t) (timeout_s * 1.0e9);
    uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
    ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
    ts.tv_nsec      = (long) (nsec % 1000000000ULL);

    for (;;)
    {
        int rc = ImageStreamIO_semtimedwait(im, semidx, &ts);
        if (rc == 0)
        {
            return 0;
        }
        if (errno == EINTR)
        {
            if (mdr_exit_requested(processinfo))
            {
                return -2;
            }
            continue;
        }
        return -1;
    }
}

int mdr_cmp_double_asc(const void *a, const void *b)
{
    double da = *(const double *) a;
    double db = *(const double *) b;
    return (da > db) - (da < db);
}

static uint32_t mdr_bitrev32(uint32_t v)
{
    v = ((v >> 1) & 0x55555555u) | ((v & 0x55555555u) << 1);
    v = ((v >> 2) & 0x33333333u) | ((v & 0x33333333u) << 2);
    v = ((v >> 4) & 0x0F0F0F0Fu) | ((v & 0x0F0F0F0Fu) << 4);
    v = ((v >> 8) & 0x00FF00FFu) | ((v & 0x00FF00FFu) << 8);
    return (v >> 16) | (v << 16);
}

typedef struct
{
    uint32_t idx;
    uint32_t key;
} MDR_PHASE_KEY;

static int mdr_cmp_phase_key(const void *a, const void *b)
{
    uint32_t ka = ((const MDR_PHASE_KEY *) a)->key;
    uint32_t kb = ((const MDR_PHASE_KEY *) b)->key;
    return (ka > kb) - (ka < kb);
}

void mdr_build_phase_order(uint32_t *order, uint32_t n_subfr, uint32_t phaseorder)
{
    if (phaseorder == 0 && n_subfr > 1)
    {
        MDR_PHASE_KEY *keys = (MDR_PHASE_KEY *) malloc(sizeof(MDR_PHASE_KEY) * n_subfr);
        if (keys != NULL)
        {
            for (uint32_t i = 0; i < n_subfr; i++)
            {
                keys[i].idx = i;
                keys[i].key = mdr_bitrev32(i);
            }
            qsort(keys, n_subfr, sizeof(MDR_PHASE_KEY), mdr_cmp_phase_key);
            for (uint32_t i = 0; i < n_subfr; i++)
            {
                order[i] = keys[i].idx;
            }
            free(keys);
            return;
        }
    }

    for (uint32_t i = 0; i < n_subfr; i++)
    {
        order[i] = i;
    }
}

static uint64_t mdr_xorshift64(uint64_t *state)
{
    uint64_t x = *state;
    if (x == 0)
    {
        x = 0x9E3779B97F4A7C15ULL;
    }
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *state = x;
    return x;
}

double mdr_rand_u01(uint64_t *state)
{
    uint64_t r = mdr_xorshift64(state) >> 11;
    return ((double) r + 0.5) * (1.0 / 9007199254740992.0);
}

void mdr_shuffle_modes(uint32_t *seq, uint32_t n_modes, uint64_t seed)
{
    for (uint32_t i = 0; i < n_modes; i++)
    {
        seq[i] = i;
    }
    if (seed == 0 || n_modes < 2)
    {
        return;
    }
    uint64_t rng = seed * 0xBF58476D1CE4E5B9ULL + 0x94D049BB133111EBULL;
    for (uint32_t i = n_modes - 1; i > 0; i--)
    {
        uint32_t j = (uint32_t) (mdr_xorshift64(&rng) % (uint64_t) (i + 1));
        uint32_t t = seq[i];
        seq[i]     = seq[j];
        seq[j]     = t;
    }
}

int mdr_mkdir_p(const char *path)
{
    if (path == NULL || path[0] == '\0')
    {
        return 0;
    }
    char tmp[STRINGMAXLEN_FULLFILENAME];
    snprintf(tmp, sizeof(tmp), "%s", path);
    size_t len = strlen(tmp);
    while (len > 1 && tmp[len - 1] == '/')
    {
        tmp[len - 1] = '\0';
        len--;
    }
    for (char *p = tmp + 1; *p != '\0'; p++)
    {
        if (*p == '/')
        {
            *p = '\0';
            if (mkdir(tmp, 0775) != 0 && errno != EEXIST)
            {
                return -1;
            }
            *p = '/';
        }
    }
    if (mkdir(tmp, 0775) != 0 && errno != EEXIST)
    {
        return -1;
    }
    return 0;
}

void mdr_ensure_parent_dir(const char *filepath)
{
    const char *slash = strrchr(filepath, '/');
    if (slash == NULL || slash == filepath)
    {
        return;
    }
    char   dir[STRINGMAXLEN_FULLFILENAME];
    size_t dlen = (size_t) (slash - filepath);
    if (dlen >= sizeof(dir))
    {
        dlen = sizeof(dir) - 1;
    }
    memcpy(dir, filepath, dlen);
    dir[dlen] = '\0';
    mdr_mkdir_p(dir);
}
