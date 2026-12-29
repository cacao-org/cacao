// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    dm_preshaper_timing.c
 * @brief   High-rate pacing and dual-semaphore watcher helpers for AOloopControl_DM_preshaper
 */

#include <errno.h>
#include <semaphore.h>
#include <stdint.h>
#include <time.h>

#include "dm_preshaper_internal.h"

void dmps_sleep_until_ns(uint64_t target_ns, uint32_t spin_us, PROCESSINFO *processinfo)
{
    uint64_t now = dmps_now_ns();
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
            if (dmps_exit_requested(processinfo))
            {
                return;
            }
        }
    }

    while (dmps_now_ns() < target_ns)
    {
        if (dmps_exit_requested(processinfo))
        {
            return;
        }
        DMPS_CPU_PAUSE();
    }
}

int dmps_semwait_ms(IMAGE *im, int semidx, uint64_t timeout_ms, PROCESSINFO *processinfo)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t add_ns = timeout_ms * 1000000ULL;
    uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
    ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
    ts.tv_nsec      = (long) (nsec % 1000000000ULL);

    int rc = ImageStreamIO_semtimedwait(im, semidx, &ts);
    if (rc == 0)
    {
        return 0;
    }
    if (errno == EINTR && dmps_exit_requested(processinfo))
    {
        return -2;
    }
    return 1; /* timeout or interrupted */
}

void *dmps_sem_watcher_fn(void *arg)
{
    DMPS_SEM_WATCHER *w = (DMPS_SEM_WATCHER *) arg;
    while (!__atomic_load_n(w->stop_flag, __ATOMIC_ACQUIRE) && !dmps_exit_requested(w->pinfo))
    {
        int wrc = dmps_semwait_ms(w->im, w->sem_idx, 20ULL, w->pinfo);
        if (wrc == -2 || __atomic_load_n(w->stop_flag, __ATOMIC_ACQUIRE) ||
            dmps_exit_requested(w->pinfo))
        {
            sem_post(w->wake_sem);
            break;
        }
        if (wrc == 0)
        {
            if (w->is_counter)
            {
                __atomic_add_fetch(w->pending, 1, __ATOMIC_RELEASE);
            }
            else
            {
                __atomic_store_n(w->pending, 1, __ATOMIC_RELEASE);
            }
            sem_post(w->wake_sem);
        }
    }
    return NULL;
}

int dmps_wake_wait_ms(sem_t *wake_sem, uint64_t timeout_ms, PROCESSINFO *processinfo)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t add_ns = timeout_ms * 1000000ULL;
    uint64_t nsec   = (uint64_t) ts.tv_nsec + add_ns;
    ts.tv_sec      += (time_t) (nsec / 1000000000ULL);
    ts.tv_nsec      = (long) (nsec % 1000000000ULL);

    if (sem_timedwait(wake_sem, &ts) == 0)
    {
        return 0;
    }
    if (errno == EINTR && dmps_exit_requested(processinfo))
    {
        return -2;
    }
    return 1;
}
