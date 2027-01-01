// SPDX-FileCopyrightText: 2026 Olivier Guyon et al
//
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file    modalstatsTUI.c
 * @brief   Standalone modal statistics TUI — ANSI-native, no CLIcore/ncurses
 *
 * Connects directly to ImageStreamIO shared-memory streams and uses raw
 * ANSI escape sequences via fpsCTRL_ansi.h with poll()-paced input.
 */

#include <errno.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ImageStreamIO/ImageStreamIO.h"
#include "fpsCTRL/fpsCTRL_ansi.h"
#include "milk_config.h"
#include "milk_help.h"
#include "modalstatsTUI.h"
#include "../modalbudget/mbudget_internal.h"

/* Storage for ansi raw-mode state (required by fpsCTRL_ansi.h) */
struct termios ansi__orig_termios;
int            ansi__raw_active = 0;
int            ansi__orig_flags = -1;

static volatile sig_atomic_t g_keep_running = 1;

static void tui_signal_handler(int sig)
{
    if (sig == SIGINT || sig == SIGTERM || sig == SIGHUP)
    {
        g_keep_running = 0;
        return;
    }

    static const char reset_seq[] = "\033[?25h\033[?7h\033[0m\n";
    if (write(STDERR_FILENO, reset_seq, sizeof(reset_seq) - 1) < 0)
    {
    }
    if (ansi__raw_active)
    {
        if (ansi__orig_flags >= 0)
        {
            fcntl(STDIN_FILENO, F_SETFL, ansi__orig_flags);
        }
        tcsetattr(STDIN_FILENO, TCSAFLUSH, &ansi__orig_termios);
    }

    struct sigaction sa_dfl;
    sa_dfl.sa_handler = SIG_DFL;
    sigemptyset(&sa_dfl.sa_mask);
    sa_dfl.sa_flags = 0;
    sigaction(sig, &sa_dfl, NULL);
    raise(sig);
}

static void install_signal_handlers(void)
{
    struct sigaction sa;
    sa.sa_handler = tui_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);
    sigaction(SIGSEGV, &sa, NULL);
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGABRT, &sa, NULL);
}

/* =========================================================
 * Atomic single-syscall ANSI frame buffer
 * ========================================================= */

#define TUI_FRAMEBUF_SIZE (256 * 1024)

static char   g_framebuf[TUI_FRAMEBUF_SIZE];
static size_t g_framebuf_len = 0;

static inline void fb_reset(void)
{
    g_framebuf_len = 0;
}

static inline void fb_append_buf(const char *s, size_t n)
{
    if (n == 0 || g_framebuf_len >= TUI_FRAMEBUF_SIZE - 1)
    {
        return;
    }
    size_t avail = (TUI_FRAMEBUF_SIZE - 1) - g_framebuf_len;
    if (n > avail)
    {
        n = avail;
    }
    __builtin_memcpy(g_framebuf + g_framebuf_len, s, n);
    g_framebuf_len += n;
}

#define fb_append_lit(lit) fb_append_buf((lit), sizeof(lit) - 1)

__attribute__((format(printf, 1, 2))) static inline void ansi_printfw(const char *fmt, ...)
{
    if (g_framebuf_len >= TUI_FRAMEBUF_SIZE - 1)
    {
        return;
    }
    size_t  avail = TUI_FRAMEBUF_SIZE - g_framebuf_len;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(g_framebuf + g_framebuf_len, avail, fmt, ap);
    va_end(ap);
    if (n > 0)
    {
        size_t written = (size_t) n;
        if (written >= avail)
        {
            written = avail - 1;
        }
        g_framebuf_len += written;
    }
}

static inline void ansi_newline(void)
{
    fb_append_lit("\033[K\r\n");
}

static inline void fb_home(void)
{
    fb_append_lit("\033[H");
}

static inline void fb_bold_on(void)
{
    fb_append_lit("\033[1m");
}

static inline void fb_bold_off(void)
{
    fb_append_lit("\033[22m");
}

static inline void fb_setcolor(int idx)
{
    if (idx == 0)
    {
        return;
    }
    ansi_detect_color_level();
    if (ansi__color_level >= 3)
    {
        switch (idx)
        {
        case 2:
            fb_append_lit("\033[38;2;80;220;80m");
            break;
        case 3:
            fb_append_lit("\033[38;2;220;200;0m");
            break;
        case 4:
            fb_append_lit("\033[38;2;240;60;60m");
            break;
        case 5:
            fb_append_lit("\033[38;2;200;80;220m");
            break;
        case 6:
            fb_append_lit("\033[38;2;96;165;250m");
            break;
        case 7:
            fb_append_lit("\033[38;2;34;211;238m");
            break;
        case 8:
            fb_append_lit("\033[38;2;148;163;184m");
            break;
        case 9:
            fb_append_lit("\033[38;2;251;146;60m");
            break;
        case 10:
            fb_append_lit("\033[38;2;100;116;139m");
            break;
        case 11:
            fb_append_lit("\033[38;2;248;250;252m");
            break;
        case 12:
            fb_append_lit("\033[38;2;100;255;100m");
            break;
        case 13:
            fb_append_lit("\033[38;2;59;130;246m");
            break;
        default:
            break;
        }
    }
    else if (ansi__color_level == 2)
    {
        switch (idx)
        {
        case 2:
            fb_append_lit("\033[38;5;114m");
            break;
        case 3:
            fb_append_lit("\033[38;5;220m");
            break;
        case 4:
            fb_append_lit("\033[38;5;203m");
            break;
        case 5:
            fb_append_lit("\033[38;5;176m");
            break;
        case 6:
            fb_append_lit("\033[38;5;75m");
            break;
        case 7:
            fb_append_lit("\033[38;5;44m");
            break;
        case 8:
            fb_append_lit("\033[38;5;246m");
            break;
        case 9:
            fb_append_lit("\033[38;5;208m");
            break;
        case 10:
            fb_append_lit("\033[38;5;240m");
            break;
        case 11:
            fb_append_lit("\033[38;5;255m");
            break;
        case 12:
            fb_append_lit("\033[38;5;119m");
            break;
        case 13:
            fb_append_lit("\033[38;5;33m");
            break;
        default:
            break;
        }
    }
    else
    {
        switch (idx)
        {
        case 2:
            fb_append_lit("\033[32m");
            break;
        case 3:
            fb_append_lit("\033[33m");
            break;
        case 4:
            fb_append_lit("\033[31m");
            break;
        case 5:
            fb_append_lit("\033[35m");
            break;
        case 6:
            fb_append_lit("\033[94m");
            break;
        case 7:
            fb_append_lit("\033[36m");
            break;
        case 8:
            fb_append_lit("\033[90m");
            break;
        case 9:
            fb_append_lit("\033[33m");
            break;
        case 10:
            fb_append_lit("\033[90m");
            break;
        case 11:
            fb_append_lit("\033[97m");
            break;
        case 12:
            fb_append_lit("\033[92m");
            break;
        case 13:
            fb_append_lit("\033[34m");
            break;
        default:
            break;
        }
    }
}

static inline void fb_unsetcolor(int idx)
{
    if (idx != 0)
    {
        fb_append_lit("\033[39m");
    }
}

static inline void fb_setbg(int kind)
{
    ansi_detect_color_level();
    if (ansi__color_level >= 3)
    {
        switch (kind)
        {
        case 1:
            fb_append_lit("\033[48;2;19;28;46m");
            break;
        case 2:
            fb_append_lit("\033[48;2;30;44;68m");
            break;
        case 3:
            fb_append_lit("\033[48;2;16;24;39m");
            break;
        default:
            break;
        }
    }
    else if (ansi__color_level == 2)
    {
        switch (kind)
        {
        case 1:
            fb_append_lit("\033[48;5;235m");
            break;
        case 2:
            fb_append_lit("\033[48;5;237m");
            break;
        case 3:
            fb_append_lit("\033[48;5;234m");
            break;
        default:
            break;
        }
    }
    else if (kind == 2)
    {
        fb_append_lit("\033[7m");
    }
}

static inline void fb_reset_attrs(void)
{
    fb_append_lit("\033[0m");
}

static inline void fb_repeat_str(const char *s, size_t slen, int count)
{
    for (int i = 0; i < count; i++)
    {
        fb_append_buf(s, slen);
    }
}

static size_t g_box_row_start = 0;

static inline void fb_box_begin(int bg_kind)
{
    g_box_row_start = g_framebuf_len;
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x82");
    fb_unsetcolor(10);
    if (bg_kind > 0)
    {
        fb_setbg(bg_kind);
    }
    fb_append_lit(" ");
}

static void fb_box_end(int box_w)
{
    /* Count visible terminal columns written since g_box_row_start (skip ANSI CSI, count UTF-8).
     * If a line exceeds box_w - 1 visible columns (e.g., on narrow 80-col terminals), truncate
     * cleanly at the exact UTF-8 character boundary so lines never wrap or tear. */
    int max_vis = box_w - 1;
    int vis     = 0;
    for (size_t i = g_box_row_start; i < g_framebuf_len;)
    {
        unsigned char c = (unsigned char) g_framebuf[i];
        if (c == 0x1b && (i + 1) < g_framebuf_len && g_framebuf[i + 1] == '[')
        {
            i += 2;
            while (i < g_framebuf_len)
            {
                unsigned char t = (unsigned char) g_framebuf[i++];
                if (t >= 0x40 && t <= 0x7e)
                {
                    break;
                }
            }
            continue;
        }
        if ((c & 0xc0u) != 0x80u)
        {
            if (vis >= max_vis)
            {
                g_framebuf_len = i;
                break;
            }
            vis++;
        }
        i++;
    }
    int pad = max_vis - vis;
    if (pad > 0)
    {
        fb_repeat_str(" ", 1, pad);
    }
    fb_reset_attrs();
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x82");
    fb_unsetcolor(10);
    ansi_newline();
}

static inline void fb_flush(void)
{
    fb_append_lit("\033[J");
    size_t off = 0;
    while (off < g_framebuf_len)
    {
        ssize_t w = write(STDOUT_FILENO, g_framebuf + off, g_framebuf_len - off);
        if (w < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                struct pollfd wpfd = { .fd = STDOUT_FILENO, .events = POLLOUT, .revents = 0 };
                if (poll(&wpfd, 1, 100) > 0)
                {
                    continue;
                }
            }
            break;
        }
        off += (size_t) w;
    }
    g_framebuf_len = 0;
}

static inline void ansi_get_termsize(unsigned short *rows, unsigned short *cols)
{
    struct winsize ws;

    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) == 0 && ws.ws_row > 0 && ws.ws_col > 0)
    {
        *rows = ws.ws_row;
        *cols = ws.ws_col;
    }
    else
    {
        *rows = 24;
        *cols = 80;
    }
}

/* =========================================================
 * Display state
 * ========================================================= */

static int MODALTUI_PF          = 0;
static int MODALTUI_DMfilt      = 0;
static int MODALTUI_BUDGET      = 0; /* 1 = Live Modal Variance Budget view */
static int MODALTUI_BUDGET_VAR  = 0; /* 0 = RMS [nm], 1 = Variance [nm^2] */
static int MODALTUI_BUDGET_BAND = 1; /* 1 = Show 6-band spatial-order strip */
static int MODALTUI_BUDGET_SORT = 0; /* 0=MODE, 1=TOT, 2=LAG, 3=PHOT, 4=VIB, 5=OVSH */

enum
{
    BSORT_MODE = 0,
    BSORT_TOT  = 1,
    BSORT_LAG  = 2,
    BSORT_PHOT = 3,
    BSORT_VIB  = 4,
    BSORT_OVSH = 5,
    BSORT_N    = 6
};

static const char *const g_bsort_labels[BSORT_N] = {
    "MODE", "TOT", "LAG", "PHOT", "VIB", "OVSH"
};

typedef struct
{
    long  modeindex;
    long  NBmode;
    long  pscaleindex;
    float pscale;
    int   sort_dirty;
} MODALSTATSTRUCT;

/* =========================================================
 * Stream helpers (ImageStreamIO only)
 * ========================================================= */

static int connect_loop_stream(IMAGE *im, int required, int loopindex, const char *sfx)
{
    char name[256];
    snprintf(name, sizeof(name), "aol%d_%s", loopindex, sfx);
    memset(im, 0, sizeof(*im));
    if (ImageStreamIO_read_sharedmem_image_toIMAGE(name, im) != IMAGESTREAMIO_SUCCESS)
    {
        im->used = 0;
        if (required)
        {
            fprintf(stderr, "cacao-modalstatsTUI-bin: cannot open stream '%s'\n", name);
            return -1;
        }
        return 0;
    }
    return 0;
}

static int connect_or_create_2Df32(IMAGE *im, uint32_t nbmode, int loopindex, const char *sfx)
{
    char name[256];
    snprintf(name, sizeof(name), "aol%d_%s", loopindex, sfx);
    memset(im, 0, sizeof(*im));
    if (ImageStreamIO_read_sharedmem_image_toIMAGE(name, im) == IMAGESTREAMIO_SUCCESS)
    {
        return 0;
    }
    uint32_t size[2] = { nbmode, 1 };
    if (ImageStreamIO_createIm_gpu(im, name, 2, size, _DATATYPE_FLOAT, -1, 1, 10, 0, MATH_DATA,
                                   0) != IMAGESTREAMIO_SUCCESS)
    {
        im->used = 0;
        fprintf(stderr, "cacao-modalstatsTUI-bin: cannot create stream '%s'\n", name);
        return -1;
    }
    return 0;
}

static void close_stream(IMAGE *im)
{
    if (im->used)
    {
        ImageStreamIO_closeIm(im);
    }
}

/* =========================================================
 * Key handler
 * ========================================================= */

static int modalstats_TUI_process_user_key(int ch, MODALSTATSTRUCT *mstatstruct)
{
    int loopOK = 1;

    switch (ch)
    {
    case 'x':
    case 'q':
        loopOK = 0;
        break;

    case ANSI_KEY_UP:
        mstatstruct->modeindex--;
        if (mstatstruct->modeindex < 0)
        {
            mstatstruct->modeindex = 0;
        }
        break;

    case ANSI_KEY_DOWN:
        mstatstruct->modeindex++;
        if (mstatstruct->modeindex > mstatstruct->NBmode - 1)
        {
            mstatstruct->modeindex = mstatstruct->NBmode - 1;
        }
        break;

    case ANSI_KEY_PGUP:
        mstatstruct->modeindex -= 10;
        if (mstatstruct->modeindex < 0)
        {
            mstatstruct->modeindex = 0;
        }
        break;

    case ANSI_KEY_PGDN:
        mstatstruct->modeindex += 10;
        if (mstatstruct->modeindex > mstatstruct->NBmode - 1)
        {
            mstatstruct->modeindex = mstatstruct->NBmode - 1;
        }
        break;

    case ANSI_KEY_HOME:
        mstatstruct->modeindex = 0;
        break;

    case ANSI_KEY_END:
        mstatstruct->modeindex = mstatstruct->NBmode - 1;
        break;

    case '+':
        mstatstruct->pscaleindex++;
        mstatstruct->pscale = powf(10.0f, (float) mstatstruct->pscaleindex);
        break;

    case '-':
        mstatstruct->pscaleindex--;
        mstatstruct->pscale = powf(10.0f, (float) mstatstruct->pscaleindex);
        break;

    case 'P':
        MODALTUI_PF = 1;
        break;

    case 'p':
        MODALTUI_PF = 0;
        break;

    case 'F':
        MODALTUI_DMfilt = 1;
        break;

    case 'f':
        MODALTUI_DMfilt = 0;
        break;

    case 'B':
        MODALTUI_BUDGET         = 1;
        mstatstruct->sort_dirty = 1;
        break;

    case 'b':
        MODALTUI_BUDGET = 0;
        break;

    case 'U':
    case 'u':
        MODALTUI_BUDGET_VAR = !MODALTUI_BUDGET_VAR;
        break;

    case 'R':
    case 'r':
        MODALTUI_BUDGET_BAND = !MODALTUI_BUDGET_BAND;
        break;

    case 'S':
        MODALTUI_BUDGET_SORT    = (MODALTUI_BUDGET_SORT + 1) % BSORT_N;
        mstatstruct->modeindex  = 0;
        mstatstruct->sort_dirty = 1;
        break;

    case 's':
        MODALTUI_BUDGET_SORT    = BSORT_MODE;
        mstatstruct->modeindex  = 0;
        mstatstruct->sort_dirty = 1;
        break;

    default:
        break;
    }

    return loopOK;
}

/* =========================================================
 * Modal Budget View helpers (reads aol<N>_modal_varbudget)
 * ========================================================= */

static inline double mb_safe_pos(float v)
{
    return (isfinite(v) && v > 0.0f) ? (double) v : 0.0;
}

static void compute_stacked_bar_counts(const double *vals, int n_comp, int width, int *counts)
{
    double tot = 0.0;
    for (int i = 0; i < n_comp; i++)
    {
        counts[i] = 0;
        if (vals[i] > 0.0)
        {
            tot += vals[i];
        }
    }
    if (tot <= 1e-12 || width <= 0)
    {
        return;
    }

    double rem_frac[8];
    int    sum_i = 0;
    for (int i = 0; i < n_comp; i++)
    {
        double raw  = (vals[i] > 0.0) ? ((double) width * vals[i] / tot) : 0.0;
        counts[i]   = (int) floor(raw);
        rem_frac[i] = raw - (double) counts[i];
        sum_i += counts[i];
    }
    int rem = width - sum_i;
    while (rem > 0)
    {
        int    best   = -1;
        double best_f = -1.0;
        for (int i = 0; i < n_comp; i++)
        {
            if (rem_frac[i] > best_f)
            {
                best_f = rem_frac[i];
                best   = i;
            }
        }
        if (best < 0)
        {
            break;
        }
        counts[best]++;
        rem_frac[best] = -1.0;
        rem--;
    }
}

static void fb_draw_stacked_bar(const double *vals, const int *colors, int n_comp, int width)
{
    int counts[8];
    compute_stacked_bar_counts(vals, n_comp, width, counts);
    int drawn = 0;
    for (int i = 0; i < n_comp; i++)
    {
        if (counts[i] > 0)
        {
            fb_setcolor(colors[i]);
            fb_repeat_str("\xe2\x96\x88", 3, counts[i]); /* UTF-8 '█' */
            fb_unsetcolor(colors[i]);
            drawn += counts[i];
        }
    }
    if (drawn < width)
    {
        fb_setcolor(10);
        fb_repeat_str("\xc2\xb7", 2, width - drawn); /* UTF-8 '·' */
        fb_unsetcolor(10);
    }
}

static const float *g_sort_arr    = NULL;
static size_t       g_sort_stride = 0;
static int          g_sort_col    = MB_COL_TOT_SKY;

static int cmp_budget_mode_desc(const void *pa, const void *pb)
{
    uint32_t ia = *(const uint32_t *) pa;
    uint32_t ib = *(const uint32_t *) pb;
    double   va = mb_safe_pos(g_sort_arr[(size_t) g_sort_col * g_sort_stride + ia]);
    double   vb = mb_safe_pos(g_sort_arr[(size_t) g_sort_col * g_sort_stride + ib]);
    if (g_sort_col == MB_COL_PHOT)
    {
        va += mb_safe_pos(g_sort_arr[(size_t) MB_COL_RON * g_sort_stride + ia]);
        vb += mb_safe_pos(g_sort_arr[(size_t) MB_COL_RON * g_sort_stride + ib]);
    }
    if (vb > va)
    {
        return 1;
    }
    if (vb < va)
    {
        return -1;
    }
    return (ia < ib) ? -1 : ((ia > ib) ? 1 : 0);
}

static int build_band_edges(uint32_t nbmode, uint32_t edges[7])
{
    if (nbmode >= 1232)
    {
        static const uint32_t std_edges[6] = { 0, 16, 64, 256, 600, 1232 };
        int                   nb           = 0;
        for (int i = 0; i < 6; i++)
        {
            if (std_edges[i] < nbmode)
            {
                edges[nb++] = std_edges[i];
            }
        }
        edges[nb] = nbmode;
        return nb;
    }
    if (nbmode <= 6)
    {
        edges[0] = 0;
        edges[1] = nbmode;
        return 1;
    }
    int nb = (nbmode >= 48) ? 5 : 4;
    edges[0] = 0;
    for (int i = 1; i < nb; i++)
    {
        double   frac = (double) i / (double) nb;
        uint32_t e    = (uint32_t) lround((double) nbmode * frac * frac);
        if (e <= edges[i - 1])
        {
            e = edges[i - 1] + 1;
        }
        if (e >= nbmode)
        {
            e = nbmode - 1;
        }
        edges[i] = e;
    }
    edges[nb] = nbmode;
    return nb;
}

static void format_budget_val(char *buf, size_t sz, double var_nm2)
{
    double v = MODALTUI_BUDGET_VAR ? var_nm2 : sqrt(var_nm2);
    if (v >= 9999.5)
    {
        snprintf(buf, sz, "%5.0f", v);
    }
    else if (v >= 999.5)
    {
        snprintf(buf, sz, "%5.0f", v);
    }
    else if (v >= 99.95)
    {
        snprintf(buf, sz, "%5.1f", v);
    }
    else
    {
        snprintf(buf, sz, "%5.2f", v);
    }
}

static void render_budget_view(int                    loopindex,
                               unsigned short         wrow,
                               unsigned short         wcol,
                               const MODALSTATSTRUCT *mstatstruct,
                               const IMAGE           *imBudget,
                               double                 update_dt_ms,
                               const float           *gain_arr,
                               const float           *mult_arr,
                               const float           *pfmix_arr,
                               const uint32_t        *order_idx,
                               long                  *mioffset_io)
{
    int box_w = (int) wcol;
    if (box_w > 142)
    {
        box_w = 142;
    }
    if (box_w < 78)
    {
        box_w = 78;
    }

    int show_bar_col = (box_w >= 114);
    int bar_w        = (box_w >= 136) ? 28 : ((box_w >= 124) ? 18 : 12);
    int show_tag_col = (box_w >= 128);
    int show_bands   = (MODALTUI_BUDGET_BAND && wrow >= 20 && box_w >= 100);

    int budget_ok = (imBudget->used && imBudget->md != NULL &&
                     imBudget->md->datatype == _DATATYPE_FLOAT && imBudget->md->naxis >= 2 &&
                     imBudget->md->size[0] >= (uint32_t) mstatstruct->NBmode &&
                     imBudget->md->size[1] >= MB_N_COLS);

    /* Top border */
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x8c");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\x90");
    fb_unsetcolor(10);
    ansi_newline();

    /* Header row 1 */
    fb_box_begin(1);
    fb_bold_on();
    fb_setcolor(11);
    ansi_printfw("cacao-modalstatsTUI ");
    fb_setcolor(7);
    ansi_printfw("[Loop %d]", loopindex);
    fb_bold_off();
    fb_setcolor(8);
    ansi_printfw("   VIEW: ");
    fb_bold_on();
    fb_setcolor(2);
    ansi_printfw("[B] BUDGET");
    fb_bold_off();
    fb_setcolor(8);
    ansi_printfw("  [b] Classic  [U] %s  [S] Sort:%-4s  [R] Bands:%s  [x] Exit",
                 MODALTUI_BUDGET_VAR ? "nm^2" : "nm  ", g_bsort_labels[MODALTUI_BUDGET_SORT],
                 MODALTUI_BUDGET_BAND ? "ON " : "OFF");
    fb_box_end(box_w);

    if (!budget_ok)
    {
        fb_setcolor(10);
        fb_append_lit("\xe2\x94\x9c");
        fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
        fb_append_lit("\xe2\x94\xa4");
        fb_unsetcolor(10);
        ansi_newline();
        fb_box_begin(0);
        fb_box_end(box_w);
        fb_box_begin(0);
        fb_setcolor(3);
        fb_bold_on();
        ansi_printfw(" Waiting for SHM stream 'aol%d_modal_varbudget' [%ld x %d float32]...",
                     loopindex, mstatstruct->NBmode, MB_N_COLS);
        fb_box_end(box_w);
        fb_box_begin(0);
        fb_setcolor(8);
        ansi_printfw(" Start live breakdown with:  modalbudget.start .loop=%d", loopindex);
        fb_box_end(box_w);
        fb_box_begin(0);
        fb_setcolor(8);
        ansi_printfw(" Press [b] to return to classic WFS/DM/OL view, or [x] to exit.");
        fb_box_end(box_w);
        fb_box_begin(0);
        fb_box_end(box_w);
        fb_setcolor(10);
        fb_append_lit("\xe2\x94\x94");
        fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
        fb_append_lit("\xe2\x94\x98");
        fb_unsetcolor(10);
        ansi_newline();
        return;
    }

    const uint32_t nbmode = (uint32_t) mstatstruct->NBmode;
    const size_t   stride = (size_t) imBudget->md->size[0];
    const float   *barr   = imBudget->array.F;
    const uint64_t bcnt0  = imBudget->md->cnt0;

    /* Global sums across all NBmode modes */
    double s_tot = 0.0, s_phot = 0.0, s_ron = 0.0, s_lag = 0.0, s_dc = 0.0, s_vib = 0.0;
    double s_prb = 0.0, s_ovsh = 0.0, s_xeof = 0.0, s_nopf = 0.0;
    double s_wobs = 0.0, s_wmod = 0.0;

    for (uint32_t m = 0; m < nbmode; m++)
    {
        s_tot += mb_safe_pos(barr[(size_t) MB_COL_TOT_SKY * stride + m]);
        s_phot += mb_safe_pos(barr[(size_t) MB_COL_PHOT * stride + m]);
        s_ron += mb_safe_pos(barr[(size_t) MB_COL_RON * stride + m]);
        s_lag += mb_safe_pos(barr[(size_t) MB_COL_LAG_PRED * stride + m]);
        s_dc += mb_safe_pos(barr[(size_t) MB_COL_DC_LEAK * stride + m]);
        s_vib += mb_safe_pos(barr[(size_t) MB_COL_VIB * stride + m]);
        s_prb += mb_safe_pos(barr[(size_t) MB_COL_PROBE * stride + m]);
        s_ovsh += mb_safe_pos(barr[(size_t) MB_COL_OVERSHOOT * stride + m]);
        s_xeof += mb_safe_pos(barr[(size_t) MB_COL_NOISE_XEOF * stride + m]);
        s_nopf += mb_safe_pos(barr[(size_t) MB_COL_NOPF_LAG * stride + m]) +
                  mb_safe_pos(barr[(size_t) MB_COL_NOPF_NOISE * stride + m]);
        s_wobs += mb_safe_pos(barr[(size_t) MB_COL_WFS_OBS * stride + m]);
        s_wmod += mb_safe_pos(barr[(size_t) MB_COL_WFS_MOD * stride + m]);
    }

    double r_tot   = sqrt(s_tot);
    double r_phot  = sqrt(s_phot);
    double r_ron   = sqrt(s_ron);
    double r_lag   = sqrt(s_lag);
    double r_dc    = sqrt(s_dc);
    double r_vib   = sqrt(s_vib);
    double r_prb   = sqrt(s_prb);
    double r_ovsh  = sqrt(s_ovsh);
    double r_xeof  = sqrt(s_xeof);
    double r_nopf  = sqrt(s_nopf);
    double pf_red  = (s_nopf > 1e-9) ? (100.0 * (1.0 - s_tot / s_nopf)) : 0.0;
    double closure = (s_wmod > 1e-12) ? sqrt(s_wobs / s_wmod) : 1.0;
    double eta_ph  = ((s_phot + s_ron) > 1e-12) ? (s_phot / (s_phot + s_ron)) : 1.0;
    int    clos_c  = (fabs(closure - 1.0) <= 0.03) ? 2 : ((fabs(closure - 1.0) <= 0.08) ? 3 : 4);

    /* Header row 2: SHM health & live closure */
    fb_box_begin(0);
    fb_setcolor(8);
    ansi_printfw("SHM: ");
    fb_setcolor(11);
    ansi_printfw("aol%d_modal_varbudget [%ux%d]", loopindex, nbmode, MB_N_COLS);
    fb_setcolor(8);
    ansi_printfw("  cnt0=");
    fb_bold_on();
    fb_setcolor(11);
    ansi_printfw("%lu", (unsigned long) bcnt0);
    fb_bold_off();
    if (update_dt_ms > 0.5 && update_dt_ms < 60000.0)
    {
        fb_setcolor(2);
        ansi_printfw(" (%.1f Hz)", 1000.0 / update_dt_ms);
    }
    fb_setcolor(8);
    ansi_printfw("   Clos=");
    fb_bold_on();
    fb_setcolor(clos_c);
    ansi_printfw("%.4f %s", closure, (clos_c == 2) ? "OK" : ((clos_c == 3) ? "WARN" : "ERR"));
    fb_bold_off();
    fb_setcolor(8);
    ansi_printfw("   WFS_obs/mod=");
    fb_setcolor(11);
    ansi_printfw("%.1f/%.1f nm", sqrt(s_wobs), sqrt(s_wmod));
    fb_setcolor(8);
    ansi_printfw("   eta_ph=");
    fb_setcolor(7);
    ansi_printfw("%.3f", eta_ph);
    fb_box_end(box_w);

    /* Divider */
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x9c");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\xa4");
    fb_unsetcolor(10);
    ansi_newline();

    /* Global On-Sky Budget summary row */
    fb_box_begin(0);
    fb_bold_on();
    fb_setcolor(11);
    ansi_printfw("ON-SKY BUDGET (%u modes)  TOT SKY: %5.1f nm ", nbmode, r_tot);
    fb_bold_off();
    fb_setcolor(8);
    ansi_printfw("(%6.0f nm^2)   No-PF: %5.1f nm ", s_tot, r_nopf);
    if (s_nopf > 1e-6)
    {
        fb_bold_on();
        fb_setcolor((pf_red >= 10.0) ? 2 : ((pf_red >= 0.0) ? 7 : 4));
        ansi_printfw("(%+.1f%% var EOF)  ", -pf_red);
        fb_bold_off();
    }
    fb_setcolor(3);
    ansi_printfw("OVSH:%4.1fnm  X-EOF:%3.1fnm", r_ovsh, r_xeof);
    if (r_prb >= 0.1)
    {
        fb_setcolor(5);
        ansi_printfw("  PRB:%4.1fnm", r_prb);
    }
    fb_box_end(box_w);

    /* Global stacked proportion bar */
    double g_vals[5] = { s_phot, s_ron, s_lag, s_dc, s_vib };
    int    g_cols[5] = { 13, 7, 9, 3, 4 };
    double g_sum     = s_phot + s_ron + s_lag + s_dc + s_vib;
    if (g_sum < 1e-12)
    {
        g_sum = 1.0;
    }
    int g_bar_w = box_w - 30;
    if (g_bar_w > 96)
    {
        g_bar_w = 96;
    }
    if (g_bar_w < 30)
    {
        g_bar_w = 30;
    }
    fb_box_begin(0);
    fb_setcolor(8);
    ansi_printfw("SHARE ");
    fb_setcolor(10);
    fb_append_lit("[");
    fb_draw_stacked_bar(g_vals, g_cols, 5, g_bar_w);
    fb_setcolor(10);
    fb_append_lit("]");
    fb_setcolor(8);
    ansi_printfw("  100%% = %.0f nm^2", s_tot);
    fb_box_end(box_w);

    /* Global legend row */
    fb_box_begin(0);
    ansi_printfw("      ");
    fb_setcolor(13);
    ansi_printfw("\xe2\x96\xa0 ");
    fb_setcolor(6);
    ansi_printfw("Phot %4.1fnm (%4.1f%%)   ", r_phot, 100.0 * s_phot / g_sum);
    fb_setcolor(7);
    ansi_printfw("\xe2\x96\xa0 RON %4.1fnm (%3.1f%%)   ", r_ron, 100.0 * s_ron / g_sum);
    fb_setcolor(9);
    ansi_printfw("\xe2\x96\xa0 Lag %4.1fnm (%4.1f%%)   ", r_lag, 100.0 * s_lag / g_sum);
    fb_setcolor(3);
    ansi_printfw("\xe2\x96\xa0 DC %3.1fnm (%3.1f%%)   ", r_dc, 100.0 * s_dc / g_sum);
    fb_setcolor(4);
    ansi_printfw("\xe2\x96\xa0 Vib %4.1fnm (%3.1f%%)", r_vib, 100.0 * s_vib / g_sum);
    fb_box_end(box_w);

    /* Optional 6-band spatial-order strip */
    int hdr_lines = 10; /* borders + headers + table header + footer */
    if (show_bands)
    {
        uint32_t edges[7];
        int      nb = build_band_edges(nbmode, edges);
        if (nb > 6)
        {
            nb = 6;
        }
        int cell_w = (box_w - 10) / nb;
        if (cell_w > 21)
        {
            cell_w = 21;
        }
        int bbar_w = cell_w - 4;
        if (bbar_w < 8)
        {
            bbar_w = 8;
        }

        double b_tot[6], b_phot[6], b_ron[6], b_lag[6], b_rem[6];
        for (int bi = 0; bi < nb; bi++)
        {
            b_tot[bi] = b_phot[bi] = b_ron[bi] = b_lag[bi] = b_rem[bi] = 0.0;
            for (uint32_t m = edges[bi]; m < edges[bi + 1]; m++)
            {
                b_tot[bi] += mb_safe_pos(barr[(size_t) MB_COL_TOT_SKY * stride + m]);
                b_phot[bi] += mb_safe_pos(barr[(size_t) MB_COL_PHOT * stride + m]);
                b_ron[bi] += mb_safe_pos(barr[(size_t) MB_COL_RON * stride + m]);
                b_lag[bi] += mb_safe_pos(barr[(size_t) MB_COL_LAG_PRED * stride + m]);
                b_rem[bi] += mb_safe_pos(barr[(size_t) MB_COL_DC_LEAK * stride + m]) +
                             mb_safe_pos(barr[(size_t) MB_COL_VIB * stride + m]);
            }
        }

        fb_setcolor(10);
        fb_append_lit("\xe2\x94\x9c");
        fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
        fb_append_lit("\xe2\x94\xa4");
        fb_unsetcolor(10);
        ansi_newline();

        /* Band labels + RMS + dominant bottleneck */
        fb_box_begin(0);
        fb_bold_on();
        fb_setcolor(11);
        ansi_printfw("BANDS  ");
        fb_bold_off();
        for (int bi = 0; bi < nb; bi++)
        {
            char lbl[24];
            snprintf(lbl, sizeof(lbl), "m%u-%u", edges[bi], edges[bi + 1]);
            double      noi = b_phot[bi] + b_ron[bi];
            const char *tag = "BAL";
            int         tc  = 7;
            if (b_rem[bi] > 0.20 * b_tot[bi])
            {
                tag = "LAG+V";
                tc  = 4;
            }
            else if (b_lag[bi] > 1.25 * noi)
            {
                tag = "LAG";
                tc  = 9;
            }
            else if (noi > 1.25 * b_lag[bi])
            {
                tag = "PHOT";
                tc  = 6;
            }
            char rms_s[16];
            snprintf(rms_s, sizeof(rms_s), "%4.1f", sqrt(b_tot[bi]));
            int used = (int) strlen(lbl) + 1 + (int) strlen(rms_s) + 1 + (int) strlen(tag);
            int pad  = cell_w - used;
            if (pad < 1)
            {
                pad = 1;
            }
            fb_setcolor(8);
            ansi_printfw("%s ", lbl);
            fb_bold_on();
            fb_setcolor(11);
            ansi_printfw("%s ", rms_s);
            fb_setcolor(tc);
            ansi_printfw("%s", tag);
            fb_bold_off();
            fb_unsetcolor(tc);
            fb_repeat_str(" ", 1, pad);
        }
        fb_box_end(box_w);

        /* Band mini stacked bars */
        fb_box_begin(0);
        ansi_printfw("       ");
        static const int b_cols4[4] = { 13, 7, 9, 4 };
        for (int bi = 0; bi < nb; bi++)
        {
            double bv[4] = { b_phot[bi], b_ron[bi], b_lag[bi], b_rem[bi] };
            fb_setcolor(10);
            fb_append_lit("[");
            fb_draw_stacked_bar(bv, b_cols4, 4, bbar_w);
            fb_setcolor(10);
            fb_append_lit("]");
            fb_unsetcolor(10);
            fb_repeat_str(" ", 1, cell_w - (bbar_w + 2));
        }
        fb_box_end(box_w);
        hdr_lines += 3;
    }

    /* Table header divider & labels */
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x9c");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\xa4");
    fb_unsetcolor(10);
    ansi_newline();

    fb_box_begin(1);
    fb_bold_on();
    fb_setcolor(11);
    ansi_printfw(" MODE [ gain  mult PFmx] \xe2\x94\x82   TOT  PHOT   RON   LAG DC/Lk   VIB  OVSH "
                 "\xe2\x94\x82 No-PF  dPF%%");
    if (show_bar_col)
    {
        ansi_printfw(" \xe2\x94\x82 %-*s", bar_w,
                     (bar_w >= 24) ? "VARIANCE BREAKDOWN" : "BREAKDOWN");
    }
    if (show_tag_col)
    {
        ansi_printfw(" \xe2\x94\x82 BOTTLENECK");
    }
    fb_box_end(box_w);

    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x9c");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\xa4");
    fb_unsetcolor(10);
    ansi_newline();

    /* Compute visible row window for scrollable per-mode table */
    int mirange = (int) wrow - (hdr_lines + 4);
    if (mirange < 3)
    {
        mirange = 3;
    }
    long mioffset = *mioffset_io;
    if (mstatstruct->modeindex < mioffset)
    {
        mioffset = mstatstruct->modeindex;
    }
    if (mstatstruct->modeindex >= mioffset + mirange)
    {
        mioffset = mstatstruct->modeindex - mirange + 1;
    }
    if (mioffset > mstatstruct->NBmode - mirange)
    {
        mioffset = mstatstruct->NBmode - mirange;
    }
    if (mioffset < 0)
    {
        mioffset = 0;
    }
    *mioffset_io = mioffset;

    long r_end = mioffset + mirange;
    if (r_end > mstatstruct->NBmode)
    {
        r_end = mstatstruct->NBmode;
    }

    /* Per-mode table rows */
    for (long ri = mioffset; ri < r_end; ri++)
    {
        uint32_t mi     = order_idx[ri];
        int      is_cur = (ri == mstatstruct->modeindex);

        double v_tot = mb_safe_pos(barr[(size_t) MB_COL_TOT_SKY * stride + mi]);
        double v_ph  = mb_safe_pos(barr[(size_t) MB_COL_PHOT * stride + mi]);
        double v_rn  = mb_safe_pos(barr[(size_t) MB_COL_RON * stride + mi]);
        double v_lg  = mb_safe_pos(barr[(size_t) MB_COL_LAG_PRED * stride + mi]);
        double v_dc  = mb_safe_pos(barr[(size_t) MB_COL_DC_LEAK * stride + mi]);
        double v_vb  = mb_safe_pos(barr[(size_t) MB_COL_VIB * stride + mi]);
        double v_ov  = mb_safe_pos(barr[(size_t) MB_COL_OVERSHOOT * stride + mi]);
        double v_npf = mb_safe_pos(barr[(size_t) MB_COL_NOPF_LAG * stride + mi]) +
                       mb_safe_pos(barr[(size_t) MB_COL_NOPF_NOISE * stride + mi]);

        double r_m_tot = sqrt(v_tot);
        double r_m_vb  = sqrt(v_vb);
        double r_m_ov  = sqrt(v_ov);
        double dpf     = (v_npf > 1e-9) ? (100.0 * (1.0 - v_tot / v_npf)) : 0.0;

        char s_t[12], s_p[12], s_r[12], s_l[12], s_d[12], s_v[12], s_o[12], s_n[12];
        format_budget_val(s_t, sizeof(s_t), v_tot);
        format_budget_val(s_p, sizeof(s_p), v_ph);
        format_budget_val(s_r, sizeof(s_r), v_rn);
        format_budget_val(s_l, sizeof(s_l), v_lg);
        format_budget_val(s_d, sizeof(s_d), v_dc);
        format_budget_val(s_v, sizeof(s_v), v_vb);
        format_budget_val(s_o, sizeof(s_o), v_ov);
        format_budget_val(s_n, sizeof(s_n), v_npf);

        int tot_c = (r_m_tot > 8.0) ? 4 : ((r_m_tot > 4.0) ? 3 : 11);
        int vib_c = (r_m_vb > 2.0) ? 4 : ((r_m_vb > 0.8) ? 3 : 8);
        int ov_c  = (r_m_ov > 3.0) ? 4 : ((r_m_ov > 1.2) ? 3 : 8);
        int dpf_c = (dpf >= 70.0) ? 2 : ((dpf >= 40.0) ? 7 : ((dpf >= 0.0) ? 3 : 4));

        fb_box_begin(is_cur ? 2 : 0);
        if (is_cur)
        {
            fb_bold_on();
            fb_setcolor(7);
            ansi_printfw("\xe2\x96\xb8%4u", mi);
            fb_bold_off();
        }
        else
        {
            fb_setcolor(11);
            ansi_printfw(" %4u", mi);
        }
        fb_setcolor(8);
        ansi_printfw(" [%5.3f %5.3f %4.2f] ", gain_arr[mi], mult_arr[mi], pfmix_arr[mi]);
        fb_setcolor(10);
        fb_append_lit("\xe2\x94\x82 ");

        if (is_cur || r_m_tot > 8.0)
        {
            fb_bold_on();
        }
        fb_setcolor(tot_c);
        ansi_printfw("%s ", s_t);
        fb_bold_off();

        fb_setcolor(6);
        ansi_printfw("%s ", s_p);
        fb_setcolor(7);
        ansi_printfw("%s ", s_r);
        fb_setcolor(9);
        ansi_printfw("%s ", s_l);
        fb_setcolor((sqrt(v_dc) > 1.5) ? 3 : 8);
        ansi_printfw("%s ", s_d);
        if (r_m_vb > 2.0)
        {
            fb_bold_on();
        }
        fb_setcolor(vib_c);
        ansi_printfw("%s ", s_v);
        fb_bold_off();
        if (r_m_ov > 3.0)
        {
            fb_bold_on();
        }
        fb_setcolor(ov_c);
        ansi_printfw("%s ", s_o);
        fb_bold_off();

        fb_setcolor(10);
        fb_append_lit("\xe2\x94\x82 ");
        fb_setcolor(8);
        ansi_printfw("%s ", s_n);
        if (dpf >= 70.0)
        {
            fb_bold_on();
        }
        fb_setcolor(dpf_c);
        ansi_printfw("%+4.0f%%", -dpf);
        fb_bold_off();

        if (show_bar_col)
        {
            double mv[5] = { v_ph, v_rn, v_lg, v_dc, v_vb };
            fb_setcolor(10);
            fb_append_lit(" \xe2\x94\x82 ");
            fb_draw_stacked_bar(mv, g_cols, 5, bar_w);
        }

        if (show_tag_col)
        {
            double      vs  = v_ph + v_rn + v_lg + v_dc + v_vb;
            const char *tag = "BALANCED";
            int         tc  = 7;
            if (vs > 1e-12)
            {
                if (v_vb / vs >= 0.22)
                {
                    tag = "VIB + LAG";
                    tc  = 4;
                }
                else if ((v_lg + v_dc) / vs >= 0.52)
                {
                    tag = "LAG-DOM";
                    tc  = 9;
                }
                else if ((v_ph + v_rn) / vs >= 0.55)
                {
                    tag = "PHOT/RON";
                    tc  = 6;
                }
            }
            fb_setcolor(10);
            fb_append_lit(" \xe2\x94\x82 ");
            fb_bold_on();
            fb_setcolor(tc);
            ansi_printfw("%-9s", tag);
            fb_bold_off();
        }

        fb_box_end(box_w);
    }

    /* Footer divider */
    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x9c");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\xa4");
    fb_unsetcolor(10);
    ansi_newline();

    /* Cursor Mode Detail Inspector (remaining aol<N>_modal_varbudget cols 8..13) */
    uint32_t cm     = order_idx[mstatstruct->modeindex];
    double   cw_obs = sqrt(mb_safe_pos(barr[(size_t) MB_COL_WFS_OBS * stride + cm]));
    double   cw_mod = sqrt(mb_safe_pos(barr[(size_t) MB_COL_WFS_MOD * stride + cm]));
    double   cn1fr  = sqrt(mb_safe_pos(barr[(size_t) MB_COL_NOISE_1FR * stride + cm]));
    double   cxeof  = sqrt(mb_safe_pos(barr[(size_t) MB_COL_NOISE_XEOF * stride + cm]));
    double   cvib   = sqrt(mb_safe_pos(barr[(size_t) MB_COL_VIB * stride + cm]));
    double   covsh  = sqrt(mb_safe_pos(barr[(size_t) MB_COL_OVERSHOOT * stride + cm]));
    double   cclos  = (cw_mod > 1e-9) ? (cw_obs / cw_mod) : 1.0;

    const char *hint   = "Nominal";
    int         hint_c = 2;
    if (cvib > 2.0)
    {
        hint   = "Vib Notch / CMODES";
        hint_c = 4;
    }
    else if (covsh > 3.0)
    {
        hint   = "Reduce Gain (Overshoot)";
        hint_c = 3;
    }
    else if (fabs(cclos - 1.0) > 0.12)
    {
        hint   = "Check OG / Clipping";
        hint_c = 3;
    }

    fb_box_begin(3);
    fb_bold_on();
    fb_setcolor(7);
    ansi_printfw("CURSOR m=%-4u", cm);
    fb_bold_off();
    fb_setcolor(11);
    ansi_printfw("  WFS_obs=%5.2fnm  WFS_mod=%5.2fnm  Clos=%.3f  ", cw_obs, cw_mod, cclos);
    fb_setcolor(7);
    ansi_printfw("1-fr=%4.2fnm  X-EOF=%4.2fnm  ", cn1fr, cxeof);
    fb_setcolor(8);
    ansi_printfw("Hint: ");
    fb_bold_on();
    fb_setcolor(hint_c);
    ansi_printfw("%s", hint);
    fb_box_end(box_w);

    /* Hotkey legend row + bottom border */
    fb_box_begin(0);
    fb_bold_on();
    fb_setcolor(11);
    ansi_printfw("KEYS: ");
    fb_bold_off();
    fb_setcolor(8);
    ansi_printfw("[UP/DN/PgUp/PgDn/Home/End] Scroll  [B/b] Budget/Classic  [U] nm/nm^2  "
                 "[S/s] Sort  [R] Bands  [x/q] Exit");
    fb_box_end(box_w);

    fb_setcolor(10);
    fb_append_lit("\xe2\x94\x94");
    fb_repeat_str("\xe2\x94\x80", 3, box_w - 2);
    fb_append_lit("\xe2\x94\x98");
    fb_unsetcolor(10);
    ansi_newline();
}

/* =========================================================
 * Fixed-width value printers
 * ========================================================= */

static inline void printfixedlen(float val, const MODALSTATSTRUCT *mstatstruct)
{
    long tmpl = (long) (mstatstruct->pscale * val);

    if ((tmpl < 100000) && (tmpl > -100000))
    {
        ansi_printfw("%+5ld", tmpl);
    }
    else
    {
        fb_setcolor(3);
        ansi_printfw("+++++");
        fb_unsetcolor(3);
    }
}

static inline void printfixedlen_unsigned(float val, const MODALSTATSTRUCT *mstatstruct)
{
    long tmpl = (long) (mstatstruct->pscale * val);

    if ((tmpl < 100000) && (tmpl > -100000))
    {
        ansi_printfw("%5ld", tmpl);
    }
    else
    {
        fb_setcolor(3);
        ansi_printfw("+++++");
        fb_unsetcolor(3);
    }
}

/* =========================================================
 * Main TUI function
 * ========================================================= */

int AOloopControl_modalstatsTUI(int loopindex)
{
    int   ret = 1;
    IMAGE imDMmodes, imWFS, imDM, imDMf, imOL;
    IMAGE imGain, imMult, imLimit, imLimitFrac;
    IMAGE imDMave, imDMrms, imWFSave, imWFSrms, imOLave, imOLrms;
    IMAGE imPFmix, imPFresrms, imBudget;

    memset(&imDMmodes, 0, sizeof(imDMmodes));
    memset(&imWFS, 0, sizeof(imWFS));
    memset(&imDM, 0, sizeof(imDM));
    memset(&imDMf, 0, sizeof(imDMf));
    memset(&imOL, 0, sizeof(imOL));
    memset(&imGain, 0, sizeof(imGain));
    memset(&imMult, 0, sizeof(imMult));
    memset(&imLimit, 0, sizeof(imLimit));
    memset(&imLimitFrac, 0, sizeof(imLimitFrac));
    memset(&imDMave, 0, sizeof(imDMave));
    memset(&imDMrms, 0, sizeof(imDMrms));
    memset(&imWFSave, 0, sizeof(imWFSave));
    memset(&imWFSrms, 0, sizeof(imWFSrms));
    memset(&imOLave, 0, sizeof(imOLave));
    memset(&imOLrms, 0, sizeof(imOLrms));
    memset(&imPFmix, 0, sizeof(imPFmix));
    memset(&imPFresrms, 0, sizeof(imPFresrms));
    memset(&imBudget, 0, sizeof(imBudget));

    MODALSTATSTRUCT mstatstruct;
    mstatstruct.modeindex   = 0;
    mstatstruct.pscaleindex = 0;
    mstatstruct.pscale      = 1.0f;
    mstatstruct.sort_dirty  = 1;

    connect_loop_stream(&imDMmodes, 0, loopindex, "CMmodesDM");
    connect_loop_stream(&imBudget, 0, loopindex, "modal_varbudget");
    if (connect_loop_stream(&imWFS, 1, loopindex, "modevalWFS") != 0 ||
        connect_loop_stream(&imDM, 1, loopindex, "modevalDM") != 0 ||
        connect_loop_stream(&imDMf, 1, loopindex, "modevalDMf") != 0 ||
        connect_loop_stream(&imOL, 1, loopindex, "modevalOL") != 0 ||
        connect_loop_stream(&imGain, 1, loopindex, "mgain") != 0 ||
        connect_loop_stream(&imMult, 1, loopindex, "mmult") != 0 ||
        connect_loop_stream(&imLimit, 1, loopindex, "mlimit") != 0 ||
        connect_loop_stream(&imLimitFrac, 1, loopindex, "mlimitcntfrac") != 0)
    {
        goto cleanup_streams;
    }

    uint32_t NBmode    = imWFS.md->size[0];
    mstatstruct.NBmode = (long) NBmode;

    if (connect_or_create_2Df32(&imDMave, NBmode, loopindex, "mvalDMave") != 0 ||
        connect_or_create_2Df32(&imDMrms, NBmode, loopindex, "mvalDMrms") != 0 ||
        connect_or_create_2Df32(&imWFSave, NBmode, loopindex, "mvalWFSave") != 0 ||
        connect_or_create_2Df32(&imWFSrms, NBmode, loopindex, "mvalWFSrms") != 0 ||
        connect_or_create_2Df32(&imOLave, NBmode, loopindex, "mvalOLave") != 0 ||
        connect_or_create_2Df32(&imOLrms, NBmode, loopindex, "mvalOLrms") != 0 ||
        connect_or_create_2Df32(&imPFmix, NBmode, loopindex, "mPFmix") != 0 ||
        connect_or_create_2Df32(&imPFresrms, NBmode, loopindex, "mvalPFresrms") != 0)
    {
        goto cleanup_streams;
    }

    double *WFSave     = calloc(NBmode, sizeof(double));
    double *WFSrms     = calloc(NBmode, sizeof(double));
    double *DMave      = calloc(NBmode, sizeof(double));
    double *DMrms      = calloc(NBmode, sizeof(double));
    double *OLave      = calloc(NBmode, sizeof(double));
    double *OLrms      = calloc(NBmode, sizeof(double));
    double   *DMmodenorm = calloc(NBmode, sizeof(double));
    uint32_t *order_idx  = calloc(NBmode, sizeof(uint32_t));
    if (!WFSave || !WFSrms || !DMave || !DMrms || !OLave || !OLrms || !DMmodenorm || !order_idx)
    {
        free(WFSave);
        free(WFSrms);
        free(DMave);
        free(DMrms);
        free(OLave);
        free(OLrms);
        free(DMmodenorm);
        free(order_idx);
        goto cleanup_streams;
    }
    for (uint32_t mi = 0; mi < NBmode; mi++)
    {
        order_idx[mi] = mi;
    }

    if (!imDMmodes.used)
    {
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            DMmodenorm[mi] = 1.0;
        }
    }
    else
    {
        const float *restrict dmmodes = imDMmodes.array.F;
        uint64_t npix                 = (uint64_t) imDMmodes.md->size[0] * imDMmodes.md->size[1];
        uint32_t nmodes_dm            = imDMmodes.md->size[2];
        for (uint32_t mi = 0; mi < NBmode; mi++)
        {
            if (mi < nmodes_dm && npix > 0)
            {
                const float *restrict mode_ptr = dmmodes + mi * npix;
                double val                     = 0.0;
                for (uint64_t ii = 0; ii < npix; ii++)
                {
                    double v = (double) mode_ptr[ii];
                    val += v * v;
                }
                DMmodenorm[mi] = sqrt(val / (double) npix);
            }
            else
            {
                DMmodenorm[mi] = 1.0;
            }
        }
    }

    install_signal_handlers();
    ansi_raw_mode_enter();
    if (write(STDOUT_FILENO, "\033[2J\033[H", 7) < 0)
    {
    }

    unsigned short wrow = 24, wcol = 80;
    ansi_get_termsize(&wrow, &wcol);

    int             loopOK          = 1;
    long            loopcnt         = 0;
    int             mirange         = (int) (wrow > 5 ? wrow - 5 : 1);
    int             mimin           = 0;
    int             mimax           = mirange;
    long            mioffset        = 0;
    long            budget_mioffset = 0;
    uint64_t        buffindex0      = UINT64_MAX;
    uint64_t        budget_cnt0     = UINT64_MAX;
    double          budget_dt_ms    = 0.0;
    struct timespec budget_ts_prev  = { 0, 0 };

    while (loopOK == 1 && g_keep_running)
    {
        struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN, .revents = 0 };
        poll(&pfd, 1, 20);

        int ch = ansi_get_key();
        loopOK = modalstats_TUI_process_user_key(ch, &mstatstruct);

        ansi_get_termsize(&wrow, &wcol);
        mirange = (int) (wrow > 5 ? wrow - 5 : 1);

        /* Lazily hot-attach aol<N>_modal_varbudget if modalbudget.start launched later */
        if (!imBudget.used && (loopcnt % 25 == 0))
        {
            connect_loop_stream(&imBudget, 0, loopindex, "modal_varbudget");
            if (imBudget.used)
            {
                mstatstruct.sort_dirty = 1;
            }
        }

        fb_reset();
        fb_home();

        if (MODALTUI_BUDGET)
        {
            if (imBudget.used && imBudget.md != NULL && imBudget.md->size[0] >= NBmode &&
                imBudget.md->size[1] >= MB_N_COLS)
            {
                uint64_t cnow = imBudget.md->cnt0;
                if (cnow != budget_cnt0)
                {
                    struct timespec tnow;
                    clock_gettime(CLOCK_MONOTONIC, &tnow);
                    if (budget_cnt0 != UINT64_MAX && budget_ts_prev.tv_sec > 0)
                    {
                        double dt = ((double) (tnow.tv_sec - budget_ts_prev.tv_sec) * 1.0e3) +
                                    ((double) (tnow.tv_nsec - budget_ts_prev.tv_nsec) * 1.0e-6);
                        if (dt > 1.0 && dt < 60000.0)
                        {
                            budget_dt_ms =
                                (budget_dt_ms > 0.0) ? (0.7 * budget_dt_ms + 0.3 * dt) : dt;
                        }
                    }
                    budget_ts_prev         = tnow;
                    budget_cnt0            = cnow;
                    mstatstruct.sort_dirty = 1;
                }
                if (mstatstruct.sort_dirty)
                {
                    for (uint32_t mi = 0; mi < NBmode; mi++)
                    {
                        order_idx[mi] = mi;
                    }
                    if (MODALTUI_BUDGET_SORT != BSORT_MODE)
                    {
                        static const int s_col_map[BSORT_N] = {
                            MB_COL_TOT_SKY, MB_COL_TOT_SKY, MB_COL_LAG_PRED,
                            MB_COL_PHOT,    MB_COL_VIB,     MB_COL_OVERSHOOT
                        };
                        g_sort_arr    = imBudget.array.F;
                        g_sort_stride = (size_t) imBudget.md->size[0];
                        g_sort_col    = s_col_map[MODALTUI_BUDGET_SORT];
                        qsort(order_idx, NBmode, sizeof(uint32_t), cmp_budget_mode_desc);
                    }
                    mstatstruct.sort_dirty = 0;
                }
            }

            render_budget_view(loopindex, wrow, wcol, &mstatstruct, &imBudget, budget_dt_ms,
                               imGain.array.F, imMult.array.F, imPFmix.array.F, order_idx,
                               &budget_mioffset);
            fb_flush();
            loopcnt++;
            continue;
        }

        if (mimax > mstatstruct.NBmode)
        {
            mimax = (int) mstatstruct.NBmode;
        }
        if (mstatstruct.modeindex > mimax - 10)
        {
            mioffset++;
            mimin = (int) mioffset;
            mimax = (int) (mioffset + mirange);
            if (mimax > mstatstruct.NBmode)
            {
                mioffset--;
                if (mioffset < 0)
                {
                    mioffset = 0;
                }
                mimin = (int) mioffset;
                mimax = (int) (mioffset + mirange);
            }
        }
        if (mimax > mstatstruct.NBmode)
        {
            mimax = (int) mstatstruct.NBmode;
        }
        if (mstatstruct.modeindex < mimin + 10)
        {
            mioffset--;
            mimin = (int) mioffset;
            mimax = (int) (mioffset + mirange);
            if (mimin < 0)
            {
                mioffset = 0;
                mimin    = 0;
                mimax    = mimin + mirange;
            }
        }
        if (mimax > mstatstruct.NBmode)
        {
            mimax = (int) mstatstruct.NBmode;
        }

        ansi_printfw(" PRESS x to exit, +/- change display scale, UP/DOWN PGUP PGDOWN");
        ansi_newline();
        ansi_printfw(" [P/p] Predictive filter  [F/f] DM filtering  [B/b] Modal Budget%s",
                     imBudget.used ? " (live)" : "");
        ansi_newline();
        ansi_printfw("Loop %d  -  Mode %5ld / %5ld [%5d-%5d]  loopcnt %ld", loopindex,
                     mstatstruct.modeindex, mstatstruct.NBmode, mimin, mimax, loopcnt);
        ansi_newline();
        ansi_printfw("scale = %f", mstatstruct.pscale);
        ansi_newline();

        ansi_printfw("MODE [ gain  mult    lim  ]        WFS          |          DM       |");
        if (MODALTUI_DMfilt)
        {
            ansi_printfw("    DMf       |");
        }
        ansi_printfw("          OL       | LIMTRUC WFS/OL   DM/OL");
        if (MODALTUI_PF)
        {
            ansi_printfw("  [ mPFmix ]    res    res/WFS   res/pOL");
        }
        ansi_newline();

        uint64_t buffindex = imOLrms.md->cnt0;
        if (buffindex != buffindex0)
        {
            const float *restrict wfs_ave_arr = imWFSave.array.F;
            const float *restrict wfs_rms_arr = imWFSrms.array.F;
            const float *restrict dm_ave_arr  = imDMave.array.F;
            const float *restrict dm_rms_arr  = imDMrms.array.F;
            const float *restrict ol_ave_arr  = imOLave.array.F;
            const float *restrict ol_rms_arr  = imOLrms.array.F;

            for (int32_t mii = mimin; mii < mimax; mii++)
            {
                double d;
                WFSave[mii] = wfs_ave_arr[mii];
                d = (double) wfs_rms_arr[mii] * wfs_rms_arr[mii] - WFSave[mii] * WFSave[mii];
                WFSrms[mii] = (d > 0.0) ? sqrt(d) : 0.0;

                DMave[mii] = dm_ave_arr[mii];
                d          = (double) dm_rms_arr[mii] * dm_rms_arr[mii] - DMave[mii] * DMave[mii];
                DMrms[mii] = (d > 0.0) ? sqrt(d) : 0.0;

                OLave[mii] = ol_ave_arr[mii];
                d          = (double) ol_rms_arr[mii] * ol_rms_arr[mii] - OLave[mii] * OLave[mii];
                OLrms[mii] = (d > 0.0) ? sqrt(d) : 0.0;
            }
            buffindex0 = buffindex;
        }

        const float *restrict gain_arr    = imGain.array.F;
        const float *restrict mult_arr    = imMult.array.F;
        const float *restrict lim_arr     = imLimit.array.F;
        const float *restrict limfrac_arr = imLimitFrac.array.F;
        const float *restrict wfs_arr     = imWFS.array.F;
        const float *restrict dm_arr      = imDM.array.F;
        const float *restrict dmf_arr     = imDMf.array.F;
        const float *restrict ol_arr      = imOL.array.F;
        const float *restrict pfmix_arr   = imPFmix.array.F;
        const float *restrict pfres_arr   = imPFresrms.array.F;
        const float *restrict wfsrms_arr  = imWFSrms.array.F;
        const float *restrict olrms_arr   = imOLrms.array.F;

        for (long mi = mimin; mi < mimax; mi++)
        {
            double mnorm  = DMmodenorm[mi];
            float  mnormf = (float) mnorm;

            if (mi == mstatstruct.modeindex)
            {
                fb_bold_on();
            }

            ansi_printfw("%4ld [%5.3f %5.3f %8.6f]   ", mi, gain_arr[mi], mult_arr[mi],
                         lim_arr[mi]);

            printfixedlen(wfs_arr[mi] * mnormf, &mstatstruct);
            ansi_printfw(" ");
            {
                int color = (WFSave[mi] > WFSrms[mi]) ? 3 : 0;
                fb_setcolor(color);
                printfixedlen((float) (WFSave[mi] * mnorm), &mstatstruct);
                fb_unsetcolor(color);
            }
            ansi_printfw(" ");
            printfixedlen_unsigned((float) (WFSrms[mi] * mnorm), &mstatstruct);
            ansi_printfw(" | ");

            printfixedlen(dm_arr[mi] * mnormf, &mstatstruct);
            ansi_printfw(" ");
            {
                int color = (DMave[mi] > DMrms[mi]) ? 3 : 0;
                fb_setcolor(color);
                printfixedlen((float) (DMave[mi] * mnorm), &mstatstruct);
                fb_unsetcolor(color);
            }
            ansi_printfw(" ");
            printfixedlen_unsigned((float) (DMrms[mi] * mnorm), &mstatstruct);
            ansi_printfw(" | ");

            if (MODALTUI_DMfilt)
            {
                printfixedlen(dmf_arr[mi] * mnormf, &mstatstruct);
                ansi_printfw(" ");
                printfixedlen((dmf_arr[mi] - dm_arr[mi]) * mnormf, &mstatstruct);
                ansi_printfw("  | ");
            }

            printfixedlen(ol_arr[mi] * mnormf, &mstatstruct);
            ansi_printfw(" ");
            {
                int color = (OLave[mi] > OLrms[mi]) ? 3 : 0;
                fb_setcolor(color);
                printfixedlen((float) (OLave[mi] * mnorm), &mstatstruct);
                fb_unsetcolor(color);
            }
            ansi_printfw(" ");
            printfixedlen_unsigned((float) (OLrms[mi] * mnorm), &mstatstruct);
            ansi_printfw(" | ");

            {
                float truncfract = limfrac_arr[mi];
                int   color      = 0;
                if (truncfract > 0.01f)
                {
                    color = 3;
                }
                if (truncfract > 0.1f)
                {
                    color = 4;
                }
                fb_setcolor(color);
                ansi_printfw("%6.4f", truncfract);
                fb_unsetcolor(color);
                ansi_printfw("  ");
            }

            {
                float WFSoverOL = (OLrms[mi] > 0.0) ? (float) (WFSrms[mi] / OLrms[mi]) : 0.0f;
                float DMoverOL  = (OLrms[mi] > 0.0) ? (float) (DMrms[mi] / OLrms[mi]) : 0.0f;
                int   color     = 0;
                if (WFSoverOL < 0.9f)
                {
                    color = 2;
                }
                if (WFSoverOL > 1.0f)
                {
                    color = 4;
                }
                fb_setcolor(color);
                ansi_printfw("%6.4f", WFSoverOL);
                fb_unsetcolor(color);
                ansi_printfw("  ");

                color = 0;
                if (DMoverOL > 0.5f)
                {
                    color = 2;
                }
                if (DMoverOL > 1.0f)
                {
                    color = 4;
                }
                fb_setcolor(color);
                ansi_printfw("%6.4f", DMoverOL);
                fb_unsetcolor(color);
            }

            if (MODALTUI_PF)
            {
                float pfres = pfres_arr[mi];
                float wfsr  = wfsrms_arr[mi];
                float olr   = olrms_arr[mi];
                ansi_printfw("  [ %6.4f ]", pfmix_arr[mi]);
                ansi_printfw("   %6.4f ", pfres);
                ansi_printfw("  %5.3f ", (wfsr != 0.0f) ? pfres / wfsr : 0.0f);
                ansi_printfw("  %8.6f ", (olr != 0.0f) ? pfres / olr : 0.0f);
            }

            if (mi == mstatstruct.modeindex)
            {
                fb_bold_off();
            }
            ansi_newline();
        }

        fb_flush();
        loopcnt++;
    }

    ansi_raw_mode_exit();
    ret = 0;

    free(WFSave);
    free(WFSrms);
    free(DMave);
    free(DMrms);
    free(OLave);
    free(OLrms);
    free(DMmodenorm);
    free(order_idx);

cleanup_streams:
    close_stream(&imDMmodes);
    close_stream(&imBudget);
    close_stream(&imWFS);
    close_stream(&imDM);
    close_stream(&imDMf);
    close_stream(&imOL);
    close_stream(&imGain);
    close_stream(&imMult);
    close_stream(&imLimit);
    close_stream(&imLimitFrac);
    close_stream(&imDMave);
    close_stream(&imDMrms);
    close_stream(&imWFSave);
    close_stream(&imWFSrms);
    close_stream(&imOLave);
    close_stream(&imOLrms);
    close_stream(&imPFmix);
    close_stream(&imPFresrms);
    return ret;
}

static void print_usage(const char *progname, int mh_color)
{
    printf("%s %s (commit %s)\n", MH(MH_TITLE, "Usage:"), progname, MILK_GIT_COMMIT);
    printf("  %s [loopindex] [-B|--budget]\n", progname);
    printf("\n%s\n", MH(MH_HDR, "Options:"));
    printf("  " MH_PAD_FMT "Start directly in live Modal Variance Budget view\n",
           MH_PAD(MH_OPT, "-B, --budget", 18));
    printf("  " MH_PAD_FMT "Display this help\n", MH_PAD(MH_OPT, "-h, --help", 18));
    printf("  " MH_PAD_FMT "One-line description\n", MH_PAD(MH_OPT, "-h1", 18));
    printf("  " MH_PAD_FMT "Monochrome help\n", MH_PAD(MH_OPT, "-hm", 18));
    printf("\nDefaults loopindex to $CACAO_LOOPNUMBER (or 0).\n");
}

int main(int argc, char *argv[])
{
    int action = milk_help_init(argc, argv, "interactive ANSI TUI for modal AO control statistics",
                                "Real-time terminal display of per-mode WFS, DM, open-loop, "
                                "gain/mult/limit, predictive-filter, and modal variance budget "
                                "statistics (aol<N>_modal_varbudget).");
    if (action == MH_ACTION_H1 || action == MH_ACTION_H2)
    {
        return 0;
    }
    if (action == MH_ACTION_HELP || action == MH_ACTION_MONO)
    {
        print_usage(argv[0], action == MH_ACTION_HELP);
        return 0;
    }

    int         loopindex = 0;
    const char *env_loop  = getenv("CACAO_LOOPNUMBER");
    if (env_loop && env_loop[0] != '\0')
    {
        loopindex = atoi(env_loop);
    }
    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "-B") == 0 || strcmp(argv[i], "--budget") == 0)
        {
            MODALTUI_BUDGET = 1;
        }
        else if (argv[i][0] != '-')
        {
            loopindex = atoi(argv[i]);
        }
    }

    return AOloopControl_modalstatsTUI(loopindex);
}
