/*
 * stopwatch.c: platform layer + implementation.
 *
 * The platform code lives here, not in the header, so files that include
 * stopwatch.h never pull in <windows.h>, <time.h> or Zephyr headers.
 *
 * To use your own clock/print on any platform, compile THIS file with:
 *   -DSW_NOW_US()=my_micros()  -DSW_PRINT=my_printf
 * or point to a header that declares and defines them:
 *   -DSW_PLATFORM_HEADER='"my_platform.h"'
 * SW_NOW_US() must return monotonic microseconds as uint64_t.
 */

/* clock_gettime() needs this before ANY system header in strict -std=c99/c11/c17 builds. */
#if !defined(_WIN32) && !defined(__ZEPHYR__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#ifdef SW_PLATFORM_HEADER
#include SW_PLATFORM_HEADER
#endif

#include <string.h>
#include "stopwatch.h"
#include "Logger.hpp"

/* ── Platform: clock ───────────────────────────────────────────────────── */
#if !defined(SW_NOW_US)

  #if defined(__ZEPHYR__)
    #include <zephyr/kernel.h>
    #define SW_NOW_US()  ((uint64_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks()))

  #elif defined(_WIN32)
    #ifndef WIN32_LEAN_AND_MEAN
      #define WIN32_LEAN_AND_MEAN
    #endif
    #include <windows.h>
    static uint64_t sw_now_us_impl(void)
    {
        static LARGE_INTEGER freq;              /* ticks per second, read once */
        LARGE_INTEGER c;
        if (freq.QuadPart == 0) {
            QueryPerformanceFrequency(&freq);
        }
        QueryPerformanceCounter(&c);
        /* Split to avoid 64-bit overflow on long uptimes */
        uint64_t f = (uint64_t)freq.QuadPart;
        uint64_t t = (uint64_t)c.QuadPart;
        return (t / f) * 1000000ULL + ((t % f) * 1000000ULL) / f;
    }
    #define SW_NOW_US()  sw_now_us_impl()

  #elif defined(__unix__) || defined(__APPLE__)
    #include <time.h>
    static uint64_t sw_now_us_impl(void)
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
    }
    #define SW_NOW_US()  sw_now_us_impl()

  #else
    #error "stopwatch: unknown platform; define SW_NOW_US() (uint64_t microseconds)"
  #endif

#endif /* SW_NOW_US */

/* ── Platform: print ───────────────────────────────────────────────────── */
#if !defined(SW_PRINT)
  #if defined(__ZEPHYR__)
    #include <zephyr/sys/printk.h>
    #define SW_PRINT  printk
  #else
    #include <stdio.h>
    #define SW_PRINT  printf
  #endif
#endif

/* ── Helpers ────────────────────────────────────────────────────────────── */
uint64_t sw_now_us(void)
{
    return SW_NOW_US();
}

static const char *sw_name(const stopwatch_t *sw)
{
    return sw->name ? sw->name : "sw";
}

static const char *sw_label(const char *label)
{
    return label ? label : "";
}

/* Integer-only "12.345 ms" so it works without float printf support. */
static void print_ms(uint64_t us)
{
    SW_PRINT("%u.%03u ms", (unsigned)(us / 1000U), (unsigned)(us % 1000U));
}

static void record(stopwatch_t *sw, uint32_t us, const char *label)
{
    sw->laps[sw->head].us    = us;
    sw->laps[sw->head].label = label;
    sw->head = (uint16_t)((sw->head + 1U) % SW_MAX_LAPS);
    if (sw->stored < SW_MAX_LAPS) {
        sw->stored++;
    }
    sw->lap_no++;
}

/* ── Lifecycle ──────────────────────────────────────────────────────────── */
void sw_init(stopwatch_t *sw, const char *name)
{
    memset(sw, 0, sizeof(*sw));
    sw->name = name;
}

void sw_reset(stopwatch_t *sw)
{
    const char *name = sw->name;
    sw_init(sw, name);
}

/* ── Start / stop ───────────────────────────────────────────────────────── */
uint64_t sw_elapsed_us(const stopwatch_t *sw)
{
    uint64_t e = sw->accum_us;
    if (sw->running) {
        e += SW_NOW_US() - sw->start_us;
    }
    return e;
}

void sw_start(stopwatch_t *sw)
{
    if (sw->running) {
        return;
    }
    sw->start_us = SW_NOW_US();
    sw->running  = true;
}

uint64_t sw_stop(stopwatch_t *sw, const char *label)
{
    if (sw->running) {
        sw->accum_us += SW_NOW_US() - sw->start_us;
        sw->running   = false;
    }
    if (label) {
        SW_PRINT("[%s] %s: ", sw_name(sw), label);
        print_ms(sw->accum_us);
        SW_PRINT(" (stopped)\n");
    }
    return sw->accum_us;
}

/* ── Laps ───────────────────────────────────────────────────────────────── */
static uint32_t lap_common(stopwatch_t *sw, const char *label, bool print)
{
    /* First lap on a stopped watch starts it; nothing to measure yet. */
    if (!sw->running) {
        sw_start(sw);
        if (print) {
            SW_PRINT("[%s] start: %s\n", sw_name(sw), sw_label(label));
        }
        sw->last_lap_at = sw_elapsed_us(sw);
        return 0;
    }

    uint64_t now_e = sw_elapsed_us(sw);
    uint64_t d     = now_e - sw->last_lap_at;
    uint32_t lap   = (d > UINT32_MAX) ? UINT32_MAX : (uint32_t)d;

    record(sw, lap, label);

    if (print) {
        SW_PRINT("[%s] lap %u %s: ", sw_name(sw), (unsigned)sw->lap_no, sw_label(label));
        print_ms(lap);
        SW_PRINT("  (total ");
        print_ms(now_e);
        SW_PRINT(")\n");
        /* Restart the next lap AFTER printing so console time isn't counted. */
        sw->last_lap_at = sw_elapsed_us(sw);
    } else {
        sw->last_lap_at = now_e;
    }
    return lap;
}

uint32_t sw_lap(stopwatch_t *sw, const char *label)
{
    return lap_common(sw, label, true);
}

uint32_t sw_lap_quiet(stopwatch_t *sw, const char *label)
{
    return lap_common(sw, label, false);
}

/* ── Inspection ─────────────────────────────────────────────────────────── */
size_t sw_lap_count(const stopwatch_t *sw)
{
    return sw->stored;
}

const sw_lap_t *sw_lap_get(const stopwatch_t *sw, size_t i)
{
    if (i >= sw->stored) {
        return NULL;
    }
    size_t idx = (sw->head + SW_MAX_LAPS - sw->stored + i) % SW_MAX_LAPS;
    return &sw->laps[idx];
}

void sw_summary(const stopwatch_t *sw)
{
    SW_PRINT("[%s] summary: %u stored, %u recorded\n",
             sw_name(sw), (unsigned)sw->stored, (unsigned)sw->lap_no);
    if (sw->stored == 0) {
        return;
    }

    uint32_t mn = UINT32_MAX, mx = 0;
    uint64_t sum = 0;
    uint32_t first_no = sw->lap_no - sw->stored + 1U;

    for (size_t i = 0; i < sw->stored; i++) {
        const sw_lap_t *l = sw_lap_get(sw, i);
        SW_PRINT("  #%u %s: ", (unsigned)(first_no + i), sw_label(l->label));
        print_ms(l->us);
        SW_PRINT("\n");

        if (l->us < mn) mn = l->us;
        if (l->us > mx) mx = l->us;
        sum += l->us;
    }

    SW_PRINT("  min ");
    print_ms(mn);
    SW_PRINT("  avg ");
    print_ms(sum / sw->stored);
    SW_PRINT("  max ");
    print_ms(mx);
    SW_PRINT("\n");
}