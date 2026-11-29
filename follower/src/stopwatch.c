#include <string.h>
#include "stopwatch.h"

/* ── Helpers ────────────────────────────────────────────────────────────── */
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