#ifndef STOPWATCH_H
#define STOPWATCH_H

/*
 * stopwatch: lap timer for embedded and desktop C/C++.
 *
 * Platforms (auto-detected in stopwatch.c, no setup needed):
 *   Zephyr          k_uptime_ticks()            + printk
 *   Windows         QueryPerformanceCounter()   + printf
 *   Linux / macOS   clock_gettime(MONOTONIC)    + printf
 *   Anything else   define SW_NOW_US() and SW_PRINT yourself (see stopwatch.c)
 *
 *   SW_DEFINE(sw, "ble");          // or: stopwatch_t sw; sw_init(&sw, "ble");
 *
 *   sw_lap(&sw, "frame start");    // first lap() on a stopped watch starts it
 *   ...
 *   sw_lap(&sw, "parsed");         // prints time since previous lap, records it
 *   sw_summary(&sw);               // every stored lap + min/avg/max
 *
 *   sw_start(&sw); ...; sw_stop(&sw, "crc");   // time one section
 *
 * Notes
 *  - Labels are stored as POINTERS: pass string literals (or strings that outlive the watch).
 *  - One instance is not thread-safe. Use one per thread, or lock around it.
 *  - Lap times exclude the time spent printing the previous lap. Totals include it.
 *  - Resolution is the platform clock's: ~31 us on Zephyr/nRF52, sub-microsecond on PCs.
 *  - Printing functions (sw_lap, sw_stop with a label, sw_summary) use stack and time:
 *    avoid them in ISRs and tight callbacks; use sw_lap_quiet() there.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ── Configuration ──────────────────────────────────────────────────────────
 * Override with -D (CMake: target_compile_definitions) so every file agrees. */
#ifndef SW_MAX_LAPS
#define SW_MAX_LAPS 32          /* laps kept per stopwatch; oldest is overwritten */
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t    us;             /* lap duration in microseconds */
    const char *label;
} sw_lap_t;

typedef struct {
    const char *name;           /* MUST stay the first member: SW_DEFINE relies on it */
    uint64_t    start_us;       /* when the current running segment began */
    uint64_t    accum_us;       /* running time from earlier segments (start/stop pairs) */
    uint64_t    last_lap_at;    /* elapsed time at the previous lap */
    bool        running;
    sw_lap_t    laps[SW_MAX_LAPS];
    uint16_t    head;           /* next write slot */
    uint16_t    stored;         /* valid entries, <= SW_MAX_LAPS */
    uint32_t    lap_no;         /* laps recorded since reset (for numbering) */
} stopwatch_t;

/* Instance with static storage, ready to use (stopped, zeroed).
 * Every field listed positionally: compiles warning-free as C and C++ (any standard, MSVC too).
 *   SW_DEFINE(sw, "x");          file-scope, shareable via `extern stopwatch_t sw;`
 *   static SW_DEFINE(sw, "x");   private to one file
 * Inside a function, use `static SW_DEFINE(...)` or sw_init() on your own variable. */
#define SW_DEFINE(var, name_str) \
    stopwatch_t var = { (name_str), 0, 0, 0, false, { { 0, NULL } }, 0, 0, 0 }

void        sw_init(stopwatch_t *sw, const char *name);
void        sw_reset(stopwatch_t *sw);                      /* zero everything, keep name */

void        sw_start(stopwatch_t *sw);                      /* start or resume */
uint64_t    sw_stop(stopwatch_t *sw, const char *label);    /* pause; prints if label != NULL; returns total us */
uint64_t    sw_elapsed_us(const stopwatch_t *sw);           /* total running time so far */

uint32_t    sw_lap(stopwatch_t *sw, const char *label);     /* record + print time since last lap */
uint32_t    sw_lap_quiet(stopwatch_t *sw, const char *label); /* record only, no print */

size_t          sw_lap_count(const stopwatch_t *sw);              /* laps currently stored */
const sw_lap_t *sw_lap_get(const stopwatch_t *sw, size_t i);      /* 0 = oldest stored; NULL if out of range */
void            sw_summary(const stopwatch_t *sw);                /* print all stored laps + min/avg/max */

uint64_t        sw_now_us(void);                                  /* the clock the stopwatch uses */

#ifdef __cplusplus
}
#endif

#endif /* STOPWATCH_H */