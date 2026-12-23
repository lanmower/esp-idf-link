/* link-c's MIDI clock: a 24 ppqn clock and transport on a Link session's grid (include/link_c.h).
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The rules are the ticker firmware's (main/link_sync.cpp, AGENTS.md "Clock is hardware-scheduled" and
 * "Anti-drift invariants"), made independent of ESP-IDF and of the Link implementation:
 *   - each pulse is scheduled at the timeline's time for it, never by adding pulse lengths, so a follower cannot
 *     drift in tempo, only lose position, and position is restored with SPP + Start / Continue;
 *   - the anchor moves both ways: a grid that moved back re-anchors instead of stalling until the old pulse
 *     comes round again;
 *   - a late call sends at most LC_CLOCK_MAX_CATCHUP pulses; more re-anchor without a burst;
 *   - SPP goes out before Start / Continue, both at a boundary, right before that boundary's clock;
 *   - a re-anchor while the gear runs sets 'realign': SPP + Continue at the next boundary. */
#include "link_c.h"

#include <string.h>

#define MIDI_CLOCK 0xF8u
#define MIDI_START 0xFAu
#define MIDI_CONTINUE 0xFBu
#define MIDI_STOP 0xFCu
#define MIDI_SPP 0xF2u
#define SPP_UNITS 16384                          /* 14 bits; 4 units a beat, 6 pulses a unit */
#define AHEAD_TOLERANCE 1                        /* a grid moved back by up to one pulse: wait, don't repeat */

void lc_clock_init(struct lc_clock *c, uint32_t boundary_beats, uint32_t flags)
{
    memset(c, 0, sizeof *c);
    c->boundary = (int64_t)(boundary_beats ? boundary_beats : 1u) * LC_PULSES;
    c->flags = flags;
}

void lc_clock_start(struct lc_clock *c)
{
    c->want_run = 1;
    c->pending_stop = 0;
    if (!c->running)
        c->pending_start = 1;
}

void lc_clock_stop(struct lc_clock *c)
{
    c->want_run = 0;
    c->pending_start = 0;
    c->realign = 0;
    c->pending_stop = 1;
}

/* host time of pulse k: time0 + (k / 24 beats - beat0) * mpb = time0 + (k * 1e6 - 24 * beat0) * mpb / 24e6 */
int64_t lc_clock_pulse_time(const struct lc_timeline *tl, int64_t pulse)
{
    return tl->time0 + lc_muldiv(pulse * LC_UBEAT - (int64_t)LC_PULSES * tl->beat0, (uint32_t)tl->mpb,
                                 (uint32_t)LC_PULSES * LC_UBEAT);
}

static int64_t pulse_at(const struct lc_timeline *tl, int64_t t)   /* the last pulse at or before t */
{
    int64_t k = lc_floor_div(lc_timeline_beat(tl, t) * LC_PULSES, (uint32_t)LC_UBEAT);
    while (lc_clock_pulse_time(tl, k + 1) <= t)
        k++;
    while (lc_clock_pulse_time(tl, k) > t)
        k--;
    return k;
}

uint32_t lc_clock_run(struct lc_clock *c, const struct lc_timeline *tl, int64_t now, uint8_t *out,
                      int64_t *next_due)
{
    uint32_t n = 0;
    int64_t k_now, k;
    if (c->pending_stop) {
        int ch;
        out[n++] = MIDI_STOP;
        if (c->flags & LC_CLOCK_ALL_NOTES_OFF)
            for (ch = 0; ch < 16; ch++) {
                out[n++] = (uint8_t)(0xB0u | (unsigned)ch);
                out[n++] = 123;
                out[n++] = 0;
            }
        c->pending_stop = 0;
        c->running = 0;
    }
    if (!tl || tl->mpb <= 0) {
        c->valid = 0;
        *next_due = INT64_MAX;
        return n;
    }
    k_now = pulse_at(tl, now);
    if (!c->valid) {
        c->next_pulse = k_now + 1;
        c->valid = 1;
        if (c->running)
            c->realign = 1;
    } else if (c->next_pulse > k_now + 1 + AHEAD_TOLERANCE) {
        c->next_pulse = k_now + 1;               /* the grid moved back: re-anchor, don't stall */
        c->jumps++;
        if (c->running)
            c->realign = 1;
    } else if (k_now - c->next_pulse + 1 > LC_CLOCK_MAX_CATCHUP) {
        c->skipped += (uint32_t)(k_now - c->next_pulse);
        c->next_pulse = k_now;                   /* too far behind: only the current pulse, no burst */
        c->jumps++;
        if (c->running)
            c->realign = 1;
    }
    for (k = c->next_pulse; k <= k_now; k++) {
        if (lc_phase(k, c->boundary) == 0) {
            int start = c->pending_start || (c->realign && c->running && c->want_run);
            if (start || (c->running && (c->flags & LC_CLOCK_SPP_EVERY_BOUNDARY))) {
                int64_t units = lc_phase(lc_floor_div(k, LC_PULSES / 4), SPP_UNITS);
                out[n++] = MIDI_SPP;
                out[n++] = (uint8_t)(units & 0x7F);
                out[n++] = (uint8_t)(units >> 7 & 0x7F);
            }
            if (start) {
                out[n++] = c->running ? MIDI_CONTINUE : MIDI_START;
                c->running = 1;
                c->pending_start = 0;
                c->realign = 0;
            }
        }
        if (c->running || (c->flags & LC_CLOCK_ALWAYS))
            out[n++] = MIDI_CLOCK;
        c->pulses++;
    }
    if (c->next_pulse <= k_now)
        c->next_pulse = k_now + 1;
    *next_due = lc_clock_pulse_time(tl, c->next_pulse);
    return n;
}
