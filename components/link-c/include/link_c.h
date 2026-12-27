/* link-c: Ableton Link for small, timing-sensitive devices, in portable C.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from Ableton's Link 5.0b4 sources (github.com/Ableton/link, GPL-2.0-or-later, Copyright 2016
 * Ableton AG; vendored in components/link-esp/link): its discovery (_asdp_v 1), measurement (_link_v 1) and
 * session rules, with the same wire format and timings, so a device joins a session of Ableton Live, the iOS apps,
 * official Link peers and other Link devices.
 *
 * What it asks of the firmware, and nothing else:
 *   - two UDP sockets: one bound to 0.0.0.0:20808 and joined to 224.76.78.75 (multicast receive), one bound to
 *     the device's address and a port of its choosing (every datagram is sent from it, and it receives too);
 *     every received datagram goes to lc_receive(), every datagram the library wants sent comes out of the
 *     send callback;
 *   - a monotonic clock in microseconds (int64), passed into every call that needs the time;
 *   - a call to lc_poll() whenever its returned deadline passes (or every few milliseconds).
 * No sockets, threads, heap, floating point or 64-bit division: it runs from a bare-metal main loop, an RTOS task
 * or a desktop process alike. All state lives in struct lc_node (about 2 KB with the defaults below). One node is
 * not thread-safe: call it from one context.
 *
 * Units: times are microseconds; tempo is microseconds a beat (mpb, 60060..3000000 = 999..20 BPM); beats are
 * micro-beats (1 beat = 1000000), as on Link's wire. The session's beat counts from session beat 0, so its
 * phase modulo a quantum (lc_phase) is what official Link's beatAtTime(t, quantum) gives.
 *
 * The MIDI clock (struct lc_clock, below) turns the session into a 24 ppqn clock with Start / Continue / Song
 * Position on a bar or phrase line, for a hardware timer to emit; it needs only a timeline (struct lc_timeline),
 * so it also runs on top of another Link implementation. */
#ifndef LINK_C_H
#define LINK_C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LC_MCAST_IP 0xE04C4E4Bu                  /* 224.76.78.75, host order */
#define LC_MCAST_PORT 20808u
#define LC_MSG_MAX 512u                          /* Link's datagrams are shorter */
#define LC_UBEAT 1000000                         /* micro-beats a beat */
#define LC_MPB_MIN 60060                         /* 999 BPM, Link's clamp */
#define LC_MPB_MAX 3000000                       /* 20 BPM */

#ifndef LC_MAX_PEERS
#define LC_MAX_PEERS 8                           /* peers kept; more are not seen */
#endif
#ifndef LC_MAX_SESSIONS
#define LC_MAX_SESSIONS 4                        /* other sessions kept while measured and compared */
#endif
#ifndef LC_MEAS_RETRIES
#define LC_MEAS_RETRIES 12                       /* pings unanswered in a row before a measurement fails (Link: 5
                                                    in total, which a lossy radio exhausts before 100 points) */
#endif
#ifndef LC_MEAS_RETRY_US
#define LC_MEAS_RETRY_US 250000                  /* Link: 50 ms; longer rides out a busy 2.4 GHz access point */
#endif
#define LC_MEAS_POINTS 102                       /* Link finishes above 100 data points */
#define LC_MEAS_PONGS (2 * LC_MEAS_POINTS)       /* pongs one measurement takes before it fails */

typedef int (*lc_send_fn)(void *ctx, uint32_t ip, uint16_t port, const uint8_t *data, uint32_t len);

/* A timeline: beat beat0 is at time time0, at mpb microseconds a beat. In a node it is in ghost time (the
 * session's shared clock); lc_host_timeline() gives it in host time, as struct lc_clock wants it. */
struct lc_timeline {
    int32_t mpb;
    int64_t beat0;                               /* micro-beats */
    int64_t time0;                               /* microseconds */
};

struct lc_startstop {
    uint8_t playing;
    int64_t beats;                               /* the session beat it takes effect at, micro-beats */
    int64_t stamp;                               /* ghost time it was made; the later one wins */
};

struct lc_peer {
    uint8_t used;
    uint8_t id[8], session[8];
    struct lc_timeline timeline;
    struct lc_startstop startstop;
    uint32_t ip;                                 /* its measurement endpoint (mep4) */
    uint16_t port;
    int64_t expires;                             /* host time it is forgotten at (its ttl) */
};

struct lc_other {                                /* a session we are not in */
    uint8_t used;
    uint8_t state;                               /* LC_OTHER_PENDING, _MEASURING, _MEASURED */
    uint8_t id[8];
    struct lc_timeline timeline;
};

#define LC_OTHER_PENDING 0
#define LC_OTHER_MEASURING 1
#define LC_OTHER_MEASURED 2

struct lc_measurement {                          /* one at a time */
    uint8_t active;
    uint8_t session[8];
    uint32_t ip;
    uint16_t port;
    uint8_t retries;
    int64_t due;                                 /* host time of the next ping if no pong arrives */
    uint32_t pongs;
    uint32_t n;
    int64_t point2[LC_MEAS_POINTS];              /* twice each (ghost - host) offset */
};

struct lc_node {
    lc_send_fn send;
    void *ctx;
    uint32_t ip;                                 /* our address, host order; 0: no network */
    uint16_t port;                               /* the unicast socket's port */
    uint8_t enabled, startstop_sync;
    uint8_t fresh;                               /* never enabled: the first session starts at beat 0 */
    uint8_t answered;                            /* a ping was answered since the last reset */
    uint8_t id[8];
    uint8_t session[8];
    struct lc_timeline timeline;                 /* the session's, ghost time */
    struct lc_startstop startstop;               /* the session's */
    int64_t intercept;                           /* ghost = host + intercept */
    int64_t remeasure_at;                        /* host time our session is measured again (Link: 30 s) */
    int64_t next_broadcast, last_broadcast;
    uint32_t peer_count;
    uint32_t changes;                            /* LC_CHANGED_* since lc_changes() */
    uint32_t rng;
    struct lc_peer peers[LC_MAX_PEERS];
    struct lc_other others[LC_MAX_SESSIONS];
    struct lc_measurement meas;
};

#define LC_CHANGED_PEERS 1u                      /* the number of peers in our session */
#define LC_CHANGED_TEMPO 2u
#define LC_CHANGED_TIMELINE 4u                   /* any change of the beat grid (tempo, join, re-measurement) */
#define LC_CHANGED_PLAYING 8u                    /* start / stop (only with start / stop sync on) */
#define LC_CHANGED_SESSION 16u                   /* joined another session, or founded a new one */

/* Set up a node (disabled). ip and port are the unicast socket's (host order; ip 0 if not on a network yet).
 * seed feeds the node id (any value that differs between devices: a MAC address, a hardware random number). */
void lc_init(struct lc_node *n, uint32_t ip, uint16_t port, lc_send_fn send, void *ctx, uint32_t seed,
             int32_t mpb);
/* The network changed: a new address or port; ip 0 means it is gone (peers then time out). */
void lc_set_address(struct lc_node *n, uint32_t ip, uint16_t port);
/* On: a new node and a session of its own, the beat at now carried over (Link resets on enable so a device
 * joining a session never hijacks its tempo). Off: ByeBye to the network. */
void lc_enable(struct lc_node *n, int on, int64_t now);
/* Link's start / stop sync (off by default, as in Link). Off: the session's start / stop state is relayed but
 * lc_playing() does not follow it. */
void lc_enable_start_stop_sync(struct lc_node *n, int on);
/* Every datagram received on either socket: the sender's address and port, host order. */
void lc_receive(struct lc_node *n, int64_t now, uint32_t ip, uint16_t port, const uint8_t *data, uint32_t len);
/* Timers: broadcasts, measurement retries, peer time-outs. Returns the host time it next wants to run. */
int64_t lc_poll(struct lc_node *n, int64_t now);

/* The session */
uint32_t lc_peers(const struct lc_node *n);                         /* peers in our session */
int32_t lc_mpb(const struct lc_node *n);                            /* tempo, microseconds a beat */
int64_t lc_beat_at(const struct lc_node *n, int64_t host_us);       /* session beat, micro-beats */
int64_t lc_time_at(const struct lc_node *n, int64_t beat);          /* host time of a session beat */
void lc_host_timeline(const struct lc_node *n, struct lc_timeline *out);
int lc_playing(const struct lc_node *n);
int64_t lc_play_beat(const struct lc_node *n);                      /* the beat the start / stop took effect at */
uint32_t lc_changes(struct lc_node *n);                             /* LC_CHANGED_* since the last call */

/* Our own changes, effective at host time now */
void lc_set_tempo(struct lc_node *n, int32_t mpb, int64_t now);     /* the beat at now is kept */
void lc_set_playing(struct lc_node *n, int playing, int64_t beat, int64_t now);   /* from session beat 'beat' */

/* Arithmetic (exported for the tests and for firmware that needs it): truncating, as vendored Link */
int64_t lc_us_to_beats(int64_t us, int32_t mpb);
int64_t lc_beats_to_us(int64_t beats, int32_t mpb);
int64_t lc_phase(int64_t beats, int64_t quantum);                  /* beats modulo quantum, in [0, quantum) */
int64_t lc_floor_div(int64_t a, uint32_t d);                       /* floor(a / d), no 64-bit division */
int64_t lc_muldiv(int64_t x, uint32_t m, uint32_t d);              /* trunc(x * m / d), m and d below 2^32 */
uint32_t lc_bpm_milli(int32_t mpb);                                 /* 120000 for 120 BPM */
int32_t lc_mpb_from_bpm_milli(uint32_t bpm_milli);
int64_t lc_timeline_beat(const struct lc_timeline *tl, int64_t t);
int64_t lc_timeline_time(const struct lc_timeline *tl, int64_t beat);

/* ---- The MIDI clock
 * 24 pulses a beat on the session's grid. lc_clock_run() emits the bytes due at 'now' and returns when it next
 * wants to run: arm a one-shot hardware timer for that time and call it again when it fires (and whenever the
 * session changes: lc_changes() & LC_CHANGED_TIMELINE). Calling it early emits nothing and is harmless. The
 * deadline comes from the timeline each time, never from adding pulse lengths, so it cannot drift.
 * Transport: lc_clock_start() asks for Start; it goes out at the next boundary (a multiple of 'boundary' beats on
 * the session grid), after a Song Position Pointer for that beat, right before that boundary's clock. A jump of
 * the grid (another peer forced a beat, a session join) or a stall too long to catch up re-anchors the clock
 * without a burst; if the gear was running it then gets SPP + Continue at the next boundary, so it never plays
 * from a wrong position for longer than one boundary. lc_clock_stop() sends Stop (and All Notes Off on all 16
 * channels with LC_CLOCK_ALL_NOTES_OFF) with the next call. */
#define LC_CLOCK_ALWAYS 1u                       /* clock even while stopped (most gear wants that) */
#define LC_CLOCK_ALL_NOTES_OFF 2u                /* Stop also sends CC 123 on all 16 channels */
#define LC_CLOCK_SPP_EVERY_BOUNDARY 4u           /* a Song Position Pointer at every boundary while running */
#define LC_CLOCK_MAX_CATCHUP 2                   /* pulses sent at once when a call is late; more re-anchor */
#define LC_CLOCK_OUT_MAX 64                      /* bytes one lc_clock_run() can emit */
#define LC_PULSES 24

struct lc_clock {
    int64_t boundary;                            /* pulses (24 a beat) between Start / Continue points */
    uint32_t flags;
    uint8_t valid;                               /* next_pulse is anchored */
    uint8_t want_run, running;                   /* asked to run; what the gear was last told */
    uint8_t pending_start, pending_stop, realign;
    int64_t next_pulse;                          /* index of the next pulse (1/24 beat units) */
    uint32_t pulses, jumps, skipped;             /* counters, for diagnostics */
};

void lc_clock_init(struct lc_clock *c, uint32_t boundary_beats, uint32_t flags);   /* e.g. 4: a 4/4 bar */
void lc_clock_start(struct lc_clock *c);
void lc_clock_stop(struct lc_clock *c);
/* tl: the session in host time (lc_host_timeline), or NULL when there is none (no clock). Returns the number of
 * bytes written to out (at most LC_CLOCK_OUT_MAX) and sets *next_due. */
uint32_t lc_clock_run(struct lc_clock *c, const struct lc_timeline *tl, int64_t now, uint8_t *out,
                      int64_t *next_due);
int64_t lc_clock_pulse_time(const struct lc_timeline *tl, int64_t pulse);   /* host time of pulse k */

#ifdef __cplusplus
}
#endif
#endif
