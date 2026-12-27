/* link-c: Ableton Link for small, timing-sensitive devices, in portable C (include/link_c.h).
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Written from Ableton's Link 5.0b4 (GPL-2.0-or-later, Copyright 2016 Ableton AG), vendored in
 * components/link-esp/link. Where a rule comes from is named next to it: the file in
 * components/link-esp/link/include/ableton and the function. */
#include "link_c.h"

#include <string.h>

/* ---- Timings and limits (Link's) */
#define TTL_S 5                                  /* PeerGateway.hpp: ttl 5 */
#define BROADCAST_US 250000                      /* UdpMessenger.hpp: ttl * 1000 / ttlRatio 20 ms */
#define BROADCAST_MIN_US 50000                   /* UdpMessenger.hpp: minBroadcastPeriod */
#define MAX_TTL_S 10                             /* discovery/v1/Messages.hpp kMaxTtl */
#define REMEASURE_US 30000000                    /* Sessions.hpp scheduleRemeasurement */
#define SESSION_EPS_US 500000                    /* Sessions.hpp handleSuccessfulMeasurement */
#define DATA_POINTS 100                          /* Measurement.hpp kNumberDataPoints */
#define SAFE_MAGNITUDE ((int64_t)1 << 52)        /* SafeRange.hpp kMaxSafeMagnitude */

#define MSG_ALIVE 1
#define MSG_RESPONSE 2
#define MSG_BYEBYE 3
#define MSG_PING 1
#define MSG_PONG 2

#define KEY(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))
#define K_TMLN KEY('t', 'm', 'l', 'n')
#define K_SESS KEY('s', 'e', 's', 's')
#define K_STST KEY('s', 't', 's', 't')
#define K_MEP4 KEY('m', 'e', 'p', '4')
#define K_MEP6 KEY('m', 'e', 'p', '6')
#define K_AEP4 KEY('a', 'e', 'p', '4')
#define K_AEP6 KEY('a', 'e', 'p', '6')
#define K_HT KEY('_', '_', 'h', 't')
#define K_GT KEY('_', '_', 'g', 't')
#define K_PGT KEY('_', 'p', 'g', 't')

static const uint8_t ASDP[8] = {'_', 'a', 's', 'd', 'p', '_', 'v', 1};
static const uint8_t LINKV[8] = {'_', 'l', 'i', 'n', 'k', '_', 'v', 1};

/* ---- Arithmetic: 64 by 32-bit division from 32-bit divisions and shifts (no __udivdi3) */
static uint64_t udiv64(uint64_t a, uint32_t d, uint32_t *rem)
{
    uint32_t hi = (uint32_t)(a >> 32), lo = (uint32_t)a, q_lo = 0;
    uint64_t r;
    int i;
    if (hi == 0) {
        uint32_t q32 = lo / d;
        if (rem)
            *rem = lo - q32 * d;
        return q32;
    }
    r = hi % d;                                  /* the high word by a 32-bit division, the low one bit by bit */
    for (i = 31; i >= 0; i--) {
        r = r << 1 | (lo >> i & 1u);             /* (only constant 64-bit shifts: no __ashldi3 either) */
        q_lo <<= 1;
        if (r >= d) {
            r -= d;
            q_lo |= 1u;
        }
    }
    if (rem)
        *rem = (uint32_t)r;
    return (uint64_t)(hi / d) << 32 | q_lo;
}

/* trunc(x * m / d) for |x| < 2^52, m * d < 2^44: x = q d + r, so x m / d = q m + r m / d */
int64_t lc_muldiv(int64_t x, uint32_t m, uint32_t d)
{
    uint64_t a = x < 0 ? (uint64_t)0 - (uint64_t)x : (uint64_t)x;
    uint32_t r;
    uint64_t q = udiv64(a, d, &r);
    uint64_t v = q * m + udiv64((uint64_t)r * m, d, NULL);
    return x < 0 ? -(int64_t)v : (int64_t)v;
}

/* Tempo.hpp microsToBeats / beatsToMicros, truncating like vendored Link's Beats */
int64_t lc_us_to_beats(int64_t us, int32_t mpb) { return lc_muldiv(us, (uint32_t)LC_UBEAT, (uint32_t)mpb); }
int64_t lc_beats_to_us(int64_t beats, int32_t mpb) { return lc_muldiv(beats, (uint32_t)mpb, (uint32_t)LC_UBEAT); }

int64_t lc_floor_div(int64_t a, uint32_t d)
{
    uint32_t r;
    if (a >= 0)
        return (int64_t)udiv64((uint64_t)a, d, NULL);
    {
        int64_t q = -(int64_t)udiv64((uint64_t)0 - (uint64_t)a, d, &r);
        return r ? q - 1 : q;
    }
}

int64_t lc_phase(int64_t beats, int64_t quantum)   /* Phase.hpp phase(): [0, quantum) */
{
    if (quantum <= 0 || quantum > 0xFFFFFFFFll)
        return 0;
    return beats - lc_floor_div(beats, (uint32_t)quantum) * quantum;
}

uint32_t lc_bpm_milli(int32_t mpb) { return mpb > 0 ? (uint32_t)udiv64(60000000000ull, (uint32_t)mpb, NULL) : 0; }
int32_t lc_mpb_from_bpm_milli(uint32_t bpm_milli)
{
    uint64_t mpb = bpm_milli ? udiv64(60000000000ull, bpm_milli, NULL) : LC_MPB_MAX;
    return mpb > INT32_MAX ? INT32_MAX : (int32_t)mpb;   /* below 28 mBPM the quotient left int32 */
}

int64_t lc_timeline_beat(const struct lc_timeline *tl, int64_t t)   /* Timeline.hpp toBeats */
{
    return tl->beat0 + lc_us_to_beats(t - tl->time0, tl->mpb);
}
int64_t lc_timeline_time(const struct lc_timeline *tl, int64_t beat)   /* Timeline.hpp fromBeats */
{
    return tl->time0 + lc_beats_to_us(beat - tl->beat0, tl->mpb);
}

static int32_t clamp_mpb(int64_t mpb)            /* ClientSessionTimelines.hpp clampTempo, 20..999 BPM */
{
    return mpb < LC_MPB_MIN ? LC_MPB_MIN : mpb > LC_MPB_MAX ? LC_MPB_MAX : (int32_t)mpb;
}

/* ---- Wire: big-endian (NetworkByteStreamSerializable.hpp) */
struct wr {
    uint8_t *p;
    uint32_t n;
};
static void w8(struct wr *w, uint32_t v) { w->p[w->n++] = (uint8_t)v; }
static void w16(struct wr *w, uint32_t v) { w8(w, v >> 8); w8(w, v); }
static void w32(struct wr *w, uint32_t v) { w16(w, v >> 16); w16(w, v); }
static void w64(struct wr *w, int64_t v) { w32(w, (uint32_t)((uint64_t)v >> 32)); w32(w, (uint32_t)v); }
static void wbytes(struct wr *w, const uint8_t *b, uint32_t n) { memcpy(w->p + w->n, b, n); w->n += n; }
static void wkey(struct wr *w, uint32_t key, uint32_t size) { w32(w, key); w32(w, size); }
static uint32_t r32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static int64_t r64(const uint8_t *p) { return (int64_t)((uint64_t)r32(p) << 32 | r32(p + 4)); }
static int safe(int64_t v) { return v <= SAFE_MAGNITUDE && v >= -SAFE_MAGNITUDE; }

static void send(struct lc_node *n, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t len)
{
    if (n->ip && n->send)
        n->send(n->ctx, ip, port, p, len);
}

/* ---- Ghost time: GhostXForm with slope 1 (every Link measurement gives slope 1) */
static int64_t ghost(const struct lc_node *n, int64_t host) { return host + n->intercept; }

int64_t lc_beat_at(const struct lc_node *n, int64_t host_us) { return lc_timeline_beat(&n->timeline, ghost(n, host_us)); }
int64_t lc_time_at(const struct lc_node *n, int64_t beat) { return lc_timeline_time(&n->timeline, beat) - n->intercept; }
void lc_host_timeline(const struct lc_node *n, struct lc_timeline *out)
{
    *out = n->timeline;
    out->time0 -= n->intercept;
}
uint32_t lc_peers(const struct lc_node *n) { return n->enabled ? n->peer_count : 0; }
int32_t lc_mpb(const struct lc_node *n) { return n->timeline.mpb; }
int lc_playing(const struct lc_node *n) { return n->startstop_sync && n->startstop.playing; }
int64_t lc_play_beat(const struct lc_node *n) { return n->startstop.beats; }
uint32_t lc_changes(struct lc_node *n)
{
    uint32_t c = n->changes;
    n->changes = 0;
    return c;
}

static int id_eq(const uint8_t *a, const uint8_t *b) { return memcmp(a, b, 8) == 0; }

static uint32_t rnd(struct lc_node *n)           /* xorshift32 */
{
    uint32_t x = n->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return n->rng = x;
}
static void new_id(struct lc_node *n, uint8_t *id)   /* NodeId::random: printable ASCII, as Random.hpp */
{
    int i;
    for (i = 0; i < 8; i++)
        id[i] = (uint8_t)(33u + rnd(n) % 93u);
}

/* ---- Discovery messages (discovery/v1/Messages.hpp, PeerState.hpp toPayload) */
static uint32_t node_state(const struct lc_node *n, uint8_t type, uint8_t *b)
{
    struct wr w = {b, 0};
    wbytes(&w, ASDP, 8);
    w8(&w, type);
    w8(&w, type == MSG_BYEBYE ? 0u : TTL_S);
    w16(&w, 0);                                  /* group */
    wbytes(&w, n->id, 8);
    if (type == MSG_BYEBYE)
        return w.n;
    wkey(&w, K_TMLN, 24);
    w64(&w, n->timeline.mpb);
    w64(&w, n->timeline.beat0);
    w64(&w, n->timeline.time0);
    wkey(&w, K_SESS, 8);
    wbytes(&w, n->session, 8);
    wkey(&w, K_STST, 17);
    w8(&w, n->startstop.playing);
    w64(&w, n->startstop.beats);
    w64(&w, n->startstop.stamp);
    wkey(&w, K_MEP4, 6);
    w32(&w, n->ip);
    w16(&w, n->port);
    return w.n;
}

static void broadcast(struct lc_node *n, uint8_t type, uint32_t ip, uint16_t port, int64_t now)
{
    uint8_t b[128];
    send(n, ip, port, b, node_state(n, type, b));
    if (type == MSG_ALIVE) {
        n->last_broadcast = now;
        n->next_broadcast = now + BROADCAST_US;
    }
}

static void changed(struct lc_node *n, int64_t now)   /* tell the network soon, at least 50 ms apart */
{
    int64_t t = n->last_broadcast + BROADCAST_MIN_US;
    if (t < now)
        t = now;
    if (t < n->next_broadcast)
        n->next_broadcast = t;
}

/* ---- Sessions (Sessions.hpp, Controller.hpp) */
static void set_timeline(struct lc_node *n, const struct lc_timeline *tl)
{
    struct lc_timeline c = *tl;
    c.mpb = clamp_mpb(c.mpb);
    if (c.mpb != n->timeline.mpb)
        n->changes |= LC_CHANGED_TEMPO;
    if (memcmp(&c, &n->timeline, sizeof c) != 0)
        n->changes |= LC_CHANGED_TIMELINE;
    n->timeline = c;
}

static void forget_measurement(struct lc_node *n) { n->meas.active = 0; }

/* Controller.hpp resetState: a new node id founding a session of its own; the beat at now carries over */
static void reset_state(struct lc_node *n, int64_t now)
{
    struct lc_timeline tl;
    int64_t beat = n->fresh ? 0 : lc_beat_at(n, now);
    if (beat > SAFE_MAGNITUDE / 2 || beat < -(SAFE_MAGNITUDE / 2))   /* peers reject beats past 2^52 */
        beat = lc_phase(beat, (int64_t)1024 * LC_UBEAT);
    n->rng ^= (uint32_t)now;                     /* the same seed after a reboot must not give the same ids */
    if (!n->rng)
        n->rng = 0x9E3779B9u;
    new_id(n, n->id);
    memcpy(n->session, n->id, 8);
    n->intercept = -now;                         /* initXForm: ghost time 0 now */
    tl.mpb = n->timeline.mpb;
    tl.beat0 = beat;
    tl.time0 = 0;
    set_timeline(n, &tl);
    memset(&n->startstop, 0, sizeof n->startstop);   /* resetSessionStartStopState */
    memset(n->peers, 0, sizeof n->peers);        /* Peers resetPeers */
    memset(n->others, 0, sizeof n->others);      /* Sessions resetSession */
    forget_measurement(n);
    n->remeasure_at = 0;
    n->fresh = 0;
    n->answered = 0;
    if (n->peer_count)
        n->changes |= LC_CHANGED_PEERS;
    n->peer_count = 0;
    n->changes |= LC_CHANGED_SESSION | LC_CHANGED_TIMELINE;
    changed(n, now);
}

static void count_peers(struct lc_node *n, int64_t now)   /* Controller SessionPeerCounter */
{
    uint32_t i, c = 0;
    for (i = 0; i < LC_MAX_PEERS; i++)
        if (n->peers[i].used && id_eq(n->peers[i].session, n->session))
            c++;
    if (c != n->peer_count) {
        uint32_t old = n->peer_count;
        n->peer_count = c;
        n->changes |= LC_CHANGED_PEERS;
        if (old && !c)
            reset_state(n, now);                 /* down to zero: found a new session */
    }
}

static struct lc_peer *session_peer(struct lc_node *n, const uint8_t *session)
{
    struct lc_peer *first = NULL;
    uint32_t i;
    for (i = 0; i < LC_MAX_PEERS; i++) {
        struct lc_peer *p = &n->peers[i];
        if (!p->used || !id_eq(p->session, session))
            continue;
        if (id_eq(p->id, session))
            return p;                            /* launchSessionMeasurement: the founder first */
        if (!first)
            first = p;
    }
    return first;
}

static void send_ping(struct lc_node *n, uint32_t ip, uint16_t port, int64_t host, int64_t prev_ghost, int with_prev)
{
    uint8_t b[48];
    struct wr w = {b, 0};
    wbytes(&w, LINKV, 8);
    w8(&w, MSG_PING);
    wkey(&w, K_HT, 8);
    w64(&w, host);
    if (with_prev) {
        wkey(&w, K_PGT, 8);
        w64(&w, prev_ghost);
    }
    send(n, ip, port, b, w.n);
}

static int measure(struct lc_node *n, const uint8_t *session, int64_t now)   /* Measurement.hpp Impl() */
{
    struct lc_peer *p = session_peer(n, session);
    if (!p || n->meas.active || !n->ip)
        return 0;
    memset(&n->meas, 0, sizeof n->meas - sizeof n->meas.point2);
    n->meas.active = 1;
    memcpy(n->meas.session, session, 8);
    n->meas.ip = p->ip;
    n->meas.port = p->port;
    n->meas.due = now + LC_MEAS_RETRY_US;
    send_ping(n, p->ip, p->port, now, 0, 0);
    return 1;
}

static struct lc_other *other_find(struct lc_node *n, const uint8_t *session)
{
    uint32_t i;
    for (i = 0; i < LC_MAX_SESSIONS; i++)
        if (n->others[i].used && id_eq(n->others[i].id, session))
            return &n->others[i];
    return NULL;
}
/* a free entry, else one already compared whose peers have all gone: Link keeps 1024 sessions, this table is small,
 * and every restart of a peer's Link is a new session */
static struct lc_other *other_slot(struct lc_node *n)
{
    uint32_t i;
    for (i = 0; i < LC_MAX_SESSIONS; i++)
        if (!n->others[i].used)
            return &n->others[i];
    for (i = 0; i < LC_MAX_SESSIONS; i++)
        if (n->others[i].state == LC_OTHER_MEASURED && !session_peer(n, n->others[i].id))
            return &n->others[i];
    return NULL;
}

static void next_measurement(struct lc_node *n, int64_t now)
{
    uint32_t i;
    if (!n->meas.active && n->remeasure_at && now >= n->remeasure_at) {   /* before the others: they never end */
        n->remeasure_at = now + REMEASURE_US;
        measure(n, n->session, now);
    }
    for (i = 0; i < LC_MAX_SESSIONS && !n->meas.active; i++) {
        struct lc_other *o = &n->others[i];
        if (o->used && o->state == LC_OTHER_PENDING) {
            if (measure(n, o->id, now))
                o->state = LC_OTHER_MEASURING;
            else
                o->used = 0;                     /* no peer of it left to measure */
        }
    }
}

static void join(struct lc_node *n, struct lc_other *o, int64_t intercept, int64_t now)   /* joinSession */
{
    struct lc_other old;
    memcpy(old.id, n->session, 8);
    old.timeline = n->timeline;
    old.used = 1;
    old.state = LC_OTHER_MEASURED;
    memcpy(n->session, o->id, 8);
    if (intercept != n->intercept)
        n->changes |= LC_CHANGED_TIMELINE;
    n->intercept = intercept;
    set_timeline(n, &o->timeline);
    memset(&n->startstop, 0, sizeof n->startstop);
    *o = old;                                    /* the old session stays known, so it is not re-measured */
    n->changes |= LC_CHANGED_SESSION;
    n->remeasure_at = now + REMEASURE_US;
    changed(n, now);
    count_peers(n, now);
}

static int64_t round_half(int64_t x) { return x >= 0 ? (x + 1) >> 1 : -((-x + 1) >> 1); }      /* llround(x / 2) */
static int64_t round_quarter(int64_t x) { return x >= 0 ? (x + 2) >> 2 : -((-x + 2) >> 2); }   /* llround(x / 4) */

static void measured(struct lc_node *n, int ok, int64_t now)   /* MeasurementService + Sessions handlers */
{
    struct lc_measurement *m = &n->meas;
    struct lc_other *o = other_find(n, m->session);
    int current = id_eq(m->session, n->session);
    int64_t icpt = 0;
    m->active = 0;
    if (ok) {
        uint32_t i, j, c = m->n;
        for (i = 1; i < c; i++) {                /* insertion sort, ~100 points */
            int64_t v = m->point2[i];
            for (j = i; j > 0 && m->point2[j - 1] > v; j--)
                m->point2[j] = m->point2[j - 1];
            m->point2[j] = v;
        }
        /* Median.hpp, of the offsets (the points hold twice each) */
        icpt = c & 1u ? round_half(m->point2[c / 2]) : round_quarter(m->point2[c / 2 - 1] + m->point2[c / 2]);
    }
    if (current) {
        if (ok && icpt != n->intercept) {
            n->intercept = icpt;
            n->changes |= LC_CHANGED_TIMELINE;
        }
        if (!ok)
            n->remeasure_at = now + REMEASURE_US;
    } else if (o) {
        if (!ok) {                               /* handleFailedMeasurement: forget it and its peers */
            uint32_t i;
            for (i = 0; i < LC_MAX_PEERS; i++)
                if (n->peers[i].used && id_eq(n->peers[i].session, o->id))
                    n->peers[i].used = 0;
            o->used = 0;
        } else {
            int64_t diff = icpt - n->intercept;  /* newGhost - curGhost at the same host time */
            o->state = LC_OTHER_MEASURED;
            if (diff > SESSION_EPS_US ||
                ((diff < 0 ? -diff : diff) < SESSION_EPS_US && memcmp(o->id, n->session, 8) < 0))
                join(n, o, icpt, now);
        }
    }
    next_measurement(n, now);
}

static void pong(struct lc_node *n, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t len, int64_t now)
{
    struct lc_measurement *m = &n->meas;
    uint8_t sess[8] = {0};
    int64_t gt = 0, pgt = 0, ht = 0;
    uint32_t o = 0;
    if (!m->active || ip != m->ip || port != m->port)
        return;                                  /* Measurement: a Pong from another endpoint is ignored */
    if (++m->pongs > LC_MEAS_PONGS) {            /* pongs that never add up: ghost time 0, or no HostTime echo */
        measured(n, 0, now);
        return;
    }
    while (o + 8u <= len) {
        uint32_t key = r32(p + o), size = r32(p + o + 4);
        const uint8_t *v = p + o + 8;
        if (size > len - o - 8u)
            return;
        if (key == K_SESS && size == 8)
            memcpy(sess, v, 8);
        else if ((key == K_GT || key == K_PGT || key == K_HT) && size == 8) {
            int64_t t = r64(v);
            if (!safe(t))
                return;
            if (key == K_GT)
                gt = t;
            else if (key == K_PGT)
                pgt = t;
            else
                ht = t;
        } else if (key == K_SESS || key == K_GT || key == K_PGT || key == K_HT)
            return;
        o += 8u + size;
    }
    if (!id_eq(sess, m->session)) {
        measured(n, 0, now);
        return;
    }
    send_ping(n, ip, port, now, gt, 1);
    if (gt != 0 && ht != 0) {
        if (m->n < LC_MEAS_POINTS)
            m->point2[m->n++] = 2 * gt - (now + ht);
        if (pgt != 0 && m->n < LC_MEAS_POINTS)
            m->point2[m->n++] = (gt + pgt) - 2 * ht;
    }
    if (m->n > DATA_POINTS) {
        measured(n, 1, now);
    } else {
        m->due = now + LC_MEAS_RETRY_US;
        m->retries = 0;                          /* unlike Link (a total): pings unanswered in a row */
    }
}

static void ping(struct lc_node *n, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t len, int64_t now)
{
    uint8_t b[96];
    struct wr w = {b, 0};
    if (len > 32u)                               /* PingResponder: at most HostTime + PrevGHostTime */
        return;
    wbytes(&w, LINKV, 8);
    w8(&w, MSG_PONG);
    wkey(&w, K_SESS, 8);
    wbytes(&w, n->session, 8);
    wkey(&w, K_GT, 8);
    w64(&w, ghost(n, now));
    wbytes(&w, p, len);                          /* the ping's payload, echoed */
    send(n, ip, port, b, w.n);
    n->answered = 1;
}

static struct lc_peer *peer_slot(struct lc_node *n, const uint8_t *id)
{
    struct lc_peer *free = NULL;
    uint32_t i;
    for (i = 0; i < LC_MAX_PEERS; i++) {
        if (n->peers[i].used && id_eq(n->peers[i].id, id))
            return &n->peers[i];
        if (!n->peers[i].used && !free)
            free = &n->peers[i];
    }
    return free;
}

/* PeerState::fromPayload + isPeerStateFromSource + Peers::sawPeerOnGateway */
static void peer_state(struct lc_node *n, const uint8_t *id, uint32_t ttl, uint32_t src, const uint8_t *p,
                       uint32_t len, int64_t now)
{
    struct lc_peer s, *slot;
    uint32_t o = 0, have = 0;
    memset(&s, 0, sizeof s);
    while (o + 8u <= len) {
        uint32_t key = r32(p + o), size = r32(p + o + 4);
        const uint8_t *v = p + o + 8;
        if (size > len - o - 8u)
            return;                              /* "Payload with incorrect size" */
        switch (key) {
        case K_TMLN:
            if (size != 24)
                return;
            s.timeline.mpb = (int32_t)clamp_mpb(r64(v));
            if (r64(v) <= 0)
                return;                          /* "Invalid tempo" */
            s.timeline.beat0 = r64(v + 8);
            s.timeline.time0 = r64(v + 16);
            if (!safe(s.timeline.beat0) || !safe(s.timeline.time0))
                return;
            have |= 1u;
            break;
        case K_SESS:
            if (size != 8)
                return;
            memcpy(s.session, v, 8);
            have |= 2u;
            break;
        case K_STST:
            if (size != 17)
                return;
            s.startstop.playing = v[0] != 0;
            s.startstop.beats = r64(v + 1);
            s.startstop.stamp = r64(v + 9);
            if (!safe(s.startstop.beats) || !safe(s.startstop.stamp))
                return;                          /* StartStopState.hpp checkSafeMagnitude, both */
            break;
        case K_MEP4:
            if (size != 6)
                return;
            s.ip = r32(v);
            s.port = (uint16_t)(v[4] << 8 | v[5]);
            have |= 4u;
            break;
        case K_MEP6:                             /* an IPv6 endpoint replaces the v4 one in Link */
            have &= ~4u;
            break;
        case K_AEP4:
            if (size != 6 || r32(v) != src)
                return;                          /* isPeerStateFromSource: audio endpoint elsewhere */
            break;
        case K_AEP6:
            return;
        default:
            break;
        }
        o += 8u + size;
    }
    if (have != 7u || s.ip != src)
        return;                                  /* "peer state endpoint is not the sender" */
    /* a peer can only be in a session we founded after a pong of ours, so one that already is has it from before
     * a reboot that repeated our id: take another, or we would never measure it */
    if (!n->answered && id_eq(s.session, n->session) && id_eq(n->session, n->id)) {
        new_id(n, n->id);
        memcpy(n->session, n->id, 8);
        n->changes |= LC_CHANGED_SESSION;
        changed(n, now);
    }
    slot = peer_slot(n, id);
    if (!slot)
        return;
    memcpy(s.id, id, 8);
    s.used = 1;
    s.expires = now + (int64_t)(ttl < MAX_TTL_S ? ttl : MAX_TTL_S) * 1000000;
    *slot = s;

    if (id_eq(s.session, n->session)) {
        if (s.timeline.beat0 > n->timeline.beat0) {   /* updateTimeline: the larger beat origin wins */
            set_timeline(n, &s.timeline);
            changed(n, now);
        }
        if (s.startstop.stamp > n->startstop.stamp) {   /* handleStartStopStateFromSession */
            if (n->startstop_sync && s.startstop.playing != n->startstop.playing)
                n->changes |= LC_CHANGED_PLAYING;
            n->startstop = s.startstop;
            changed(n, now);                     /* relayed even with sync off */
        }
    } else {
        struct lc_other *x = other_find(n, s.session);
        if (!x) {
            x = other_slot(n);
            if (x) {
                memset(x, 0, sizeof *x);
                x->used = 1;
                memcpy(x->id, s.session, 8);
                x->timeline = s.timeline;
                x->state = LC_OTHER_PENDING;
                next_measurement(n, now);
            }
        } else if (s.timeline.beat0 > x->timeline.beat0) {
            x->timeline = s.timeline;
        }
    }
    count_peers(n, now);
}

void lc_receive(struct lc_node *n, int64_t now, uint32_t ip, uint16_t port, const uint8_t *data, uint32_t len)
{
    if (!n->enabled || len < 9u || len > LC_MSG_MAX)
        return;
    if (memcmp(data, LINKV, 8) == 0) {
        if (data[8] == MSG_PING)
            ping(n, ip, port, data + 9, len - 9u, now);
        else if (data[8] == MSG_PONG)
            pong(n, ip, port, data + 9, len - 9u, now);
        return;
    }
    if (len < 20u || memcmp(data, ASDP, 8) != 0)
        return;
    if (id_eq(data + 12, n->id) || data[10] || data[11])
        return;                                  /* our own, or another group */
    switch (data[8]) {
    case MSG_ALIVE:
        broadcast(n, MSG_RESPONSE, ip, port, now);
        peer_state(n, data + 12, data[9], ip, data + 20, len - 20u, now);
        break;
    case MSG_RESPONSE:
        peer_state(n, data + 12, data[9], ip, data + 20, len - 20u, now);
        break;
    case MSG_BYEBYE: {
        struct lc_peer *p = peer_slot(n, data + 12);
        if (p && p->used && id_eq(p->id, data + 12)) {
            p->used = 0;
            count_peers(n, now);
        }
        break;
    }
    default:
        break;
    }
}

int64_t lc_poll(struct lc_node *n, int64_t now)
{
    int64_t next = now + 1000000;
    uint32_t i;
    if (!n->enabled)
        return next;
    for (i = 0; i < LC_MAX_PEERS; i++) {         /* PeerGateway prune: past its ttl */
        if (n->peers[i].used && n->peers[i].expires <= now) {
            n->peers[i].used = 0;
            count_peers(n, now);
        }
    }
    if (n->meas.active && now >= n->meas.due) {  /* Measurement resetTimer */
        if (n->meas.retries < LC_MEAS_RETRIES) {
            n->meas.retries++;
            n->meas.due = now + LC_MEAS_RETRY_US;
            send_ping(n, n->meas.ip, n->meas.port, now, 0, 0);
        } else {
            measured(n, 0, now);
        }
    }
    next_measurement(n, now);
    if (n->ip && now >= n->next_broadcast)
        broadcast(n, MSG_ALIVE, LC_MCAST_IP, LC_MCAST_PORT, now);

    if (n->ip && n->next_broadcast < next)
        next = n->next_broadcast;
    if (n->meas.active && n->meas.due < next)
        next = n->meas.due;
    if (n->remeasure_at && !n->meas.active && n->remeasure_at < next)
        next = n->remeasure_at;
    for (i = 0; i < LC_MAX_PEERS; i++)
        if (n->peers[i].used && n->peers[i].expires < next)
            next = n->peers[i].expires;
    return next < now ? now : next;
}

void lc_init(struct lc_node *n, uint32_t ip, uint16_t port, lc_send_fn send_fn, void *ctx, uint32_t seed,
             int32_t mpb)
{
    memset(n, 0, sizeof *n);
    n->send = send_fn;
    n->ctx = ctx;
    n->ip = ip;
    n->port = port;
    n->rng = seed ? seed : 0x9E3779B9u;
    n->timeline.mpb = clamp_mpb(mpb);
    n->fresh = 1;
}

void lc_set_address(struct lc_node *n, uint32_t ip, uint16_t port)
{
    n->ip = ip;
    n->port = port;
    n->next_broadcast = n->last_broadcast;       /* tell the new network at once */
}

void lc_enable(struct lc_node *n, int on, int64_t now)
{
    if (!on) {
        if (n->enabled)
            broadcast(n, MSG_BYEBYE, LC_MCAST_IP, LC_MCAST_PORT, now);
        n->enabled = 0;
        memset(n->peers, 0, sizeof n->peers);
        forget_measurement(n);
        if (n->peer_count)
            n->changes |= LC_CHANGED_PEERS;
        n->peer_count = 0;
        return;
    }
    if (n->enabled)
        return;
    n->enabled = 1;
    n->last_broadcast = now - BROADCAST_MIN_US;
    n->next_broadcast = now;
    reset_state(n, now);                         /* RtClientStateSetter updateEnabled: always reset */
}

void lc_enable_start_stop_sync(struct lc_node *n, int on) { n->startstop_sync = on ? 1u : 0u; }

/* SessionState::setTempo then ClientSessionTimelines.hpp updateSessionTimelineFromClient: the beat at now is kept,
 * and the new beat origin is past the old one so peers take it */
void lc_set_tempo(struct lc_node *n, int32_t mpb, int64_t now)
{
    struct lc_timeline tl;
    int64_t g = ghost(n, now), b;
    mpb = clamp_mpb(mpb);
    if (mpb == n->timeline.mpb)
        return;
    b = lc_timeline_beat(&n->timeline, g);
    tl.mpb = mpb;
    tl.beat0 = b > n->timeline.beat0 + 1 ? b : n->timeline.beat0 + 1;   /* Beats{1}: one micro-beat */
    tl.time0 = g + lc_beats_to_us(tl.beat0 - b, mpb);
    set_timeline(n, &tl);
    changed(n, now);
}

void lc_set_playing(struct lc_node *n, int playing, int64_t beat, int64_t now)
{
    int64_t stamp = ghost(n, now);
    if (!n->startstop_sync || stamp <= n->startstop.stamp)
        return;                                  /* handleClientState: sync on, and newer only */
    if ((playing != 0) != (n->startstop.playing != 0))
        n->changes |= LC_CHANGED_PLAYING;
    n->startstop.playing = playing != 0;
    n->startstop.beats = beat;
    n->startstop.stamp = stamp;
    changed(n, now);
}
