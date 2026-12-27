/* link-c's host witness (tools/link-c-witness.sh): the library's wire bytes against official Link's, its arithmetic
 * against 128-bit references, nodes on a simulated network (latency, jitter, loss, partitions, clock offsets),
 * and the MIDI clock under a simulated hardware timer. Built with ASan + UBSan. Prints one PASS / FAIL line per
 * check and "LINK-C WITNESS: PASS (n/n)". */
#include "link_c.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_pass, g_fail;
static void check(int ok, const char *what, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
#include <stdarg.h>
static void check(int ok, const char *what, const char *fmt, ...)
{
    va_list ap;
    printf("%s %s", ok ? "PASS" : "FAIL", what);
    if (fmt && *fmt) {
        printf(": ");
        va_start(ap, fmt);
        vprintf(fmt, ap);
        va_end(ap);
    }
    printf("\n");
    if (ok)
        g_pass++;
    else
        g_fail++;
}

static uint64_t g_rng = 0x2545F4914F6CDD1Dull;
static uint32_t rnd32(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 7;
    g_rng ^= g_rng << 17;
    return (uint32_t)(g_rng >> 16);
}
static int64_t rnd_range(int64_t lo, int64_t hi)
{
    uint64_t span = (uint64_t)hi - (uint64_t)lo + 1u;
    return (int64_t)((uint64_t)lo + (((uint64_t)rnd32() << 32 | rnd32()) % span));
}

/* ---------------------------------------------------------------- wire bytes */
static uint8_t g_cap[LC_MSG_MAX];                 /* the last discovery datagram sent */
static uint32_t g_cap_len, g_cap_ip, g_pings;
static uint8_t g_ping[64];                        /* the last ping sent */
static uint32_t g_ping_len;
static int cap_send(void *ctx, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t n)
{
    (void)ctx;
    (void)port;
    if (n > 8 && memcmp(p, "_link_v\x01", 8) == 0) {
        g_pings++;
        if (p[8] == 1 && n <= sizeof g_ping) {
            memcpy(g_ping, p, n);
            g_ping_len = n;
        }
        return 0;
    }
    memcpy(g_cap, p, n);
    g_cap_len = n;
    g_cap_ip = ip;
    return 0;
}

static void test_wire(void)
{
    /* tools/link-payload-wire-witness.sh golden, v4-noaudio: official Link 5.0b4's toPayload(PeerState) for
     * node/session "ABCDEFGH", 120 BPM, beat origin 12.5, time origin 987654321, playing at beat 4 stamped 12345,
     * measurement endpoint 10.0.0.2:54146 (the first 87 bytes; the rest of its buffer is unused) */
    static const char *golden =
        "746d6c6e00000018000000000007a1200000000000bebc20000000003ade68b17365737300000008414243444546474873747374"
        "000000110100000000003d090000000000000030396d657034000000060a000002d382";
    uint8_t want[87];
    struct lc_node n;
    int i, ok;
    for (i = 0; i < 87; i++) {
        unsigned v;
        sscanf(golden + 2 * i, "%2x", &v);
        want[i] = (uint8_t)v;
    }
    lc_init(&n, 0x0A000002u, 54146, cap_send, NULL, 1, 500000);
    lc_enable(&n, 1, 1000);
    memcpy(n.id, "ABCDEFGH", 8);
    memcpy(n.session, "ABCDEFGH", 8);
    n.timeline.mpb = 500000;
    n.timeline.beat0 = 12500000;
    n.timeline.time0 = 987654321;
    n.startstop.playing = 1;
    n.startstop.beats = 4000000;
    n.startstop.stamp = 12345;
    g_cap_len = 0;
    lc_poll(&n, 2000);
    ok = g_cap_len == 20 + 87 && g_cap_ip == LC_MCAST_IP && memcmp(g_cap, "_asdp_v\x01\x01\x05\x00\x00" "ABCDEFGH", 20) == 0 &&
         memcmp(g_cap + 20, want, 87) == 0;
    check(ok, "alive message: header and payload byte-identical to official Link 5.0b4", "%u bytes", g_cap_len);

    /* parse it back as a peer would: another node receiving this datagram from 10.0.0.2 sees one peer */
    {
        struct lc_node m;
        uint8_t msg[LC_MSG_MAX];
        uint32_t len = g_cap_len;
        memcpy(msg, g_cap, len);
        lc_init(&m, 0x0A000003u, 4000, cap_send, NULL, 7, 500000);
        lc_enable(&m, 1, 1000);
        lc_receive(&m, 3000, 0x0A000002u, 54146, msg, len);
        ok = m.peers[0].used && m.peers[0].timeline.mpb == 500000 && m.peers[0].timeline.beat0 == 12500000 &&
             m.peers[0].timeline.time0 == 987654321 && m.peers[0].port == 54146 && m.peers[0].startstop.playing &&
             g_cap_len == 107 && g_cap[8] == 2 && g_cap_ip == 0x0A000002u && g_pings == 1;
        check(ok, "parses official Link's alive back, answers with a response, starts measuring its session", NULL);
        /* the same state from another address: dropped, as Link 5.0b4's isPeerStateFromSource */
        lc_init(&m, 0x0A000003u, 4000, cap_send, NULL, 7, 500000);
        lc_enable(&m, 1, 1000);
        lc_receive(&m, 3000, 0x0A000009u, 54146, msg, len);
        check(!m.peers[0].used, "a peer state whose mep4 is not the sender is dropped", NULL);
    }
}

/* ---------------------------------------------------------------- arithmetic */
static void test_math(void)
{
    int i, bad = 0;
    for (i = 0; i < 200000; i++) {
        int64_t us = rnd_range(-((int64_t)1 << 52), (int64_t)1 << 52);
        int32_t mpb = (int32_t)rnd_range(LC_MPB_MIN, LC_MPB_MAX);
        __int128 ref = (__int128)us * LC_UBEAT / mpb;   /* C division truncates, as Link's casts */
        int64_t b = lc_us_to_beats(us, mpb);
        int64_t beats = rnd_range(-((int64_t)1 << 52), (int64_t)1 << 52);
        __int128 ref2 = (__int128)beats * mpb / LC_UBEAT;
        uint32_t d = (uint32_t)rnd_range(1, 0xFFFFFFFFll);
        int64_t a = rnd_range(INT64_MIN / 2, INT64_MAX / 2);
        __int128 fl = a / (__int128)d;
        if (a % (__int128)d != 0 && a < 0)
            fl -= 1;
        if (b != (int64_t)ref || lc_beats_to_us(beats, mpb) != (int64_t)ref2 || lc_floor_div(a, d) != (int64_t)fl)
            bad++;
        {
            int64_t q = rnd_range(1, 64) * LC_UBEAT, ph = lc_phase(beats, q);
            if (ph < 0 || ph >= q || (beats - ph) % q != 0)
                bad++;
        }
    }
    check(bad == 0, "beats <-> microseconds, floor division and phase match 128-bit references", "200000 cases, %d wrong", bad);
    check(lc_bpm_milli(500000) == 120000 && lc_mpb_from_bpm_milli(97000) == 618556 && lc_bpm_milli(60060) == 999000,
          "tempo conversions", "120 BPM = %u mBPM, 97 BPM = %d us a beat", lc_bpm_milli(500000), lc_mpb_from_bpm_milli(97000));
}

/* ---------------------------------------------------------------- simulated network */
#define SIM_NODES 4
#define SIM_QUEUE 4096
struct simnode {
    struct lc_node n;
    int64_t offset;                              /* host clock = true time + offset */
    int up;                                      /* on the network */
    int island;                                  /* partitions: only the same island hears it */
    int64_t next_poll;
};
struct packet {
    int64_t at;                                  /* true time of delivery */
    int to;
    uint32_t from_ip;
    uint16_t from_port;
    uint32_t len;
    uint8_t data[LC_MSG_MAX];
};
static struct simnode g_nodes[SIM_NODES];
static int g_count;
static struct packet g_queue[SIM_QUEUE];
static int g_queued;
static int64_t g_now;                            /* true time */
static uint32_t g_loss_permille;
static int64_t g_latency = 1500, g_jitter = 1000;

static void enqueue(int to, struct simnode *from, const uint8_t *p, uint32_t len)
{
    struct packet *q;
    if (g_queued >= SIM_QUEUE || !g_nodes[to].up || g_nodes[to].island != from->island)
        return;
    if (g_loss_permille && rnd32() % 1000u < g_loss_permille)
        return;
    q = &g_queue[g_queued++];
    q->at = g_now + g_latency + (int64_t)(rnd32() % (uint32_t)(g_jitter + 1));
    q->to = to;
    q->from_ip = from->n.ip;
    q->from_port = from->n.port;
    q->len = len;
    memcpy(q->data, p, len);
}

static int sim_send(void *ctx, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t len)
{
    struct simnode *from = ctx;
    int i;
    if (!from->up)
        return -1;
    for (i = 0; i < g_count; i++) {
        struct simnode *s = &g_nodes[i];
        if (s == from)
            continue;
        if (ip == LC_MCAST_IP || (ip == s->n.ip && port == s->n.port))
            enqueue(i, from, p, len);
    }
    return 0;
}

static int64_t host(int i) { return g_now + g_nodes[i].offset; }

static void sim_add(int64_t offset, int32_t mpb)
{
    struct simnode *s = &g_nodes[g_count];
    memset(s, 0, sizeof *s);
    s->offset = offset;
    s->up = 1;
    lc_init(&s->n, 0x0A000010u + (uint32_t)g_count, (uint16_t)(40000 + g_count), sim_send, s, 0x1234u + (uint32_t)g_count * 77u, mpb);
    g_count++;
}

static void sim_run(int64_t until)
{
    while (g_now < until) {
        int i, j;
        g_now += 100;
        for (j = 0; j < g_queued;) {
            if (g_queue[j].at <= g_now) {
                struct packet p = g_queue[j];
                g_queue[j] = g_queue[--g_queued];
                if (g_nodes[p.to].up)
                    lc_receive(&g_nodes[p.to].n, host(p.to), p.from_ip, p.from_port, p.data, p.len);
            } else {
                j++;
            }
        }
        for (i = 0; i < g_count; i++)
            if (host(i) >= g_nodes[i].next_poll)
                g_nodes[i].next_poll = lc_poll(&g_nodes[i].n, host(i));
    }
}

/* the largest |beat_i - beat_0| at one true moment, in microseconds of the session tempo */
static double phase_spread_us(void)
{
    double worst = 0;
    int i;
    int64_t b0 = lc_beat_at(&g_nodes[0].n, host(0));
    for (i = 1; i < g_count; i++) {
        double d = (double)(lc_beat_at(&g_nodes[i].n, host(i)) - b0) * lc_mpb(&g_nodes[0].n) / 1e6;
        if (d < 0)
            d = -d;
        if (d > worst)
            worst = d;
    }
    return worst;
}

static int same_session(void)
{
    int i;
    for (i = 1; i < g_count; i++)
        if (memcmp(g_nodes[i].n.session, g_nodes[0].n.session, 8) != 0)
            return 0;
    return 1;
}

static void sim_reset(void)
{
    memset(g_nodes, 0, sizeof g_nodes);
    g_count = 0;
    g_queued = 0;
    g_now = 0;
    g_loss_permille = 0;
}

static void test_join(void)
{
    double spread;
    int64_t t_join = -1;
    int i;
    sim_reset();
    /* three devices whose clocks differ by seconds; the oldest session (node 0, up first) must win */
    sim_add(5000000000ll, 500000);
    sim_add(-123456789ll, 600000);
    sim_add(987654321ll, 428571);
    lc_enable(&g_nodes[0].n, 1, host(0));
    sim_run(3000000);
    lc_enable(&g_nodes[1].n, 1, host(1));
    lc_enable(&g_nodes[2].n, 1, host(2));
    while (g_now < 20000000) {
        sim_run(g_now + 10000);
        if (t_join < 0 && same_session() && lc_peers(&g_nodes[0].n) == 2 && lc_peers(&g_nodes[1].n) == 2 &&
            lc_peers(&g_nodes[2].n) == 2)
            t_join = g_now - 3000000;
    }
    check(t_join >= 0 && t_join < 3000000, "three nodes join one session, each sees two peers",
          "after %.2f s", (double)t_join / 1e6);
    check(same_session() && memcmp(g_nodes[0].n.session, g_nodes[0].n.id, 8) == 0 && lc_mpb(&g_nodes[1].n) == 500000 &&
              lc_mpb(&g_nodes[2].n) == 500000,
          "the oldest session wins and its tempo is everyone's", "120 BPM from node 0");
    spread = phase_spread_us();
    check(spread < 300, "beat phase agrees across the three clocks", "worst %.1f us (1.5 ms latency, 1 ms jitter)", spread);

    /* tempo from node 2, beat at the change kept */
    {
        int64_t before = lc_beat_at(&g_nodes[2].n, host(2));
        lc_set_tempo(&g_nodes[2].n, 400000, host(2));
        check(lc_beat_at(&g_nodes[2].n, host(2)) - before == 0, "a tempo change keeps the beat at the moment it is made", NULL);
        sim_run(g_now + 1000000);
        check(lc_mpb(&g_nodes[0].n) == 400000 && lc_mpb(&g_nodes[1].n) == 400000 && phase_spread_us() < 300,
              "node 2's 150 BPM reaches the others, phase still agrees", "spread %.1f us", phase_spread_us());
    }

    /* the session re-measures every 30 s: the grid stays put */
    for (i = 0; i < 70; i++)
        sim_run(g_now + 1000000);
    check(phase_spread_us() < 300, "70 s later, through two re-measurements", "spread %.1f us", phase_spread_us());

    /* a partition: node 2 alone drops its peers after the ttl and founds a session of its own, beat continuous */
    {
        int64_t b_before, b_after = 0, t_alone = -1;
        g_nodes[2].island = 1;
        b_before = lc_beat_at(&g_nodes[2].n, host(2));
        while (g_now < 200000000 && t_alone < 0) {
            int64_t last = lc_beat_at(&g_nodes[2].n, host(2));
            sim_run(g_now + 10000);
            if (lc_peers(&g_nodes[2].n) == 0) {
                t_alone = g_now;
                b_after = lc_beat_at(&g_nodes[2].n, host(2));
                b_before = last;
            }
        }
        check(t_alone > 0 && lc_peers(&g_nodes[0].n) == 1 && memcmp(g_nodes[2].n.session, g_nodes[0].n.session, 8) != 0,
              "a partitioned node times its peers out and founds its own session", NULL);
        check(t_alone > 0 && b_after - b_before >= 0 && b_after - b_before < 30000,
              "its beat continues through the new session", "step %lld micro-beats over 10 ms",
              (long long)(b_after - b_before));
        /* healed: one session again, the older one */
        g_nodes[2].island = 0;
        sim_run(g_now + 4000000);
        check(same_session() && lc_peers(&g_nodes[2].n) == 2 && phase_spread_us() < 300,
              "the partition heals into one session", "spread %.1f us", phase_spread_us());
    }

    /* ByeBye */
    lc_enable(&g_nodes[1].n, 0, host(1));
    g_nodes[1].up = 0;
    sim_run(g_now + 200000);
    check(lc_peers(&g_nodes[0].n) == 1 && lc_peers(&g_nodes[2].n) == 1, "a disabled node says ByeBye: the others drop it at once", NULL);
}

static void test_loss(void)
{
    int64_t t = -1;
    sim_reset();
    g_loss_permille = 200;                       /* 20% of datagrams lost */
    g_jitter = 4000;
    sim_add(1000, 500000);
    sim_add(777777777, 545454);
    lc_enable(&g_nodes[0].n, 1, host(0));
    sim_run(1000000);
    lc_enable(&g_nodes[1].n, 1, host(1));
    while (g_now < 40000000 && t < 0) {
        sim_run(g_now + 10000);
        if (same_session() && lc_peers(&g_nodes[1].n) == 1)
            t = g_now - 1000000;
    }
    check(t >= 0, "joins with 20% loss and 4 ms jitter", "after %.2f s, spread %.1f us", (double)t / 1e6, phase_spread_us());
    g_jitter = 1000;
    g_loss_permille = 0;
}

static void test_startstop(void)
{
    sim_reset();
    sim_add(0, 500000);
    sim_add(31337, 500000);
    sim_add(-99999, 500000);
    lc_enable_start_stop_sync(&g_nodes[0].n, 1);
    lc_enable_start_stop_sync(&g_nodes[1].n, 1);
    lc_enable(&g_nodes[0].n, 1, host(0));
    sim_run(1000000);
    lc_enable(&g_nodes[1].n, 1, host(1));
    lc_enable(&g_nodes[2].n, 1, host(2));
    sim_run(g_now + 3000000);
    lc_changes(&g_nodes[1].n);
    lc_set_playing(&g_nodes[0].n, 1, lc_beat_at(&g_nodes[0].n, host(0)), host(0));
    sim_run(g_now + 500000);
    check(lc_playing(&g_nodes[1].n) && (lc_changes(&g_nodes[1].n) & LC_CHANGED_PLAYING) && !lc_playing(&g_nodes[2].n) &&
              g_nodes[2].n.startstop.playing,
          "start / stop: a sync peer follows, a non-sync peer relays it without following", NULL);
}

static void test_fuzz(void)
{
    struct lc_node n;
    uint8_t m[LC_MSG_MAX];
    int i;
    lc_init(&n, 0x0A000001u, 1000, cap_send, NULL, 3, 500000);
    lc_enable(&n, 1, 0);
    for (i = 0; i < 300000; i++) {
        uint32_t len = rnd32() % LC_MSG_MAX + 1, j;
        for (j = 0; j < len; j++)
            m[j] = (uint8_t)rnd32();
        if (i & 1)
            memcpy(m, i & 2 ? "_asdp_v\x01" : "_link_v\x01", len < 8 ? len : 8);
        if ((i & 7) == 1 && len > 30) {          /* a plausible entry header with a hostile size */
            m[8] = 1;
            m[10] = m[11] = 0;
            memcpy(m + 20, "tmln", 4);
        }
        lc_receive(&n, i, rnd32(), (uint16_t)rnd32(), m, len);
        lc_poll(&n, i * 10);
    }
    check(1, "300000 random and malformed datagrams: no crash or sanitizer report", NULL);
}

/* ---------------------------------------------------------------- hostile and unlucky input */
static uint32_t put(uint8_t *b, uint32_t at, uint64_t v, int bytes)
{
    while (bytes--)
        b[at++] = (uint8_t)(v >> (8 * bytes));
    return at;
}
static uint32_t entry(uint8_t *b, uint32_t at, const char *key, uint32_t size)
{
    memcpy(b + at, key, 4);
    return put(b, at + 4, size, 4);
}
/* an alive message from a peer 'id' in 'session' whose endpoint is 10.0.0.9:9 */
#define EVIL_IP 0x0A000009u
static uint32_t alive(uint8_t *b, const void *id, const void *session, int64_t mpb, int64_t beat0, int64_t time0,
                      int64_t stamp)
{
    uint32_t n = 12;
    memcpy(b, "_asdp_v\x01\x01\x05\x00\x00", 12);
    memcpy(b + n, id, 8);
    n = entry(b, n + 8, "tmln", 24);
    n = put(b, put(b, put(b, n, (uint64_t)mpb, 8), (uint64_t)beat0, 8), (uint64_t)time0, 8);
    n = entry(b, n, "sess", 8);
    memcpy(b + n, session, 8);
    n = entry(b, n + 8, "stst", 17);
    n = put(b, put(b, put(b, n, 0, 1), 0, 8), (uint64_t)stamp, 8);
    n = entry(b, n, "mep4", 6);
    return put(b, put(b, n, EVIL_IP, 4), 9, 2);
}
/* answer the last ping with ghost time gt */
static uint32_t pong_to(uint8_t *b, const void *session, int64_t gt)
{
    uint32_t n = 9;
    memcpy(b, "_link_v\x01\x02", 9);
    n = entry(b, n, "sess", 8);
    memcpy(b + n, session, 8);
    n = put(b, entry(b, n + 8, "__gt", 8), (uint64_t)gt, 8);
    memcpy(b + n, g_ping + 9, g_ping_len - 9);
    return n + g_ping_len - 9;
}

static void hostile_node(struct lc_node *n)
{
    lc_init(n, 0x0A000001u, 1000, cap_send, NULL, 3, 500000);
    lc_enable_start_stop_sync(n, 1);
    lc_enable(n, 1, 1000);
}
/* a ping from 10.0.0.9, which a peer must send before it can be in our session */
static void ping_us(struct lc_node *n, int64_t now)
{
    lc_receive(n, now, EVIL_IP, 9, (const uint8_t *)"_link_v\x01\x01", 9);
}

static void test_hostile(void)
{
    static struct lc_node n, o;
    uint8_t m[256], sess[8];
    uint32_t len;
    int64_t t, big = (int64_t)1 << 52;

    hostile_node(&n);
    ping_us(&n, 1500);
    len = alive(m, "ATTACKER", n.session, 500000, 0, 0, INT64_MAX);
    lc_receive(&n, 2000, EVIL_IP, 9, m, len);
    lc_set_playing(&n, 1, 0, 3000000);
    check(n.startstop.stamp < big && lc_playing(&n),
          "a start / stop stamp past 2^52 is dropped, as by official Link", "session stamp %lld",
          (long long)n.startstop.stamp);

    /* a measurement whose pongs never yield a data point must end */
    hostile_node(&n);
    len = alive(m, "EVILPEER", "EVILPEER", 500000, 0, 0, 0);
    g_pings = 0;
    lc_receive(&n, 2000, EVIL_IP, 9, m, len);
    {
        uint32_t answered = 0;
        for (t = 3000; t < 4000000; t += 1000) {
            lc_poll(&n, t);
            if (n.meas.active && g_pings > answered) {
                uint8_t q[128];
                answered = g_pings;
                lc_receive(&n, t, EVIL_IP, 9, q, pong_to(q, "EVILPEER", 0));
            }
        }
    }
    check(!n.meas.active && g_pings <= LC_MEAS_PONGS + 1, "pongs with ghost time 0 end the measurement",
          "%u pings", g_pings);

    /* a measurement in flight when our session's is due: lc_poll must not ask to run again at once */
    hostile_node(&n);
    len = alive(m, "SILENTPR", "SILENTPR", 500000, 0, 0, 0);
    lc_receive(&n, 2000, EVIL_IP, 9, m, len);
    n.remeasure_at = 3000;
    {
        int spins = 0;
        for (t = 4000; t < 6000000 && spins < 100;) {
            int64_t next = lc_poll(&n, t);
            if (next <= t) {
                spins++;
                t++;
            } else {
                t = next;
            }
        }
        check(spins < 10, "lc_poll keeps sleeping while a measurement holds back a re-measurement", "%d", spins);
    }

    /* a new silent session every second must not starve the re-measurement of our own */
    hostile_node(&n);
    n.remeasure_at = 5000000;
    memcpy(sess, n.session, 8);
    ping_us(&n, 1500);
    {
        int own = 0, k = 0;
        for (t = 3000; t < 40000000; t += 1000) {
            if (t % 1000000 == 3000) {
                char id[16];
                len = alive(m, "MYFRIEND", sess, 500000, 0, 0, 0);
                lc_receive(&n, t, EVIL_IP, 9, m, len);
                snprintf(id, sizeof id, "S%07d", k++);
                len = alive(m, id, id, 500000, 0, 0, 0);
                lc_receive(&n, t, EVIL_IP, 9, m, len);
            }
            lc_poll(&n, t);
            own += n.meas.active && memcmp(n.meas.session, n.session, 8) == 0;
        }
        check(own > 0, "our session is re-measured while new sessions keep appearing", "%d ms of it", own);
    }

    /* tempo steps move the beat origin as official Link: by the beats elapsed, one micro-beat at least */
    hostile_node(&n);
    {
        int i;
        int64_t b0;
        lc_set_tempo(&n, 499000, 10000000);
        b0 = n.timeline.beat0;
        for (i = 1; i <= 100; i++)
            lc_set_tempo(&n, 499000 - i, 10000000 + i * 1000);
        check(n.timeline.beat0 - b0 < LC_UBEAT, "100 tempo steps in 100 ms: the beat origin follows the beat",
              "+%lld micro-beats", (long long)(n.timeline.beat0 - b0));
    }
    check(lc_mpb_from_bpm_milli(1) > 0 && lc_mpb_from_bpm_milli(27) > 0, "tempo conversion near 0 BPM stays positive",
          "%d", lc_mpb_from_bpm_milli(1));

    /* a session with absurd beats must not be carried into the one we found after it */
    hostile_node(&n);
    ping_us(&n, 1500);
    len = alive(m, "ATTACKER", n.session, 60060, big, -big, 0);
    lc_receive(&n, 2000, EVIL_IP, 9, m, len);
    memcpy(m + 8, "\x03", 1);                          /* ByeBye */
    lc_receive(&n, 3000, EVIL_IP, 9, m, 20);
    lc_poll(&n, 100000);
    lc_init(&o, 0x0A000002u, 2000, cap_send, NULL, 5, 500000);
    lc_enable(&o, 1, 1000);
    {
        uint8_t c[LC_MSG_MAX];
        uint32_t cl = g_cap_len;
        memcpy(c, g_cap, cl);
        lc_receive(&o, 2000, 0x0A000001u, 1000, c, cl);
    }
    check(n.timeline.beat0 < big && o.peers[0].used, "after a session with absurd beats, peers accept ours",
          "beat origin %lld", (long long)n.timeline.beat0);
}

/* a phone restarting Link founds a new session each time: the table of other sessions must not fill for good */
static void test_session_table(void)
{
    int i;
    sim_reset();
    sim_add(0, 600000);                          /* the oldest session, out of range at first */
    sim_add(1111, 500000);
    sim_add(2222, 500000);
    sim_add(3333, 500000);                       /* the phone */
    g_nodes[0].island = 1;
    lc_enable(&g_nodes[0].n, 1, host(0));
    sim_run(5000000);
    lc_enable(&g_nodes[1].n, 1, host(1));
    sim_run(g_now + 1000000);
    lc_enable(&g_nodes[2].n, 1, host(2));
    sim_run(g_now + 1000000);
    for (i = 0; i < LC_MAX_SESSIONS + 2; i++) {
        lc_enable(&g_nodes[3].n, 1, host(3));
        sim_run(g_now + 2000000);
        lc_enable(&g_nodes[3].n, 0, host(3));
        sim_run(g_now + 2000000);
    }
    g_nodes[0].island = 0;
    sim_run(g_now + 5000000);
    check(memcmp(g_nodes[1].n.session, g_nodes[0].n.session, 8) == 0 &&
              memcmp(g_nodes[2].n.session, g_nodes[0].n.session, 8) == 0,
          "an older session is still found after many short-lived ones", "%u peers", lc_peers(&g_nodes[0].n));
}

/* the founder reboots and comes back with the same seed (its MAC), even at the same microsecond */
static void test_reboot(void)
{
    uint8_t first[8];
    int64_t before;
    sim_reset();
    sim_add(0, 500000);
    sim_add(555555, 500000);
    lc_enable(&g_nodes[0].n, 1, host(0));
    memcpy(first, g_nodes[0].n.id, 8);
    sim_run(1000000);
    lc_enable(&g_nodes[1].n, 1, host(1));
    sim_run(70000000);
    g_nodes[0].offset = -g_now;                  /* its clock restarts */
    lc_init(&g_nodes[0].n, 0x0A000010u, 40000, sim_send, &g_nodes[0], 0x1234u, 500000);
    lc_enable(&g_nodes[0].n, 1, host(0));
    g_nodes[0].next_poll = 0;
    check(memcmp(first, g_nodes[0].n.id, 8) == 0, "(the reboot repeats the node id)", NULL);
    before = lc_beat_at(&g_nodes[1].n, host(1));
    sim_run(g_now + 5000000);
    check(same_session() && lc_peers(&g_nodes[0].n) == 1 && phase_spread_us() < 300 &&
              llabs(lc_beat_at(&g_nodes[1].n, host(1)) - before - 10 * LC_UBEAT) < 1000,
          "a rebooted founder joins the running session, whose beat does not move", "spread %.1f us",
          phase_spread_us());
    lc_init(&g_nodes[0].n, 0x0A000010u, 40000, sim_send, &g_nodes[0], 0x1234u, 500000);
    lc_enable(&g_nodes[0].n, 1, host(0));
    check(memcmp(first, g_nodes[0].n.id, 8) != 0, "the same seed at another time gives another node id", NULL);
}

/* ---------------------------------------------------------------- MIDI clock */
static int64_t exact_pulse(const struct lc_timeline *tl, int64_t k)   /* long double reference */
{
    long double beat = (long double)k / 24.0L;
    return tl->time0 + (int64_t)((beat - tl->beat0 / 1e6L) * tl->mpb);
}

struct clockrun {
    int64_t f8_times[20000];
    int f8;
    int max_burst;
    uint8_t log[4096];
    int64_t log_t[4096];
    int logn;
};

/* run the clock as a hardware timer would: call at each deadline, a few microseconds late */
static void clock_until(struct lc_clock *c, const struct lc_timeline *tl, int64_t *now, int64_t end, struct clockrun *r,
                        int64_t *due)
{
    uint8_t out[LC_CLOCK_OUT_MAX];
    while (*now < end) {
        uint32_t n, i;
        int burst = 0;
        if (*due > *now)
            *now = *due < end ? *due + (int64_t)(rnd32() % 30u) : end;
        n = lc_clock_run(c, tl, *now, out, due);
        for (i = 0; i < n; i++) {
            if (r->logn < 4096) {
                r->log[r->logn] = out[i];
                r->log_t[r->logn++] = *now;
            }
            if (out[i] == 0xF8) {
                if (r->f8 < 20000)
                    r->f8_times[r->f8++] = *now;
                burst++;
            }
        }
        if (burst > r->max_burst)
            r->max_burst = burst;
    }
}

static int find_seq(const struct clockrun *r, const uint8_t *seq, int n, int from)
{
    int i;
    for (i = from; i + n <= r->logn; i++)
        if (memcmp(r->log + i, seq, (size_t)n) == 0)
            return i;
    return -1;
}

static void test_clock(void)
{
    static struct clockrun r;
    struct lc_clock c;
    struct lc_timeline tl = {500000, 7340000, 1000000};   /* 120 BPM, beat 7.34 at t = 1 s */
    int64_t now = 2000000, due = 0, worst = 0;
    int i, at;

    memset(&r, 0, sizeof r);
    lc_clock_init(&c, 4, LC_CLOCK_ALWAYS | LC_CLOCK_ALL_NOTES_OFF);
    clock_until(&c, &tl, &now, now + 60000000, &r, &due);
    for (i = 0; i < r.f8; i++) {
        /* each F8 at its pulse's exact time (+ the simulated timer's lateness, under 30 us) */
        int64_t k = lc_floor_div(lc_timeline_beat(&tl, r.f8_times[i]) * 24 + LC_UBEAT / 2, LC_UBEAT);   /* nearest */
        int64_t e = r.f8_times[i] - exact_pulse(&tl, k);
        if (e < 0)
            e = -e;
        if (e > worst)
            worst = e;
    }
    check(r.f8 >= 2879 && r.f8 <= 2881 && worst <= 31 && r.max_burst == 1,
          "60 s at 120 BPM: 2880 clocks, each at its pulse time", "%d clocks, worst %lld us from the exact time",
          r.f8, (long long)worst);

    /* Start lands on a bar line: SPP for that beat, then Start, then that bar's clock */
    lc_clock_start(&c);
    at = r.logn;
    clock_until(&c, &tl, &now, now + 3000000, &r, &due);
    {
        uint8_t fa[] = {0xFA, 0xF8};
        int s = find_seq(&r, fa, 2, at);
        int64_t beat = s >= 3 ? lc_timeline_beat(&tl, r.log_t[s]) : 0;
        int64_t k = lc_floor_div(beat * 24 + LC_UBEAT / 2, LC_UBEAT);   /* the pulse this clock stands for */
        unsigned spp = s >= 3 ? (unsigned)(r.log[s - 2] | r.log[s - 1] << 7) : 0;
        check(s >= 3 && r.log[s - 3] == 0xF2 && k % 96 == 0 && spp == (unsigned)lc_phase(k / 6, 16384),
              "Start goes out on a bar line, after SPP for that beat", "pulse %lld, SPP %u", (long long)k, spp);
    }

    /* tempo change (as a peer's: the beat at the change kept): clocks continue without a gap or a burst */
    {
        struct lc_timeline nt;
        int64_t b = lc_timeline_beat(&tl, now), gap = 0;
        int f0 = r.f8;
        nt.mpb = 400000;
        nt.beat0 = b;
        nt.time0 = now;
        tl = nt;
        clock_until(&c, &tl, &now, now + 2000000, &r, &due);
        for (i = f0; i < r.f8; i++)
            if (r.f8_times[i] - r.f8_times[i - 1] > gap)
                gap = r.f8_times[i] - r.f8_times[i - 1];
        check(gap <= 500000 / 24 + 40 && r.max_burst == 1, "150 BPM mid-run: no gap or burst", "longest interval %lld us",
              (long long)gap);
    }

    /* the grid jumps back 2 beats (a peer forced a beat): the clock keeps going and realigns with SPP + Continue */
    {
        int64_t gap = 0;
        int f0 = r.f8, j0 = (int)c.jumps;
        uint8_t fb[] = {0xFB, 0xF8};
        at = r.logn;
        tl.beat0 -= 2 * LC_UBEAT;                 /* every time now maps to a beat 2 lower */
        clock_until(&c, &tl, &now, now + 3000000, &r, &due);
        for (i = f0 + 1; i < r.f8; i++)
            if (r.f8_times[i] - r.f8_times[i - 1] > gap)
                gap = r.f8_times[i] - r.f8_times[i - 1];
        check(gap <= 400000 / 24 * 2 + 40 && (int)c.jumps == j0 + 1 && find_seq(&r, fb, 2, at) >= 3 &&
                  r.log[find_seq(&r, fb, 2, at) - 3] == 0xF2,
              "a jump back 2 beats: no stall, SPP + Continue at the next bar", "longest interval %lld us", (long long)gap);
    }

    /* the grid jumps forward 5.5 beats: no burst, realign */
    {
        uint8_t fb[] = {0xFB, 0xF8};
        int burst0 = r.max_burst;
        at = r.logn;
        tl.time0 -= 5 * 400000 + 200000;          /* 2.2 s earlier at 150 BPM: every beat 5.5 later */
        clock_until(&c, &tl, &now, now + 3000000, &r, &due);
        check(r.max_burst <= LC_CLOCK_MAX_CATCHUP && burst0 == 1 && find_seq(&r, fb, 2, at) >= 0,
              "a jump forward 5.5 beats: at most two clocks at once, SPP + Continue at the next bar", "burst %d", r.max_burst);
    }

    /* a 3 ms correction back (a re-measurement): no repeated clock, no jump */
    {
        int j0 = (int)c.jumps, f0;
        int64_t shortest = 1000000;
        clock_until(&c, &tl, &now, now + 100000, &r, &due);
        f0 = r.f8;
        tl.time0 += 3000;
        clock_until(&c, &tl, &now, now + 1000000, &r, &due);
        for (i = f0 + 1; i < r.f8; i++)
            if (r.f8_times[i] - r.f8_times[i - 1] < shortest)
                shortest = r.f8_times[i] - r.f8_times[i - 1];
        check((int)c.jumps == j0 && shortest > 400000 / 24 - 100, "a 3 ms correction moves the next clock, nothing else",
              "shortest interval %lld us", (long long)shortest);
    }

    /* a stall of 100 ms (the CPU was busy): two clocks, then on time again */
    {
        uint8_t out[LC_CLOCK_OUT_MAX];
        int f8 = 0;
        uint32_t n, k;
        now = due + 100000;
        n = lc_clock_run(&c, &tl, now, out, &due);
        for (k = 0; k < n; k++)
            f8 += out[k] == 0xF8;
        check(f8 <= LC_CLOCK_MAX_CATCHUP && due > now && due - now <= 400000 / 24 + 1, "a 100 ms stall: no burst, next clock on the grid",
              "%d clocks at once", f8);
    }

    /* Stop: FC and All Notes Off on 16 channels */
    {
        uint8_t out[LC_CLOCK_OUT_MAX];
        uint32_t n;
        int ok = 1;
        lc_clock_stop(&c);
        n = lc_clock_run(&c, &tl, now, out, &due);
        ok = n >= 49 && out[0] == 0xFC;
        for (i = 0; ok && i < 16; i++)
            ok = out[1 + 3 * i] == (0xB0 | i) && out[2 + 3 * i] == 123 && out[3 + 3 * i] == 0;
        check(ok && !c.running, "Stop sends FC and CC 123 on all 16 channels", NULL);
    }

    /* without LC_CLOCK_ALWAYS: silent until Start */
    {
        struct lc_clock q;
        uint8_t out[LC_CLOCK_OUT_MAX];
        int64_t t = 5000000, d = 0;
        uint32_t total = 0;
        lc_clock_init(&q, 4, 0);
        for (i = 0; i < 200; i++) {
            total += lc_clock_run(&q, &tl, t, out, &d);
            t = d;
        }
        check(total == 0, "without LC_CLOCK_ALWAYS the clock is silent until Start", NULL);
    }
}

int main(void)
{
    test_wire();
    test_math();
    test_join();
    test_loss();
    test_startstop();
    test_fuzz();
    test_hostile();
    test_session_table();
    test_reboot();
    test_clock();
    printf("sizeof(struct lc_node) = %u B, sizeof(struct lc_clock) = %u B\n", (unsigned)sizeof(struct lc_node),
           (unsigned)sizeof(struct lc_clock));
    printf("LINK-C WITNESS: %s (%d/%d)\n", g_fail ? "FAIL" : "PASS", g_pass, g_pass + g_fail);
    return g_fail ? 1 : 0;
}
