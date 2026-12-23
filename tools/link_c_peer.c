/* A Linux driver for link-c (components/link-c), the portable C Link library, for the QEMU mesh witness and
 * tools/link-c-witness.sh: it gives the library the two UDP sockets it asks for (the multicast one on
 * 224.76.78.75:20808, the unicast one every datagram is sent from), CLOCK_MONOTONIC in microseconds, and calls
 * lc_poll every millisecond or two, as a device's main loop would.
 *
 * Usage: link_c_peer <our IPv4 address> [quantum]
 * Line protocol on stdin, one reply line on stdout per command (as tools/link_host_peer.cpp):
 *   b          -> "beat <session beat at now> peers <n> bpm <tempo>"
 *   t <bpm>    -> commits that tempo, replies "tempo <bpm>"
 *   q          -> sends ByeBye and exits
 * The beat is the session timeline's (lc_beat_at), whose phase modulo the quantum is what official Link's
 * beatAtTime(t, quantum) gives. A desktop test tool: it uses floating point for its own printing, the library
 * does not. */
#define _GNU_SOURCE
#include "link_c.h"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static int64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static int send_fn(void *ctx, uint32_t ip, uint16_t port, const uint8_t *p, uint32_t n)
{
    struct sockaddr_in to;
    memset(&to, 0, sizeof to);
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = htonl(ip);
    to.sin_port = htons(port);
    return sendto(*(int *)ctx, p, n, 0, (struct sockaddr *)&to, sizeof to) == (ssize_t)n ? 0 : -1;
}

static void drain(struct lc_node *k, int fd)
{
    uint8_t buf[LC_MSG_MAX + 1];
    for (;;) {
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        ssize_t n = recvfrom(fd, buf, sizeof buf, MSG_DONTWAIT, (struct sockaddr *)&from, &fl);
        if (n < 0)
            return;
        lc_receive(k, now_us(), ntohl(from.sin_addr.s_addr), ntohs(from.sin_port), buf, (uint32_t)n);
    }
}

int main(int argc, char **argv)
{
    static struct lc_node node;
    struct in_addr self;
    struct sockaddr_in a;
    socklen_t al = sizeof a;
    struct ip_mreq mr;
    int one = 1, uni, mc;
    double quantum = argc > 2 ? atof(argv[2]) : 4.0;
    uint16_t port;
    char line[128];
    size_t have = 0;

    if (argc < 2 || inet_pton(AF_INET, argv[1], &self) != 1) {
        fprintf(stderr, "usage: %s <our IPv4 address> [quantum]\n", argv[0]);
        return 2;
    }
    uni = socket(AF_INET, SOCK_DGRAM, 0);
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr = self;
    if (bind(uni, (struct sockaddr *)&a, sizeof a) || getsockname(uni, (struct sockaddr *)&a, &al)) {
        perror("unicast socket");
        return 1;
    }
    setsockopt(uni, IPPROTO_IP, IP_MULTICAST_IF, &self, sizeof self);
    setsockopt(uni, IPPROTO_IP, IP_MULTICAST_LOOP, &one, sizeof one);

    mc = socket(AF_INET, SOCK_DGRAM, 0);
    setsockopt(mc, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    setsockopt(mc, SOL_SOCKET, SO_REUSEPORT, &one, sizeof one);
    {
        struct sockaddr_in m;
        memset(&m, 0, sizeof m);
        m.sin_family = AF_INET;
        m.sin_addr.s_addr = htonl(INADDR_ANY);
        m.sin_port = htons(LC_MCAST_PORT);
        mr.imr_multiaddr.s_addr = htonl(LC_MCAST_IP);
        mr.imr_interface = self;
        if (bind(mc, (struct sockaddr *)&m, sizeof m) ||
            setsockopt(mc, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mr, sizeof mr)) {
            perror("multicast socket");
            return 1;
        }
    }

    port = ntohs(a.sin_port);
    lc_init(&node, ntohl(self.s_addr), port, send_fn, &uni, (uint32_t)now_us() ^ (uint32_t)getpid() << 16, 500000);
    lc_enable(&node, 1, now_us());
    printf("ready quantum %.1f link-c on %s:%u\n", quantum, argv[1], (unsigned)port);
    fflush(stdout);

    for (;;) {
        struct pollfd pf[3] = {{0, POLLIN, 0}, {uni, POLLIN, 0}, {mc, POLLIN, 0}};
        int64_t t;
        if (poll(pf, 3, 1) < 0 && errno != EINTR)
            return 1;
        if (pf[1].revents & POLLIN)
            drain(&node, uni);
        if (pf[2].revents & POLLIN)
            drain(&node, mc);
        lc_poll(&node, now_us());
        if (!(pf[0].revents & (POLLIN | POLLHUP)))
            continue;
        {
            ssize_t n = read(0, line + have, sizeof line - 1 - have);
            char *nl;
            if (n <= 0)
                break;
            have += (size_t)n;
            line[have] = 0;
            while ((nl = strchr(line, '\n')) != NULL) {
                *nl = 0;
                t = now_us();
                if (strcmp(line, "b") == 0) {
                    printf("beat %.5f peers %u bpm %.3f\n", (double)lc_beat_at(&node, t) / LC_UBEAT,
                           lc_peers(&node), 60e6 / lc_mpb(&node));
                } else if (strncmp(line, "t ", 2) == 0) {
                    double bpm = atof(line + 2);
                    lc_set_tempo(&node, (int32_t)(60e6 / bpm), t);
                    printf("tempo %.3f\n", bpm);
                } else if (strcmp(line, "q") == 0) {
                    lc_enable(&node, 0, t);
                    return 0;
                }
                fflush(stdout);
                have -= (size_t)(nl + 1 - line);
                memmove(line, nl + 1, have + 1);
            }
        }
    }
    lc_enable(&node, 0, now_us());
    return 0;
}
