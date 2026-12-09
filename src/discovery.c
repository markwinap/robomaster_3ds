/*
 * Robot discovery — see discovery.h for why these two probes and this order.
 *
 * The pure half (SN shape, subnet math) compiles and runs on the host so
 * tests/test_discovery.c can pin it; the soc half is __3DS__-only.
 */
#include <string.h>
#include <stdio.h>
#include <ctype.h>

#include "discovery.h"
#include "swv2.h"

#ifdef __3DS__
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <3ds.h>
#endif

/* ------------------------------------------------------------ pure ------ */

int disc_sn_looks_dji(const char *sn)
{
    int n = 0, digits = 0, letters = 0;

    if (!sn)
        return 0;
    while (sn[n]) {
        if (!isalnum((unsigned char)sn[n]))
            return 0;
        if (isdigit((unsigned char)sn[n]))
            digits++;
        else
            letters++;
        n++;
    }
    /* "159CG9B00504BN": 14 chars, mixed.  Accept 12..16 so a firmware that
     * pads or trims still matches, but require both classes — a LAN printer
     * named "DESKJET9" must not read as a robot. */
    return n >= 12 && n <= 16 && digits >= 3 && letters >= 2;
}

int disc_parse_sn(const uint8_t *udp, int len, char *sn, int snlen)
{
    int i = 0, n = 0;
    char tmp[24];

    if (!udp || !sn || snlen <= 0 || len <= 0)
        return 0;
    /* The advertisement is the SN as a plain string, NUL padded — no header,
     * no length (NOTES/14 §1.12).  Read up to the first non-printable. */
    while (i < len && n < (int)sizeof tmp - 1) {
        char c = (char)udp[i];
        if (c == '\0' || !isprint((unsigned char)c))
            break;
        tmp[n++] = c;
        i++;
    }
    tmp[n] = '\0';
    if (!disc_sn_looks_dji(tmp))
        return 0;
    snprintf(sn, snlen, "%s", tmp);
    return 1;
}

uint32_t disc_subnet_of(uint32_t our_ip)
{
    return our_ip & 0xFFFFFF00u;
}

/* The firmware's `encode` (NOTES/21 §21.1, dump out/dji_network_re/encode.txt):
 * key = 7; buf[i] ^= key; key = ~((key + 7) ^ 0x4d).  Self-inverse, and the
 * app's SimpleDecrypt is the same stream (key init 7, b = (b+7) ^ 0xB2 —
 * ~x = x ^ 0xff and 0x4d ^ 0xff = 0xb2), so one routine serves both sides. */
static void disc_xor_stream(uint8_t *buf, int len)
{
    int i;
    unsigned key = 7;

    for (i = 0; i < len; i++) {
        buf[i] ^= (uint8_t)key;
        key = ~((key + 7) ^ 0x4du) & 0xffu;
    }
}

int disc_rbi_decode(const uint8_t *udp, int len, uint32_t *ip, uint8_t mac[6],
                    int *is_pairing, uint64_t *appid)
{
    uint8_t p[24];

    if (!udp || !len || len < 24 || !ip || !mac || !is_pairing || !appid)
        return 0;
    memcpy(p, udp, 24);
    disc_xor_stream(p, 24);
    /* magic_1/magic_2 — the app checks the decimal literals 90/91, i.e. the
     * same two bytes (DJIConnectionController.cs DJIRobotBroadcastMessage). */
    if (p[0] != 0x5a || p[1] != 0x5b)
        return 0;
    /* offset 2 is a packed uint32 bitfield: bit0 isPairing, bit1 isConnected */
    *is_pairing = p[2] & 1;
    *ip = ((uint32_t)p[6] << 24) | ((uint32_t)p[7] << 16) |
          ((uint32_t)p[8] << 8) | (uint32_t)p[9];
    memcpy(mac, p + 10, 6);
    *appid = 0;
    {
        int i;
        for (i = 7; i >= 0; i--)
            *appid = (*appid << 8) | p[16 + i];
    }
    return 1;
}

int disc_build_pair_reply(uint64_t appid, uint8_t buf[17])
{
    int i;

    memset(buf, 0, 17);
    for (i = 0; i < 8; i++)
        buf[i] = (uint8_t)(appid >> (8 * i)); /* little-endian, as BitConverter */
    return 17;
}

/* ------------------------------------------------------------- soc ------ */
#ifdef __3DS__

/* How long each stage gets.  The SN advertisement is ~2 Hz, so 2.5 s covers
 * a missed beat and a slow association; the sweep waits one round of replies.
 * The RBI rides the same 2 Hz timer (NOTES/21 §21.2), so it gets the same
 * window. */
#define SN_LISTEN_MS  2500
#define RBI_LISTEN_MS 2500
#define SWEEP_WAIT_MS 1200
#define PROBE_WAIT_MS 700

/* The AP addresses the robot can answer from, in host order: 192.168.2.1 is
 * what dji_network itself puts on wlan0 in AP mode (VERIFIED: the binary's
 * strings carry `busybox ifconfig wlan0 192.168.2.1 up`) and the SDK's
 * hardcoded default (config.py:157).  192.168.239.1 is the address the RE
 * README once claimed for the AP — no binary or script in the firmware
 * backup contains it, and NOTES/08 measured it unreachable — kept as cheap
 * insurance against a different firmware. */
static const uint32_t AP_FALLBACK[] = {
    0xC0A80201u, /* 192.168.2.1   */
    0xC0A8EF01u, /* 192.168.239.1 */
};

uint32_t disc_our_ip(void)
{
    struct in_addr ip, mask, bcast;

    /* The soc service's own answer — getServerIP() is gone from libctru.
     * The netmask is available but the sweep deliberately stays /24: both
     * robot networks are /24 (AP hands out 192.168.2.x, NOTES/14 §1.12),
     * and a wider sweep would mean thousands of probes on this soc. */
    if (SOCU_GetIPInfo(&ip, &mask, &bcast) < 0)
        return 0;
    return ntohl(ip.s_addr);
}

/* Wait `ms` for one readable datagram.  1 = readable. */
static int wait_readable(int sock, u64 ms)
{
    fd_set rfds;
    struct timeval tv;

    FD_ZERO(&rfds);
    FD_SET(sock, &rfds);
    tv.tv_sec = (time_t)(ms / 1000);
    tv.tv_usec = (suseconds_t)((ms % 1000) * 1000);
    return select(sock + 1, &rfds, NULL, NULL, &tv) > 0;
}

/* Stage 1: the robot's own advertisement.  Whoever broadcasts an SN on 40927
 * IS the robot, and the datagram's source address is its current IP — this
 * single stage covers AP mode and STA mode with a DHCP lease we never saw. */
static int listen_sn(disc_result_t *out)
{
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    int yes = 1;
    struct sockaddr_in me;
    u64 deadline;

    if (sock < 0)
        return 0;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    memset(&me, 0, sizeof me);
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    me.sin_port = htons(DISC_SN_PORT);
    if (bind(sock, (struct sockaddr *)&me, sizeof me) < 0) {
        close(sock);
        return 0;
    }

    deadline = osGetTime() + SN_LISTEN_MS;
    while (osGetTime() < deadline) {
        uint8_t buf[64];
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        u64 left = deadline - osGetTime();
        int n;

        if (!wait_readable(sock, left))
            break;
        n = recvfrom(sock, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
        if (n <= 0)
            continue;
        if (disc_parse_sn(buf, n, out->sn, sizeof out->sn)) {
            out->ip = ntohl(from.sin_addr.s_addr);
            out->by_sn = 1;
            close(sock);
            return 1;
        }
    }
    close(sock);
    return 0;
}

/* Stage 1b: the app's own beacon.  Same 2 Hz timer as the SN advertisement
 * (NOTES/21 §21.2), but the payload is richer: the robot's IP comes from the
 * decoded RBI itself, plus MAC, pairing flag and the paired app's id.  While
 * the robot is `isPairing` it listens on 56789 for a pairing reply; if we
 * have an appid configured (disc_set_appid) we answer the way the official
 * app does — LE appid in a 17-byte datagram (NOTES/21 §21.1). */
static uint64_t disc_my_appid;

void disc_set_appid(uint64_t appid)
{
    disc_my_appid = appid;
}

static int listen_rbi(disc_result_t *out)
{
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    int yes = 1;
    struct sockaddr_in me;
    u64 deadline;

    if (sock < 0)
        return 0;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof yes);
    memset(&me, 0, sizeof me);
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    me.sin_port = htons(DISC_RBI_PORT);
    if (bind(sock, (struct sockaddr *)&me, sizeof me) < 0) {
        close(sock);
        return 0;
    }

    deadline = osGetTime() + RBI_LISTEN_MS;
    while (osGetTime() < deadline) {
        uint8_t buf[64];
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        u64 left = deadline - osGetTime();
        uint32_t ip = 0;
        uint8_t mac[6];
        uint64_t appid = 0;
        int pairing = 0;
        int n;

        if (!wait_readable(sock, left))
            break;
        n = recvfrom(sock, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
        if (n <= 0)
            continue;
        if (!disc_rbi_decode(buf, n, &ip, mac, &pairing, &appid))
            continue;
        out->ip = ip;
        out->by_rbi = 1;
        out->is_pairing = (uint8_t)pairing;
        memcpy(out->mac, mac, sizeof out->mac);
        out->appid = appid;
        if (pairing && disc_my_appid) {
            uint8_t reply[17];
            int rlen = disc_build_pair_reply(disc_my_appid, reply);
            /* Reply where the beacon came from — that is the robot's
             * 56789 socket (NOTES/21 §21.1: "the robot recv()s on the
             * socket it bound to 56789"). */
            struct sockaddr_in to = from;
            to.sin_port = htons(DISC_PAIR_PORT);
            sendto(sock, reply, (size_t)rlen, 0, (struct sockaddr *)&to, sizeof to);
        }
        close(sock);
        return 1;
    }
    close(sock);
    return 0;
}

/* One manage request to `ip`; 1 if 10607 answers from it.  The manage request
 * is the only packet that makes the robot allocate peer state (NOTES/14
 * §1.4), so an answer is proof the sw_v2 door is open — stronger than any
 * advertisement.  The peer state it leaves behind is replaced by the real
 * session's manage from 10608; find_robot.py has always left the same mark. */
static int probe_manage(int sock, uint32_t ip, const uint8_t *pkt, int pktlen)
{
    struct sockaddr_in to;
    uint8_t buf[2048];
    struct sockaddr_in from;
    socklen_t fl;
    int n;

    memset(&to, 0, sizeof to);
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = htonl(ip);
    to.sin_port = htons(DISC_SWV2_PORT);
    if (sendto(sock, pkt, pktlen, 0, (struct sockaddr *)&to, sizeof to) < 0)
        return 0;
    if (!wait_readable(sock, PROBE_WAIT_MS))
        return 0;
    fl = sizeof from;
    n = recvfrom(sock, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
    if (n <= 0)
        return 0;
    return ntohs(from.sin_port) == DISC_SWV2_PORT;
}

/* Stage 2: sweep.  One broadcast shot first — the robot's listener is bound
 * to 0.0.0.0 and a WiFi broadcast reaches every host — then the whole /24 as
 * unicast, which is the VERIFIED path (find_robot.py's udp mode). */
static int sweep_manage(uint32_t subnet, uint32_t ours, disc_result_t *out)
{
    uint8_t pkt[128];
    int pktlen = swv2_build_manage(0x441d, swv2_seq_field(1, 0), pkt, sizeof pkt);
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    int yes = 1;
    struct sockaddr_in bcast;
    uint8_t buf[2048];
    u64 deadline;

    if (pktlen <= 0 || sock < 0) {
        if (sock >= 0)
            close(sock);
        return 0;
    }
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof yes);

    memset(&bcast, 0, sizeof bcast);
    bcast.sin_family = AF_INET;
    bcast.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    bcast.sin_port = htons(DISC_SWV2_PORT);
    sendto(sock, pkt, pktlen, 0, (struct sockaddr *)&bcast, sizeof bcast);

    if (subnet) {
        int i;
        for (i = 1; i < 255; i++) {
            uint32_t ip = subnet | (uint32_t)i;
            struct sockaddr_in to;
            if (ip == ours)
                continue;
            memset(&to, 0, sizeof to);
            to.sin_family = AF_INET;
            to.sin_addr.s_addr = htonl(ip);
            to.sin_port = htons(DISC_SWV2_PORT);
            sendto(sock, pkt, pktlen, 0, (struct sockaddr *)&to, sizeof to);
        }
    }

    deadline = osGetTime() + SWEEP_WAIT_MS;
    while (osGetTime() < deadline) {
        struct sockaddr_in from;
        socklen_t fl = sizeof from;
        u64 left = deadline - osGetTime();
        int n;

        if (!wait_readable(sock, left))
            break;
        n = recvfrom(sock, buf, sizeof buf, 0, (struct sockaddr *)&from, &fl);
        if (n <= 0)
            continue;
        if (ntohs(from.sin_port) != DISC_SWV2_PORT)
            continue;
        out->ip = ntohl(from.sin_addr.s_addr);
        out->by_sn = 0;
        close(sock);
        return 1;
    }
    close(sock);
    return 0;
}

int disc_find(disc_result_t *out)
{
    if (!out)
        return 0;
    memset(out, 0, sizeof *out);

    if (listen_sn(out))
        return 1;

    if (listen_rbi(out))
        return 1;

    {
        uint32_t ours = disc_our_ip();
        uint32_t subnet = ours ? disc_subnet_of(ours) : 0;
        if (sweep_manage(subnet, ours, out))
            return 1;
    }

    /* Nothing on our own network — poke the AP addresses directly.  If the
     * 3DS sits on some unrelated network these fail fast (no route or no
     * answer), and if the address read failed but the route exists, this is
     * exactly the AP-mode answer. */
    {
        uint8_t pkt[128];
        int pktlen = swv2_build_manage(0x441d, swv2_seq_field(1, 0), pkt, sizeof pkt);
        int sock = socket(AF_INET, SOCK_DGRAM, 0);
        size_t k;

        if (pktlen > 0 && sock >= 0) {
            for (k = 0; k < sizeof AP_FALLBACK / sizeof AP_FALLBACK[0]; k++) {
                if (probe_manage(sock, AP_FALLBACK[k], pkt, pktlen)) {
                    out->ip = AP_FALLBACK[k];
                    out->by_sn = 0;
                    close(sock);
                    return 1;
                }
            }
            close(sock);
        }
    }
    return 0;
}

#endif /* __3DS__ */
