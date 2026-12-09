/*
 * Finding the robot without knowing its IP.
 *
 * The old flow required a hard-coded address and both modes broke it:
 *
 *   AP mode  — the robot answers at .1 of the network it hands out
 *              (192.168.2.1, VERIFIED, NOTES/14 §1.12; the SDK itself
 *              hardcodes it, config.py:157 ROBOT_DEFAULT_WIFI_ADDR).
 *   STA mode — the robot joins the home LAN and the router's lease moves,
 *              so any preset goes stale.  The official app uses its own
 *              LAN broadcast (app-side protocol, dji_robomaster_re
 *              NOTES/21); we do not speak that yet, so we use the two
 *              probes VERIFIED alive on stock firmware:
 *
 *   1. SN advertisement: the robot broadcasts its serial as a plain
 *      string ("159CG9B00504BN\0") to UDP 40927 at ~2 Hz, unprompted,
 *      even on a cold boot with no app ever connected (NOTES/14 §1.12,
 *      NOTES/16 §16.2).  Bind 40927, and recvfrom's *source address* is
 *      the robot — no matching, no guessing.
 *   2. Manage-request sweep: one sw_v2 manage request per address in the
 *      /24 on UDP 10607; whoever answers is a robot this client can
 *      session with.  This is dji_robomaster_re tools/find_robot.py's
 *      `udp` mode, the strongest probe there is, and it doubles as a
 *      broadcast shot to 255.255.255.255.
 *
 * Order: listen on 40927 first (one socket, ~1 s, works in both modes),
 * sweep 10607 as the fallback, then poke the two AP addresses by name in
 * case our own address could not be read.
 */
#ifndef RM3DS_DISCOVERY_H
#define RM3DS_DISCOVERY_H

#include <stdint.h>

#define DISC_SN_PORT     40927 /* robot broadcasts its SN here, ~2 Hz */
#define DISC_SWV2_PORT   10607 /* the app's door; manage answers from here */

/* A discovered robot. */
typedef struct {
    uint32_t ip;        /* host order */
    char     sn[24];    /* empty unless the 40927 advertisement confirmed it */
    int      by_sn;     /* found via the SN advertisement */
} disc_result_t;

/* ---- pure logic, host unit tested (tests/test_discovery.c) ---- */

/* Pull an SN out of a 40927 payload (plain string, NUL padded).  Returns 1
 * when something SN-shaped was there. */
int disc_parse_sn(const uint8_t *udp, int len, char *sn, int snlen);

/* DJI board serial shape: 12..16 printable chars, at least 3 digits up front
 * ("159CG9B00504BN").  Loose on purpose — firmware varies. */
int disc_sn_looks_dji(const char *sn);

/* Network base (host order) of the /24 `our_ip` sits in. */
uint32_t disc_subnet_of(uint32_t our_ip);

/* ---- soc side (3DS only; rm3ds_net_init must have succeeded) ---- */

/* Our own 3DS address, host order; 0 when it cannot be read. */
uint32_t disc_our_ip(void);

/*
 * One full discovery run.  Blocking, ~3 s worst case: listens DISC_SN_WAIT_MS
 * on 40927, then sweeps the /24 (and a 255.255.255.255 shot) with manage
 * requests, then tries the two AP addresses directly.  Fills `out` on any
 * hit and returns 1; returns 0 when nothing answered.
 */
int disc_find(disc_result_t *out);

#endif
