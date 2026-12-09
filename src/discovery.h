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
 * Between the two sits the app's own discovery beacon (added 2026-12-09):
 *
 *   3. RBI advertisement: in STA mode with `broadcast_session` on, the robot
 *      also broadcasts a 24-byte `RobotBoardcastInfo` to UDP 45678 at the
 *      same ~2 Hz (NOTES/21 §21.1, firmware `pack_rbi`).  XOR-deobfuscated
 *      with the same self-inverse keystream the app uses
 *      (`DJICommonAlgorithm.SimpleDecrypt`, NOTES/21 §21.7), it carries the
 *      robot's IP, MAC, pairing flag and the paired app's 64-bit id — the
 *      robot's IP straight from the payload, no source-address guessing.
 *      While the robot is `isPairing` it also listens on UDP 56789 for the
 *      app's pairing reply; `disc_build_pair_reply` builds that datagram
 *      (17 bytes: appid LE at offset 0, the firmware `recv`s 0x11).
 *
 * Order: listen on 40927 first (one socket, ~1 s, works in both modes),
 * then the 45678 RBI (richer: IP + MAC + pairing state), sweep 10607 as the
 * fallback, then poke the two AP addresses by name in case our own address
 * could not be read.
 */
#ifndef RM3DS_DISCOVERY_H
#define RM3DS_DISCOVERY_H

#include <stdint.h>

#define DISC_SN_PORT     40927 /* robot broadcasts its SN here, ~2 Hz */
#define DISC_RBI_PORT    45678 /* robot's RobotBoardcastInfo, ~2 Hz (session_rport) */
#define DISC_PAIR_PORT   56789 /* robot's pairing-reply socket while isPairing */
#define DISC_SWV2_PORT   10607 /* the app's door; manage answers from here */

/* A discovered robot. */
typedef struct {
    uint32_t ip;        /* host order */
    char     sn[24];    /* empty unless the 40927 advertisement confirmed it */
    int      by_sn;     /* found via the SN advertisement */
    int      by_rbi;    /* found via the 45678 RobotBoardcastInfo */
    uint8_t  is_pairing;/* from the RBI bitfield; only meaningful if by_rbi */
    uint8_t  mac[6];    /* from the RBI; zero unless by_rbi */
    uint64_t appid;     /* paired app's id from the RBI; 0 unless by_rbi */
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

/* Decode a 24-byte RobotBoardcastInfo (NOTES/21 §21.1).  The datagram is
 * XOR-deobfuscated in place-safe fashion (the stream is self-inverse, so one
 * pass both encodes and decodes) and must then start with 5a 5b.  Fills
 * `ip` (host order), `mac`, `is_pairing` and the paired app's `appid`
 * (little-endian u64).  Returns 1 on a valid RBI, 0 otherwise. */
int disc_rbi_decode(const uint8_t *udp, int len, uint32_t *ip, uint8_t mac[6],
                    int *is_pairing, uint64_t *appid);

/* Build the pairing reply the official app sends to the robot's UDP 56789
 * socket while the robot is `isPairing`: the firmware `recv`s 0x11 = 17
 * bytes; the app's own datagram is the 8-byte LE appid (the rest of the
 * buffer stays zero).  Writes 17 bytes, always returns 17. */
int disc_build_pair_reply(uint64_t appid, uint8_t buf[17]);

/* ---- soc side (3DS only; rm3ds_net_init must have succeeded) ---- */

/* Our own 3DS address, host order; 0 when it cannot be read. */
uint32_t disc_our_ip(void);

/*
 * One full discovery run.  Blocking, worst case ≈ 40927 listen + 45678 RBI
 * listen + /24 sweep + the two AP pokes.  Fills `out` on any hit and returns
 * 1; returns 0 when nothing answered.
 */
int disc_find(disc_result_t *out);

/*
 * Our own 64-bit app id for the pairing reply (NOTES/21 §21.1).  The official
 * app generates one per install and the robot remembers the paired app's id;
 * a 3DS that has never paired has none, so the default 0 means "never send a
 * pairing reply".  Set it after a successful pairing exchange if one is ever
 * stored.
 */
void disc_set_appid(uint64_t appid);

#endif
