/*
 * Host tests for the pure half of discovery: the SN advertisement parse is
 * the one thing that decides which address the console dials, and it runs on
 * payloads copied from the hardware-verified capture (NOTES/14 §1.12:
 * "159CG9B00504BN\0" on UDP 40927).
 */
#include <stdio.h>
#include <string.h>

#include "discovery.h"
#include "input.h"

static int fails;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
            fails++;                                                       \
        }                                                                  \
    } while (0)

/* ------------------------------------------------------------ SN shape -- */

static void test_sn_shape(void)
{
    CHECK(disc_sn_looks_dji("159CG9B00504BN"));          /* the real board */
    CHECK(disc_sn_looks_dji("159CG9B00504BX"));          /* sibling unit  */
    CHECK(!disc_sn_looks_dji(""));
    CHECK(!disc_sn_looks_dji("DESKJET9"));               /* printer, too short */
    CHECK(!disc_sn_looks_dji("1234567890123"));          /* no letters */
    CHECK(!disc_sn_looks_dji("abcdefghijkl"));           /* no digits */
    CHECK(!disc_sn_looks_dji("159CG9B00504BNEXTRA"));    /* too long */
    CHECK(!disc_sn_looks_dji("159CG9B00504B-"));         /* punctuation */
}

static void test_parse_sn(void)
{
    char sn[24];
    const uint8_t real[] = "159CG9B00504BN";            /* NUL padded on air */
    uint8_t padded[16];
    const uint8_t junk[] = { 0x55, 0x10, 0x00, 0x01, 'a', 'b' };
    const uint8_t http[] = "HTTP/1.1 404 Not Found";

    memset(sn, 0, sizeof sn);
    CHECK(disc_parse_sn(real, (int)sizeof real - 1, sn, sizeof sn));
    CHECK(strcmp(sn, "159CG9B00504BN") == 0);

    memset(padded, 0, sizeof padded);
    memcpy(padded, real, 14);
    CHECK(disc_parse_sn(padded, sizeof padded, sn, sizeof sn));
    CHECK(strcmp(sn, "159CG9B00504BN") == 0);

    CHECK(!disc_parse_sn(junk, sizeof junk, sn, sizeof sn));
    CHECK(!disc_parse_sn(http, sizeof http - 1, sn, sizeof sn));
    CHECK(!disc_parse_sn(NULL, 10, sn, sizeof sn));
    CHECK(!disc_parse_sn(real, 0, sn, sizeof sn));
}

/* ------------------------------------------------------------- subnet --- */

static void test_subnet(void)
{
    /* 192.168.1.172 -> 192.168.1.0 */
    CHECK(disc_subnet_of(0xC0A801ACu) == 0xC0A80100u);
    /* 192.168.2.21 -> 192.168.2.0 (the AP net) */
    CHECK(disc_subnet_of(0xC0A80215u) == 0xC0A80200u);
    CHECK(disc_subnet_of(0x0A000001u) == 0x0A000000u);
}

/* Golden vector: the keystream itself is pinned against dji_robomaster_re
 * NOTES/21 §21.1 (enc(zeros) == 07 bc 71 ca 63 d8 6d c6 7f 34 89 22 9b 10
 * a5 1e 97 2c 81 3a f3 48 fd b6 — re-verified 2026-12-09), and the RBI here
 * is that stream applied to a layout-exact 24-byte packet:
 *   5a 5b | 03 00 00 00 (bitfield: isPairing=1) | c0 a8 01 32 (ip, network
 *   order in the payload) | aa..ff (mac) | 31..38 (LE appid 0x3837363534333231). */
static void test_rbi_decode(void)
{
    static const uint8_t wire[] = {
        0x5d, 0xe7, 0x72, 0xca, 0x63, 0xd8, 0xad, 0x6e,
        0x7e, 0x06, 0x23, 0x99, 0x57, 0xcd, 0x4b, 0xe1,
        0xa6, 0x1e, 0xb2, 0x0e, 0xc6, 0x7e, 0xca, 0x8e,
    };
    static const uint8_t want_plain[24] = {
        0x5a, 0x5b, 0x03, 0x00, 0x00, 0x00, 0xc0, 0xa8,
        0x01, 0x32, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff,
        0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38,
    };
    uint32_t ip;
    uint8_t mac[6];
    uint64_t appid;
    int pairing;

    memset(mac, 0, sizeof mac);
    CHECK(disc_rbi_decode(wire, (int)sizeof wire, &ip, mac, &pairing, &appid));
    /* payload ip bytes c0 a8 01 32 -> host order 0xC0A80132 (prints
     * 192.168.1.50 with the >>24-first convention used everywhere else) */
    CHECK(ip == 0xC0A80132u);
    CHECK(pairing == 1); /* bit0 of the packed bitfield at offset 2 */
    CHECK(mac[0] == 0xaa && mac[5] == 0xff);
    CHECK(appid == 0x3837363534333231ull); /* bytes 31..38 little-endian */

    /* self-inverse: re-running the stream over the plaintext must reproduce
     * the wire bytes exactly. */
    {
        int i;
        unsigned key = 7;
        uint8_t enc[24];
        for (i = 0; i < 24; i++) {
            enc[i] = want_plain[i] ^ (uint8_t)key;
            key = ~((key + 7) ^ 0x4du) & 0xffu;
        }
        CHECK(memcmp(enc, wire, sizeof wire) == 0);
    }

    /* negatives */
    {
        uint8_t bad[24];
        memcpy(bad, wire, sizeof bad);
        bad[0] ^= 0x01; /* break the magic after decode */
        CHECK(!disc_rbi_decode(bad, sizeof bad, &ip, mac, &pairing, &appid));
        CHECK(!disc_rbi_decode(wire, 23, &ip, mac, &pairing, &appid));
        CHECK(!disc_rbi_decode(NULL, 24, &ip, mac, &pairing, &appid));
    }
}

static void test_pair_reply(void)
{
    uint8_t buf[17];
    int n = disc_build_pair_reply(0x0102030405060708ull, buf);

    CHECK(n == 17);
    CHECK(buf[0] == 0x08 && buf[7] == 0x01); /* LE appid */
    {
        int i;
        for (i = 8; i < 17; i++)
            CHECK(buf[i] == 0);
    }
}

/* ------------------------------------------------- keymap integration --- */

/* "find" must exist as a mappable action with a default button, or the
 * binding on the console is dead and the setup screen row is blank. */
static void test_find_binding(void)
{
    keymap_t m;
    char buf[2048];

    keymap_default(&m, 1);
    CHECK(keymap_get(&m, ACT_FIND, 0) == BTN_ZL);
    CHECK(strcmp(key_act_name(ACT_FIND), "find") == 0);
    CHECK(key_act_from_name("find") == ACT_FIND);

    CHECK(keymap_format(&m, buf, sizeof buf) > 0);
    CHECK(strstr(buf, "find = zl") != NULL);

    keymap_default(&m, 1);
    CHECK(keymap_parse(&m, "find = l\n", NULL, 0) == 0);
    CHECK(keymap_get(&m, ACT_FIND, 0) == BTN_L);
}

int main(void)
{
    test_sn_shape();
    test_parse_sn();
    test_subnet();
    test_rbi_decode();
    test_pair_reply();
    test_find_binding();
    printf("test_discovery: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
