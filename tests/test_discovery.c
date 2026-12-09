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
    test_find_binding();
    printf("test_discovery: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
