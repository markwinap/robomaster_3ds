#include "crc.h"

static uint8_t crc8_table[256];
static uint8_t crc16_lo[256];
static uint8_t crc16_hi[256];
static int tables_ready;

static void build_tables(void) {
    for (int i = 0; i < 256; i++) {
        unsigned c = (unsigned)i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (c >> 1) ^ 0x8cu : c >> 1;
        crc8_table[i] = (uint8_t)c;

        c = (unsigned)i;
        for (int k = 0; k < 8; k++)
            c = (c & 1) ? (c >> 1) ^ 0x8408u : c >> 1;
        crc16_lo[i] = (uint8_t)(c & 0xff);
        crc16_hi[i] = (uint8_t)((c >> 8) & 0xff);
    }
    tables_ready = 1;
}

uint8_t duml_crc8(const uint8_t *b, int len) {
    if (!tables_ready) build_tables();
    uint8_t crc = 0x77;
    for (int i = 0; i < len; i++) crc = crc8_table[crc ^ b[i]];
    return crc;
}

uint16_t duml_crc16(const uint8_t *b, int len) {
    if (!tables_ready) build_tables();
    uint8_t lo = 0x92, hi = 0x36; /* init 0x3692, reflected byte order */
    for (int i = 0; i < len; i++) {
        uint8_t next = (uint8_t)(lo ^ b[i]);
        lo = (uint8_t)(hi ^ crc16_lo[next]);
        hi = crc16_hi[next];
    }
    return (uint16_t)((hi << 8) | lo);
}
