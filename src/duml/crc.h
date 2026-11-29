/*
 * DUML frame CRCs — parameters VERIFIED against DJI's own tables shipped in
 * the OTA package (byte-identical, 256/256 entries; dji_robomaster_re
 * NOTES/14 §2, tools/duml_crc_tables.py).
 *
 *  CRC-8  : poly 0x31, reflected 0x8c, init 0x77, over header bytes 0..2
 *  CRC-16 : poly 0x1021, reflected 0x8408, init 0x3692, over all bytes before
 *           the trailer, appended low byte first
 */
#ifndef DMUML_CRC_H
#define DMUML_CRC_H

#include <stdint.h>

uint8_t duml_crc8(const uint8_t *b, int len);
uint16_t duml_crc16(const uint8_t *b, int len);

#endif /* DMUML_CRC_H */
