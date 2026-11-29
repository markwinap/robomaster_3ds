/*
 * DUML v1 frame codec — dji_robomaster_re NOTES/14_raw_protocol_spec.md §2.
 *
 *  0x00  0x55              SOF
 *  0x01  len_lo       \    total frame length incl. header and crc16, 10 bits,
 *  0x02  len_hi(2b)   /    bit10 always set; len = 13 + len(payload)
 *  0x03  crc8                over bytes 0x00..0x02
 *  0x04  sender packid
 *  0x05  receiver packid
 *  0x06  seq_lo
 *  0x07  seq_hi
 *  0x08  attri
 *  0x09  cmd_set
 *  0x0a  cmd_id
 *  0x0b… payload
 *  -2,-1 crc16 (lo byte first)
 *
 * Port of robomaster_web packages/core/src/frame.ts.
 */
#ifndef DMUML_FRAME_H
#define DMUML_FRAME_H

#include <stdint.h>
#include "addressing.h"

#define DMUML_SOF        0x55
#define DMUML_HEADER_LEN 11
#define DMUML_MAX_FRAME  1024

typedef struct {
    uint8_t sender, receiver, attri, cmd_set, cmd_id;
    uint16_t seq;
    const uint8_t *payload; /* decode: points into the source buffer */
    int payload_len;
} duml_frame_t;

/* Encode one frame into out (cap bytes). Returns total length or -1. */
int duml_encode(const duml_frame_t *f, uint8_t *out, int cap);

/* Decode one frame from buf. Returns bytes consumed (>0), 0 when more bytes
 * are needed, or -1 on a bad frame — the caller then advances by one byte and
 * hunts for the next SOF (the carrier may mix junk into the stream). */
int duml_decode(const uint8_t *buf, int len, duml_frame_t *out);

/* Ack matching rule (NOTES/13 §3): test ONLY bit 7 of attri. */
static inline int duml_is_ack(const duml_frame_t *f) {
    return (f->attri & ATTRI_ACK) != 0;
}

#endif /* DMUML_FRAME_H */
