#include <string.h>
#include "frame.h"
#include "crc.h"

int duml_encode(const duml_frame_t *f, uint8_t *out, int cap) {
    int len = 13 + f->payload_len;
    if (f->payload_len < 0 || len > DMUML_MAX_FRAME || len > cap) return -1;
    out[0] = DMUML_SOF;
    out[1] = (uint8_t)(len & 0xff);
    out[2] = (uint8_t)(((len >> 8) & 0x03) | 0x04); /* bit10 always set */
    out[3] = duml_crc8(out, 3);
    out[4] = f->sender;
    out[5] = f->receiver;
    out[6] = (uint8_t)(f->seq & 0xff);
    out[7] = (uint8_t)((f->seq >> 8) & 0xff);
    out[8] = f->attri;
    out[9] = f->cmd_set;
    out[10] = f->cmd_id;
    if (f->payload_len > 0) memcpy(out + 11, f->payload, (size_t)f->payload_len);
    uint16_t c = duml_crc16(out, len - 2);
    out[len - 2] = (uint8_t)(c & 0xff); /* crc16 low byte first */
    out[len - 1] = (uint8_t)((c >> 8) & 0xff);
    return len;
}

int duml_decode(const uint8_t *buf, int len, duml_frame_t *out) {
    if (len < DMUML_HEADER_LEN + 2) return 0;
    if (buf[0] != DMUML_SOF) return -1;
    int flen = (buf[1] | (buf[2] << 8)) & 0x3ff;
    if (flen < 13 || flen > DMUML_MAX_FRAME) return -1;
    if (len < flen) return 0;
    if (duml_crc8(buf, 3) != buf[3]) return -1;
    uint16_t got = (uint16_t)(buf[flen - 2] | (buf[flen - 1] << 8));
    if (got != duml_crc16(buf, flen - 2)) return -1;
    out->sender = buf[4];
    out->receiver = buf[5];
    out->seq = (uint16_t)(buf[6] | (buf[7] << 8));
    out->attri = buf[8];
    out->cmd_set = buf[9];
    out->cmd_id = buf[10];
    out->payload = buf + 11;
    out->payload_len = flen - 13;
    return flen;
}
