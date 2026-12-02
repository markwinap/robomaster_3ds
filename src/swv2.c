/*
 * sw_v2_proto codec — a byte-exact port of the reference implementation in
 * dji_robomaster_re/tools/sw_v2_client.py, which was extracted from the
 * robot's own /usr/lib/libduml_frwk.so and pinned against live captures.
 * Anything this produces is checked by tests/test_swv2.c against golden
 * vectors from that same Python file.
 */
#include <string.h>

#include "swv2.h"
#include "duml/crc.h"

/* The app's QoS tail for the manage request, replayed byte-exact.  Layout
 * (SW_Pro_Gnd_Manage_Send_Req @ 0x54194): three 11-byte channel configs of
 * {u32, u32, u16, u8} at conn+0x24/0x34/0x44, then two flag bytes.  The
 * values are 0x64=100 window, 0x5c0=1472 MTU, 0x14=20. */
static const uint8_t MANAGE_TAIL[] = {
    0x64, 0x00, 0x64, 0x00, 0xc0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00,
    0x64, 0x00, 0x64, 0x00, 0xc0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00,
    0x14, 0x00, 0x64, 0x00, 0xc0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00,
    0x01, 0x01, 0x04, 0x01, 0x02,
};
#define MANAGE_TAIL_LEN ((int)(sizeof MANAGE_TAIL))

/* Every channel centred, mask 0, fire clear.  This is what the app sends when
 * nothing is held, and it is what the robot accepts as a no-op. */
const uint8_t STICK_IDLE[STICK_PAYLOAD_LEN] = {
    0x00, 0x00, 0x04, 0x20, 0x00, 0x01, 0x08, 0x40, 0x00, 0x02, 0x10,
};

uint8_t swv2_xor8(const uint8_t *b, int len) {
    uint8_t x = 0;
    while (len-- > 0)
        x ^= *b++;
    return x;
}

static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)(v >> 8);
}
static uint16_t get16(const uint8_t *p) {
    return (uint16_t)(p[0] | (p[1] << 8));
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)get16(p) | ((uint32_t)get16(p + 2) << 16);
}

/* Header.  The length field is 14 bits: byte1 keeps 0x80 and gives 6 bits. */
static int put_hdr(uint8_t *out, int cap, int total, uint16_t link_id,
                   uint16_t seq_field, uint8_t type) {
    if (cap < SWV2_HDR_LEN || total <= 0 || total > 0x3fff)
        return -1;
    out[0] = (uint8_t)(total & 0xff);
    out[1] = (uint8_t)(((total >> 8) & 0x3f) | 0x80);
    put16(out + 2, link_id);
    put16(out + 4, seq_field);
    out[6] = type;
    out[7] = swv2_xor8(out, 7);
    return SWV2_HDR_LEN;
}

int swv2_build_manage(uint16_t link_id, uint16_t seq_field,
                      uint8_t *out, int cap) {
    /* The header's own seq_field is zero on every manage request the app
     * sends; the random value it picks goes in the payload instead. */
    int body = 2 + MANAGE_TAIL_LEN;
    int total = SWV2_HDR_LEN + body;
    if (cap < total)
        return -1;
    put_hdr(out, cap, total, link_id, 0, SWV2_T_MANAGE);
    put16(out + SWV2_HDR_LEN, seq_field);
    memcpy(out + SWV2_HDR_LEN + 2, MANAGE_TAIL, MANAGE_TAIL_LEN);
    return total;
}

int swv2_build_control(uint16_t seq_field, uint16_t link_id,
                       const swv2_channel_t *ch, int n_channels,
                       const uint8_t *frames, int frames_len,
                       uint8_t *out, int cap) {
    if (n_channels < 1 || n_channels > 8 || frames_len < 0)
        return -1;
    int body = 8 * n_channels + 2;
    int total = SWV2_HDR_LEN + body + frames_len;
    if (cap < total)
        return -1;
    put_hdr(out, cap, total, link_id, seq_field, SWV2_T_P2R_CONTROL);
    uint8_t *p = out + SWV2_HDR_LEN;
    for (int i = 0; i < n_channels; i++, p += 8) {
        put16(p + 0, ch[i].tx_seq);
        put16(p + 2, ch[i].rx_seq);
        put16(p + 4, (uint16_t)(ch[i].nak & 0xffff));
        put16(p + 6, (uint16_t)(ch[i].nak >> 16));
    }
    put16(p, (uint16_t)frames_len);
    if (frames_len > 0)
        memcpy(p + 2, frames, (size_t)frames_len);
    return total;
}

int swv2_build_reliable(uint16_t seq_field, uint16_t prev_seq_field,
                        uint16_t ctr, uint16_t link_id,
                        const uint8_t *frames, int frames_len,
                        uint8_t *out, int cap) {
    if (frames_len < 0)
        return -1;
    int body = 12;
    int total = SWV2_HDR_LEN + body + frames_len;
    if (cap < total)
        return -1;
    put_hdr(out, cap, total, link_id, seq_field, SWV2_T_P2R_RELIABLE);
    uint8_t *p = out + SWV2_HDR_LEN;
    put16(p + 0, prev_seq_field);
    put16(p + 2, seq_field); /* cur == header seq, as in every captured frame */
    put16(p + 4, 0);
    put16(p + 6, 0);
    put16(p + 8, ctr);
    put16(p + 10, 0);
    if (frames_len > 0)
        memcpy(p + 12, frames, (size_t)frames_len);
    return total;
}

int swv2_parse(const uint8_t *raw, int len, swv2_packet_t *out) {
    memset(out, 0, sizeof *out);
    if (len < SWV2_HDR_LEN || (raw[1] & 0xc0) != 0x80)
        return 0;
    int total = raw[0] | ((raw[1] & 0x3f) << 8);
    if (swv2_xor8(raw, 7) != raw[7])
        return 0;
    out->total = (uint16_t)total;
    out->link_id = get16(raw + 2);
    out->seq_field = get16(raw + 4);
    out->type = raw[6];
    out->body = raw + SWV2_HDR_LEN;
    out->body_len = len - SWV2_HDR_LEN;
    /* A truncated body is still an sw_v2 packet — the header checksum covers
     * only the header.  Dropping these hides the whole video stream. */
    out->truncated = total != len;
    if (out->truncated)
        return 1;

    if (out->type == SWV2_T_R2P_CONTROL || out->type == SWV2_T_P2R_CONTROL) {
        if (out->body_len < 10)
            return 0;
        /* Channel count is negotiated, not fixed: solve for n from the
         * invariant that duml_len equals the bytes left after its field. */
        int n = 3;
        for (int k = 1; k <= 8; k++) {
            if (out->body_len >= 8 * k + 2 &&
                get16(out->body + 8 * k) == out->body_len - 8 * k - 2) {
                n = k;
                break;
            }
        }
        out->n_channels = n > SWV2_MAX_CHANNELS ? SWV2_MAX_CHANNELS : n;
        for (int i = 0; i < out->n_channels; i++) {
            out->ch[i].tx_seq = get16(out->body + 8 * i + 0);
            out->ch[i].rx_seq = get16(out->body + 8 * i + 2);
            out->ch[i].nak = get32(out->body + 8 * i + 4);
        }
        out->frames = out->body + 8 * n + 2;
        out->frames_len = out->body_len - 8 * n - 2;
    } else if (out->type == SWV2_T_R2P_RELIABLE || out->type == SWV2_T_P2R_RELIABLE) {
        if (out->body_len < 12)
            return 0;
        out->frames = out->body + 12;
        out->frames_len = out->body_len - 12;
    }
    return 1;
}

/* --------------------------------------------------------- DUML v2 frames --- */

int v2_encode(const v2_frame_t *f, uint8_t *out, int cap) {
    if (f->payload_len < 0 || f->payload_len > V2_MAX_PAYLOAD)
        return -1;
    /* The length field counts the WHOLE frame: header + payload + crc16.
     * duss_event_msg.py:106-110 calls it pack_size and puts it in byte 1 plus
     * bits 0..1 of byte 2, with bit 2 of byte 2 always set. */
    int total = V2_HDR_LEN + f->payload_len + 2;
    if (cap < total)
        return -1;
    out[0] = V2_SOF;
    out[1] = (uint8_t)(total & 0xff);
    out[2] = (uint8_t)(V2_LEN_MARKER | ((total >> 8) & 3));
    out[3] = duml_crc8(out, 3);
    out[4] = f->from;
    out[5] = f->to;
    put16(out + 6, f->seq);
    out[8] = f->cmd_type;
    out[9] = f->cmd_set;
    out[10] = f->cmd_id;
    if (f->payload_len > 0)
        memcpy(out + V2_HDR_LEN, f->payload, (size_t)f->payload_len);
    put16(out + total - 2, duml_crc16(out, total - 2));
    return total;
}

int v2_decode(const uint8_t *buf, int len, v2_frame_t *out) {
    memset(out, 0, sizeof *out);
    if (len < 4 || buf[0] != V2_SOF)
        return -1;
    int ln = buf[1] | ((buf[2] & 3) << 8);
    if (ln < V2_HDR_LEN + 2 || ln > len)
        return 0; /* need more bytes (or the buffer is short) */
    uint16_t want = get16(buf + ln - 2);
    if (duml_crc16(buf, ln - 2) != want)
        return -1;
    out->cmd_type = buf[8];
    out->from = buf[4];
    out->to = buf[5];
    out->seq = get16(buf + 6);
    out->cmd_set = buf[9];
    out->cmd_id = buf[10];
    out->payload = buf + V2_HDR_LEN;
    out->payload_len = ln - V2_HDR_LEN - 2;
    return ln;
}

/* -------------------------------------------------- the 11-byte stick frame -- */

/* The payload is an 88-bit little-endian bitfield; touch bits directly rather
 * than emulating an 88-bit integer. */
static void set_bits(uint8_t *b, int bit, int width, uint32_t val) {
    for (int i = 0; i < width; i++)
        if ((val >> i) & 1u)
            b[(bit + i) >> 3] |= (uint8_t)(1u << ((bit + i) & 7));
}

static uint32_t get_bits(const uint8_t *b, int bit, int width) {
    uint32_t v = 0;
    for (int i = 0; i < width; i++)
        if ((b[(bit + i) >> 3] >> ((bit + i) & 7)) & 1u)
            v |= 1u << i;
    return v;
}

uint8_t stick_mask_of(const int16_t off[STICK_CHANNELS]) {
    uint8_t m = 0;
    if (off[0] || off[1])
        m |= STICK_MASK_TRANSLATE;
    if (off[4] || off[6])
        m |= STICK_MASK_TURRET;
    return m;
}

static int16_t clamp_travel(int16_t v) {
    if (v > STICK_TRAVEL)
        return STICK_TRAVEL;
    if (v < -STICK_TRAVEL)
        return -STICK_TRAVEL;
    return v;
}

void stick_pack(const int16_t off[STICK_CHANNELS], int mask, int fire,
                uint8_t *out11) {
    memset(out11, 0, STICK_PAYLOAD_LEN);
    uint8_t m = mask < 0 ? stick_mask_of(off) : (uint8_t)(mask & 3);
    set_bits(out11, 0, 2, m);
    for (int k = 0; k < STICK_CHANNELS; k++)
        set_bits(out11, 8 + 11 * k, 11,
                 (uint32_t)(uint16_t)(STICK_CENTRE + clamp_travel(off[k])));
    if (fire)
        set_bits(out11, 85, 1, 1);
}

int stick_unpack(const uint8_t in11[STICK_PAYLOAD_LEN], int16_t off[STICK_CHANNELS],
                 uint8_t *mask, int *fire) {
    uint8_t m = (uint8_t)get_bits(in11, 0, 2);
    for (int k = 0; k < STICK_CHANNELS; k++)
        off[k] = (int16_t)(get_bits(in11, 8 + 11 * k, 11) - STICK_CENTRE);
    if (mask)
        *mask = m;
    if (fire)
        *fire = (int)get_bits(in11, 85, 1);
    return 1;
}

/* Same command id as the 62-byte motion report, different subscription, so the
 * header byte is what tells them apart -- a length check alone would let a HUD
 * invent an angle out of a motion frame. */
int gimbal_pos_decode(const uint8_t *payload, int len, gimbal_pos_t *out) {
    if (len < GIMBAL_PAYLOAD_LEN)
        return 0;
    if (payload[0] != 0x00 || payload[1] != 0x0a)
        return 0;
    /* i16 LE at 0.1 deg, in the order the deployed SDK reads them */
    static const int off[4] = { 2, 4, 6, 8 };
    float *dst[4] = { &out->yaw_ground, &out->pitch_cur,
                      &out->yaw_cur, &out->pitch_ground };
    for (int i = 0; i < 4; i++) {
        int16_t raw = (int16_t)((uint16_t)payload[off[i]] |
                                ((uint16_t)payload[off[i] + 1] << 8));
        *dst[i] = (float)raw / 10.0f;
    }
    out->flags = payload[10];
    return 1;
}

/* See the header: the wrap correction that turns a spin into one continuous
 * series.  Same convention as unwrapDelta() in the TS port's swv2.ts. */
float swv2_unwrap_delta(float prev, float next) {
    float d = next - prev;
    while (d > 180.0f)
        d -= 360.0f;
    while (d < -180.0f)
        d += 360.0f;
    return d;
}
