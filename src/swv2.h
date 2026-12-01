/*
 * sw_v2_proto — the transport the official DJI app uses on UDP 10607.
 *
 * This is the **stock wireless control path**: nothing is installed on the
 * robot, no key, no SDK service, no bridge. dji_robomaster_re NOTES/14 §1.4
 * (packet layer), §1.9 (the actuation frame), and tools/sw_v2_client.py are
 * the reference this ports from.
 *
 * Wire layout, one datagram = one sw_v2 packet:
 *
 *   0  len_lo          \  total packet length, 14 bits; byte 1 keeps the 0x80
 *   1  len_hi | 0x80    /  bit, so byte1 & 0xc0 must be 0x80
 *   2  link_id_lo       }  opaque per-session token: the app uses one link for
 *   3  link_id_hi       }  control + telemetry + video, and picks it freely
 *   4  seq_field_lo     }  13-bit counter in bits 3..15, 3 flag bits below
 *   5  seq_field_hi     }
 *   6  type             0 manage, 1 R->P control, 2 R->P stream, 3 R->P
 *                       reliable, 4 P->R control, 5 P->R reliable
 *   7  xor8(bytes 0..6)
 *   8  body ...
 *
 * Type 4 (client control) body: N x { u16 tx_seq, u16 rx_seq, u32 nak } then
 * u16 duml_len then duml_len bytes of DUML **v2** frames (see below). N is
 * negotiated, 3 in practice; parse_packet solves for it from the invariant
 * that duml_len equals the bytes left after the length field.
 *
 * Type 5 (client reliable) body: { u16 prev_seq_field, u16 cur_seq_field,
 * u32 0, u16 ctr, u16 x } then the frames.
 *
 * The DUML frames inside are v2, not the v1 frames the bridge path uses:
 * 10-byte header, single-byte length, no header crc8, crc16 trailer.
 *
 * Flow control is the part that decides whether a third-party client works at
 * all (NOTES/14 §1.4.1): the robot holds WINDOW=99 packets of credit in the
 * stream counter and only grants more for an ack whose channel slot 0 carries
 * a seq_field it actually sent. Echoing the robot's own slot 0 gives one
 * window and then silence. A stick frame is itself a type-4 packet carrying
 * the channel slots, so at 50 Hz the window never stalls — which is also why
 * one session carries control and video at once.
 */
#ifndef SWV2_H
#define SWV2_H

#include <stdint.h>

#define SWV2_PORT        10607 /* the robot's listener; the app binds 10608 */
#define SWV2_CLIENT_PORT 10608
#define SWV2_HDR_LEN     8
#define SWV2_WINDOW      99

/* packet types */
#define SWV2_T_MANAGE         0
#define SWV2_T_R2P_CONTROL    1
#define SWV2_T_R2P_STREAM     2
#define SWV2_T_R2P_RELIABLE   3
#define SWV2_T_P2R_CONTROL    4
#define SWV2_T_P2R_RELIABLE   5
#define SWV2_T_P2R_MASK       0x7f /* type & 0x7f == 0 is a manage request */

/* per-channel flow-control slot in a type-1/4 body */
typedef struct {
    uint16_t tx_seq;
    uint16_t rx_seq;
    uint32_t nak;
} swv2_channel_t;

#define SWV2_MAX_CHANNELS 3

typedef struct {
    uint16_t total;      /* declared length; may exceed len when truncated */
    uint16_t link_id;
    uint16_t seq_field;
    uint8_t type;
    int truncated;       /* body was cut by a snaplen limit */
    const uint8_t *body;
    int body_len;
    swv2_channel_t ch[SWV2_MAX_CHANNELS];
    int n_channels;
    const uint8_t *frames; /* points into the source buffer */
    int frames_len;
} swv2_packet_t;

/* manage request: the ONLY packet type that makes the robot allocate peer
 * session state. Everything else from an unknown ip:port is dropped silently
 * (NOTES/14 §1.4). The QoS tail is replayed byte-exact from the app. */
int swv2_build_manage(uint16_t link_id, uint16_t seq_field,
                      uint8_t *out, int cap);

/* type 4 (or 1): channel slots + frames. seq_field 0 is what the app puts on
 * a control packet that carries a frame; the advancing counter belongs to the
 * pure acks. */
int swv2_build_control(uint16_t seq_field, uint16_t link_id,
                       const swv2_channel_t *ch, int n_channels,
                       const uint8_t *frames, int frames_len,
                       uint8_t *out, int cap);

/* type 5 (or 3): reliable body + frames. The app's whole connect burst rides
 * this type. */
int swv2_build_reliable(uint16_t seq_field, uint16_t prev_seq_field,
                        uint16_t ctr, uint16_t link_id,
                        const uint8_t *frames, int frames_len,
                        uint8_t *out, int cap);

/* Decode one datagram. Returns 1 when it is an sw_v2 packet, 0 when it is not.
 * A truncated packet still validates: the header checksum covers only the
 * 8-byte header, and rejecting truncated type-2 packets is what makes the
 * transport look like a trickle of control traffic (NOTES/14 §1.7). */
int swv2_parse(const uint8_t *raw, int len, swv2_packet_t *out);

static inline uint16_t swv2_seq_field(uint16_t seq13, uint8_t flags) {
    return (uint16_t)(((seq13 & 0x1fff) << 3) | (flags & 0x07));
}
static inline uint16_t swv2_seq_of(uint16_t field) {
    return (uint16_t)((field >> 3) & 0x1fff);
}
uint8_t swv2_xor8(const uint8_t *b, int len);

/* ------------------------------------------------------- DUML v2 frame --- */

#define V2_SOF        0x55
#define V2_PROTO      0x04
#define V2_HDR_LEN    10
#define V2_MAX_FRAME  255 /* length field is one byte */

/* flags as the app sends them: 0x20 on every stick frame. The bit-7 ack rule
 * of v1 does not apply here — hdvt answers these at type 1, not by attri. */
#define V2_FLAG_ACK   0x80

typedef struct {
    uint8_t flags, from, to, cmd_set, cmd_id;
    uint16_t seq;
    const uint8_t *payload; /* decode: points into the source buffer */
    int payload_len;
} v2_frame_t;

int v2_encode(const v2_frame_t *f, uint8_t *out, int cap);

/* Returns bytes consumed (>0), 0 when more bytes are needed, -1 when the
 * buffer does not start with a frame. Callers walk a frame list with:
 * while ((n = v2_decode(p, left, &f)) > 0) { ...; p += n; left -= n; } */
int v2_decode(const uint8_t *buf, int len, v2_frame_t *out);

/* ------------------------------------------------- the actuation frame --- */
/*
 * DUML 00/01, flags 0x20, mobile 0x02 -> hdvt 0x09, in a type-4 packet, one
 * frame per stick sample at ~50 Hz while driving (11 Hz idle). Payload is
 * exactly 12 bytes, a 96-bit little-endian bitfield:
 *
 *   bit 0..15    u16: bit 2 always set, bits 8-9 = engaged-stick mask
 *   bit 16+11k   channel k, 11 bits, LSB-first, k = 0..6, centre 1024
 *   bit 93       valid flag: set whenever the mask is non-zero, never at 0
 *   bit 94..95   always zero
 *
 * The mask is the actuation gate, and it selects which channel group hdvt
 * reads (NOTES/14 §1.9, six forced-mask runs judged on telemetry spread):
 * mask 0 is dead flat even at full travel, ch1 with mask 2 is dead, ch6 with
 * mask 1 is dead, mask 3 drives everything. Send mask 3 and no client has to
 * track which stick the app is holding.
 *
 * Channel map, VERIFIED live with the robot on the ground, offsets from
 * centre, app travel +-660:
 *
 *   ch1 chassis forward   + = forward
 *   ch0 chassis strafe    + = left      (same sign as 3f/21 y)
 *   ch6 chassis yaw       + = clockwise seen from above (3f/21 z negated)
 *   ch4 gimbal pitch      + = head up
 *   ch2, ch3, ch5         always centred in the app; never decoded
 *
 * There is no gimbal-yaw channel: the app turns the head by rotating the
 * chassis, which is why ch6 is a chassis axis.
 */
#define STICK_PAYLOAD_LEN 12
#define STICK_CENTRE      1024
#define STICK_TRAVEL      660 /* measured app min 364 / max 1684 */
#define STICK_CHANNELS    7
#define STICK_MASK_TRANSLATE 1 /* bit0: ch0/ch1 held */
#define STICK_MASK_TURRET    2 /* bit1: ch4/ch6 held */
#define STICK_MASK_ALL       3

/* the app's idle constant: every channel centred, mask 0, valid clear */
extern const uint8_t STICK_IDLE[STICK_PAYLOAD_LEN];

/* mask implied by a set of offsets — what the app sends */
uint8_t stick_mask_of(const int16_t off[STICK_CHANNELS]);

/* Encode offsets (signed, from centre; clamped to +-STICK_TRAVEL). mask < 0
 * means "derive it from the offsets", which is the normal case. */
void stick_pack(const int16_t off[STICK_CHANNELS], int mask, uint8_t *out12);

/* Decode back. Returns 0 when the payload is not 12 bytes of stick frame. */
int stick_unpack(const uint8_t in12[STICK_PAYLOAD_LEN], int16_t off[STICK_CHANNELS],
                 uint8_t *mask, int *valid);

#endif /* SWV2_H */
