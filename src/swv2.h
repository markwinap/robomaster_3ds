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
 * 11-byte header, 10-bit length with bit 2 of byte 2 always set, a crc8 over
 * the first three bytes, and a crc16 trailer.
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

/* Header is 11 bytes, not 10.  The robot's own builder proves the layout —
 * dji_robomaster_re dji_sdk_src/robomaster/duss_event_msg.py:113 emits exactly
 * this, and tools/pcap_cmds.py checks it against 4199/4199 frames of a real
 * app session:
 *
 *   0  0x55
 *   1  len_lo            \  payload length, 10 bits total
 *   2  len_hi | 0x04     /  bit 2 is ALWAYS set — it is not a protocol field,
 *                          which is why every frame under 256 bytes reads 0x04
 *   3  crc8(bytes 0..2)     init 0x77, reflected poly 0x8C — not flags
 *   4  from (src packid)
 *   5  to   (dst packid)
 *   6  seq_lo          \  zero on the wire in every capture so far
 *   7  seq_hi          /
 *   8  cmd_type        0x00 req, 0x40 req+ack, 0x80 ack, 0xc0 ack+ack
 *   9  cmd_set
 *  10  cmd_id
 *     payload ...
 *     crc16_lo crc16_hi over bytes 0 .. 10+payload_len
 *
 * The full command id is cmd_id[15:0] | cmd_set[23:16] | cmd_type[31:30], per
 * DjiProtocolEncoder::GetFullCmdId in the app's libunitybridge.so.  A "set/id"
 * pair like 0x3f/0x50 is RM/SHOOT_EVENT; cmd_type is a separate byte.  An
 * earlier reading of this header as 10 bytes swapped the two and mislabelled
 * every command in the notes.
 */
#define V2_SOF         0x55
#define V2_LEN_MARKER  0x04 /* byte 2, always set */
#define V2_HDR_LEN     11
#define V2_MAX_PAYLOAD 1023 /* the length field is 10 bits */

#define V2_CMD_TYPE_REQ     0x00
#define V2_CMD_TYPE_REQ_ACK 0x40 /* what the app sends for anything it wants */
#define V2_CMD_TYPE_ACK     0x80
#define V2_CMD_TYPE_ACK_ACK 0xc0
#define V2_IS_ACK(t)        (((t) & 0x80) != 0)

typedef struct {
    uint8_t cmd_type, from, to, cmd_set, cmd_id;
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
 * SPECIAL/RM_CONTROL — cmd_type 0x00, cmd_set 0x01, cmd_id 0x04 — from mobile
 * 0x02 to hdvt 0x09, in a type-4 packet, one frame per stick sample at ~50 Hz
 * while driving (11 Hz at rest).  Payload is exactly 11 bytes, an 88-bit
 * little-endian bitfield:
 *
 *   bit 0..1     engaged-stick mask — the actuation gate
 *   bit 2..7     zero in every captured frame
 *   bit 8+11k    channel k, 11 bits, LSB-first, k = 0..6, centre 1024
 *   bit 85       fire button (see below)
 *   bit 86..87   zero
 *
 * An earlier reading of this payload as 12 bytes put a "constant bit 2" and a
 * "valid flag" at bit 93 in it.  Both were the cmd_id byte 0x04 at the head of
 * the payload, shifted into the bitfield; the real payload is 11 bytes and has
 * neither.
 *
 * The mask is the gate, and it selects which channel group hdvt reads
 * (NOTES/14 §1.9, six forced-mask runs judged on telemetry spread): mask 0 is
 * dead flat even at full travel, ch1 with mask 2 is dead, ch6 with mask 1 is
 * dead, mask 3 drives everything.  Send mask 3 and no client has to track
 * which stick the app is holding.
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
 *
 * Bit 85 is the fire button, VERIFIED causally from our own session: sending 100
 * stick frames with byte 10 = 0x30 (idle 0x10 plus 0x20) made the robot push
 * RM/SHOOT_EVENT (0x3f/0x50) 18 times over 2 s at ~9 Hz, payload 0000803f0100,
 * and balls left the launcher; reproduced on a second boot.  In the app capture
 * 155 of 2322 stick frames set it, in 9 runs, and the robot pushed exactly 16
 * SHOOT_EVENT frames back; 141 of the 155 sit on mask 2, and 101 of them have
 * every channel centred, which is what a thumb-only tap looks like.  A drive-only
 * capture has 323 stick frames, zero bit-85, and zero SHOOT_EVENT.  The app never
 * sends RM/SHOOT_CMD (0x3f/0x51) at all.  NOTES/14 §1.9.
 */
#define STICK_PAYLOAD_LEN 11
#define STICK_CMD_SET     0x01 /* SPECIAL */
#define STICK_CMD_ID      0x04 /* RM_CONTROL */
#define STICK_CENTRE      1024
#define STICK_TRAVEL      660 /* measured app min 364 / max 1684 */
#define STICK_CHANNELS    7
#define STICK_MASK_TRANSLATE 1 /* bit0: ch0/ch1 held */
#define STICK_MASK_TURRET    2 /* bit1: ch4/ch6 held */
#define STICK_MASK_ALL       3

/*
   What full travel (offset +-660) actually buys, measured on the robot with each
   channel held at fixed travel on a clear floor and read back from the robot's
   own 10 Hz gimbal_pos push, translation by tape measure (NOTES/14 §1.11).  This
   port commands offsets directly, so it needs these only to say what a stick
   position means -- but they are the reason the L trigger halves travel rather
   than, say, dividing by five.

   They replace the SDK commands' wire maxima (3f/21: +-3.5 m/s, +-600 deg/s;
   04/0c: 0-540 deg/s), which belong to the wired path and were never checked
   against the stick frame: on this transport they are wrong by ~5x on
   translation, 2.2x on yaw and 26x on gimbal pitch.

   Two shape facts the numbers force, both relevant to a gamepad mapping:
     - strafe is NOT a scaled copy of forward.  Same travel, ~4x less motion at
       full deflection and nothing at all at 25% -- that axis has a wide deadband.
       The app never sends ch0 alone above 27 counts; it mixes ch0 with ch1.
     - yaw is non-linear: 25% travel is already 132 deg/s, 100% is 273 deg/s, so a
       linear stick-to-deg/s mapping under-commands at mid-stick.  Translation by
       contrast is close to linear.
   Measured under the config our own 3f/09 arm write applies, one floor surface,
   standing starts, 2-4 s holds; the translation figures are eyeball (+-20%).
*/
#define STICK_FULL_VX_M_S      0.65f  /* ch1, +-660 */
#define STICK_FULL_STRAFE_M_S  0.15f  /* ch0, +-660 */
#define STICK_FULL_WZ_DEG_S    273.0f /* ch6, +-660 */
#define STICK_FULL_PITCH_DEG_S  21.0f /* ch4, +-660; gimbal stops near +38.8 deg */

/* the app's idle constant: every channel centred, mask 0, fire clear */
extern const uint8_t STICK_IDLE[STICK_PAYLOAD_LEN];

/* mask implied by a set of offsets — what the app sends */
uint8_t stick_mask_of(const int16_t off[STICK_CHANNELS]);

/* Encode offsets (signed, from centre; clamped to +-STICK_TRAVEL).  mask < 0
 * means "derive it from the offsets", which is the normal case. */
void stick_pack(const int16_t off[STICK_CHANNELS], int mask, int fire,
                uint8_t *out11);

/* Decode back.  Returns 0 when the payload is not 11 bytes of stick frame.
 * mask and fire may be NULL. */
int stick_unpack(const uint8_t in11[STICK_PAYLOAD_LEN], int16_t off[STICK_CHANNELS],
                 uint8_t *mask, int *fire);

/* The other 48/08 subscription: gimbal_pos, 11 bytes, arriving at 10 Hz.  Layout
 * is u8 sub_mode=0, u8 msg_id=0x0a, four i16 LE angles at 0.1 deg, then a flags
 * byte.  Field order is the on-robot SDK's own (rm_ctrl.py:4276-4277), verified
 * from our own driving: a ch4 deflection moved pitch_cur -19.7 -> +36.6 deg in
 * ~0.3 s while pitch_ground tracked it and yaw_ground held.  This is the fast
 * feedback on 10607 -- 10x the 62-byte motion report, and pitch_cur is the angle
 * ch4 commands.  NOTES/14 §1.10.
 *
 * flags stays raw.  Only 0 and 2 are ever seen and they toggle at push rate, so
 * the (return_center<<2)|option_mode reading in NOTES/14 §7 is unconfirmed: do
 * not branch on it. */
#define GIMBAL_PAYLOAD_LEN 11

/* The rate the gimbal_pos subscription asks for and the robot delivers -- 10.3 Hz
 * measured over 82 pushes on a live session (NOTES/14 §1.10).  It is the clock for
 * turning a push count into a duration: the 62-byte motion report is only 1 Hz and
 * is condition-gated, so this is the series to time a turn with. */
#define GIMBAL_PUSH_HZ 10

typedef struct {
    float yaw_ground;   /* chassis yaw, ground frame, deg */
    float pitch_cur;    /* gimbal pitch, chassis frame, deg: what ch4 commands */
    float yaw_cur;      /* gimbal yaw, chassis frame, deg */
    float pitch_ground; /* gimbal pitch, ground frame, deg */
    uint8_t flags;
} gimbal_pos_t;

/* Wrap-corrected delta between two consecutive readings of a +-180 deg angle.
 * yaw_ground is an i16 at 0.1 deg that wraps, so a plain subtraction across the
 * wrap reports a ~360 deg jump -- and a rate taken from it is wrong by a whole
 * turn.  Not hypothetical: the first chassis-yaw rate measured here read 39.5 deg/s
 * when the truth was ~131 deg/s, and the retraction is recorded in NOTES/14 §1.11.
 * Only valid between samples far apart relative to the range, which 10 Hz sampling
 * gives (a measured 273 deg/s top rate is ~27 deg per push). */
float swv2_unwrap_delta(float prev, float next);

/* Returns 0 when the payload is not a gimbal_pos push (wrong length, or the
 * sub_mode/msg_id header says it is the 62-byte motion subscription). */
int gimbal_pos_decode(const uint8_t *payload, int len, gimbal_pos_t *out);

#endif /* SWV2_H */
