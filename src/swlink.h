/*
 * sw_v2 link — the stock wireless control path, no robot-side install.
 *
 * This is the transport the official DJI app uses: UDP 10607 on the robot,
 * sw_v2 packets carrying DUML **v2** frames.  One manage request creates the
 * peer session on the robot, and after that the app's own actuation frame
 * (SPECIAL/RM_CONTROL, cmd_set 0x01 + cmd_id 0x04, 11-byte SBUS-style stick
 * payload, type-4 packet, ~50 Hz) is enough to drive it — no key, no SDK service, no bridge script.  Verified
 * live in dji_robomaster_re NOTES/14 §1.9.
 *
 * Contrast with session.c, which rides the on-robot bus bridge (UDP
 * 20020/30030, v1 frames, the full 3f/d4 -> 48/01 -> 3f/d1 -> 3f/19 ->
 * subscribe handshake).  That path needs duml_bus_bridge.py deployed on the
 * robot, so it is the fallback, not the default.
 *
 * What this path does NOT give you:
 *   - the full SDK subject telemetry (esc/tof/hit/…).  But 10607 alone does
 *     give closed-loop feedback: VIRTUAL_BUS/DATA_ANALYSIS (48/08) arrives as an
 *     11-byte frame at ~10 Hz (content not characterised) and a 62-byte frame at
 *     1 Hz carrying position and velocity as three f32 vectors at payload
 *     offsets 26, 38 and 50.  Those are decoded here.  The offsets matter: the
 *     old 27..55 table read noise because the cmd_id byte was counted as
 *     payload byte 0.  At 1 Hz, judge motion by spread over a phase, never by
 *     one sample's magnitude — and expect drift for seconds after a stop.
 *   - a gimbal-yaw axis: there is none in the stick frame.  The app turns the
 *     head by rotating the chassis (ch6).
 *
 * Safety model:
 *   - hdvt holds the last stick state and it expires, so the frame must be
 *     refreshed at ~50 Hz; swlink_stick() rate-limits to that.
 *   - centred offsets are always safe to send, so the failsafe is simply
 *     "keep streaming the centred frame" plus a fresh manage.
 *   - 3 s of RX silence drops to FAILSAFE and re-opens the session.
 */
#ifndef RM3DS_SWLINK_H
#define RM3DS_SWLINK_H

#include <stdint.h>

#include "swv2.h"

#define SWLINK_LOG_LINES 6

/* The 48/08 DATA_ANALYSIS float set, in wire order, as payload offsets: three
 * 12-byte f32 vectors at 26, 38 and 50 — position (x,y,z), ground velocity,
 * body velocity.  The z of each is zero on the S1.  Off-by-one here reads
 * garbage floats: the old 27..55 table came from counting the cmd_id as
 * payload byte 0.  NOTES/14 §1.10 has the uuid-to-record proof. */
#define SWTEL_FLOATS 9
#define SWTEL_POS_X 0
#define SWTEL_POS_Y 1
#define SWTEL_VGND_X 3
#define SWTEL_VGND_Y 4
#define SWTEL_VBODY_X 6
#define SWTEL_VBODY_Y 7

typedef enum {
    SW_IDLE,     /* socket closed; START opens it */
    SW_MANAGE,   /* manage sent, waiting for the robot's type-0 ack */
    SW_ACTIVE,   /* streaming stick frames */
    SW_FAILSAFE, /* RX lost: centred sticks, re-managing */
} swlink_state_t;

typedef struct {
    swlink_state_t state;
    char robot_ip[16];

    /* session / flow-control state */
    uint16_t link_id;
    uint16_t manage_seqf;
    uint16_t seq13;      /* our 13-bit counter for reliable + pure-ack packets */
    uint16_t prev_seqf;
    uint16_t ctr;
    uint16_t frame_seq;  /* v2 frame seq, one per frame sent */
    swv2_channel_t robot_ch[SWV2_MAX_CHANNELS];
    int n_robot_ch;
    uint16_t rx_stream;  /* last type-2 seq_field received on our link */
    int have_rx_stream;

    /* what we are commanding */
    int16_t off[STICK_CHANNELS];
    uint8_t mask;
    int fire;          /* bit 85 of the last stick frame: the trigger */

    /* timing */
    uint64_t last_rx_at;
    uint64_t last_tx_at;
    uint64_t last_ka_at;    /* the app's 1 Hz RM/SPECIAL_CONTROL (3f/04) */
    uint64_t last_manage_at;
    uint64_t last_zero_at;
    int retries;

    /* counters + decoded telemetry */
    int n_tx, n_rx, n_stream, n_frames, n_data;

    /* Video sink: called per type-2 stream packet on OUR link with the H.264
     * payload (body + 12, past the 12-byte reliable-style prefix, NOTES/14
     * §1.4).  NULL = drain and drop, the pre-video default.  The robot only
     * streams on links we manage, and this app manages one link, so the
     * link_id check in pump_rx is what keeps a second stream out. */
    void (*video_sink)(const uint8_t *body, int len, void *ctx);
    void *video_ctx;
    int n_video_bytes;   /* payload bytes handed to the sink */
    float f[SWTEL_FLOATS];
    float fmin[SWTEL_FLOATS], fmax[SWTEL_FLOATS];
    gimbal_pos_t gimbal;      /* last 11-byte 48/08 push, decoded */
    int have_gimbal;
    int n_gimbal;

    /* the per-boot actuation enable (3f/09) and the telemetry subscription:
     * both are robot-global and a power cycle clears them, so every session has
     * to make them again -- see swlink_arm_actuation() in swlink.c */
    int armed;      /* the enable has gone out on this session */
    int need_arm;   /* session just came up: send it on the next tick */
    int n_arm;      /* enable frames sent */

    /* chassis yaw integrated from the 10 Hz gimbal_pos push, wrap-corrected.
     * yaw_ground is a +-180 deg angle, so this is the only yaw number on the
     * link that may be differenced (NOTES/14 §1.11). */
    float yaw_gnd_unwrapped;
    uint64_t yaw_gnd_at;
    float yaw_gnd_rate; /* deg/s across the last push */
    int yaw_wrapped;    /* last push crossed +-180 */

    char log[SWLINK_LOG_LINES][72];
    int log_head;
} swlink_t;

void swlink_init(swlink_t *l, const char *robot_ip);
void swlink_start(swlink_t *l);   /* bind + manage */
void swlink_stop(swlink_t *l);

/* Drain the socket: parse packets, keep the flow-control counters current,
 * decode 48/08 DATA_ANALYSIS. Call every frame. */
void swlink_pump_rx(swlink_t *l);

/* Manage retry/timeout, 1 Hz 3f/04 keepalive, failsafe recovery. */
void swlink_tick(swlink_t *l);

/* Command one stick sample. Rate-limited to ~50 Hz internally; offsets are
 * signed, from centre, clamped to +-STICK_TRAVEL. The engaged-stick mask is
 * derived from the offsets, which is what the app sends. */
void swlink_stick(swlink_t *l, const int16_t off[STICK_CHANNELS]);

/* Same, with the fire button. Bit 85 of the stick payload is the trigger,
 * VERIFIED causally: setting it produced 18 SHOOT_EVENT reports and the
 * operator watched gel balls leave the launcher (dji_robomaster_re NOTES/14
 * §1.9). It is a level, not an edge: hold it and the launcher keeps feeding,
 * so the caller decides the duty cycle. */
void swlink_stick_fire(swlink_t *l, const int16_t off[STICK_CHANNELS], int fire);

/* Replay the app's hdvt VIRTUAL_BUS (48) + RM (3f) setup frames to start telemetry
 * flowing. Opt-in: actuation does not need it, and the individual frames are
 * not individually verified — see the note in swlink.c. */
void swlink_arm_telemetry(swlink_t *l);

/* Send only the two VIRTUAL_BUS telemetry subscriptions from the connect table
 * (48/01 ADD_NODE, 48/03 ADD_MSG x2, 48/04). Minimal writes into a robot we do
 * not own, and enough to make 48/08 flow. NOTES/14 §1.10. */
void swlink_subscribe(swlink_t *l);

/* The actuation enable: 40/3f/09 + the 236-byte parameter write, from the
 * generated ARM_SETUP table. A freshly powered-on robot answers a byte-perfect
 * 01/04 stick frame and never moves until this lands, and a power cycle clears it
 * again (NOTES/14 §1.9, verified on four boots). Sent on type 5, the only channel
 * the robot acks. swlink_tick() does this by itself when a session comes up. */
void swlink_arm_actuation(swlink_t *l);

const char *swlink_state_name(const swlink_t *l);
int swlink_is_active(const swlink_t *l);

/* max |max-min| over the translation pair — the only trustworthy "it moved"
 * signal on this link (NOTES/14 §1.9). */
float swlink_translation_spread(const swlink_t *l);

#endif /* RM3DS_SWLINK_H */
