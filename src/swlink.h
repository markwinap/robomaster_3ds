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
 *   - the SDK subject telemetry (battery/velocity/esc/tof...).  The app's
 *     telemetry on this link is VIRTUAL_BUS/DATA_ANALYSIS (48/08), and only its
 *     float set is decoded
 *     here: offsets 27/31 track the two translation axes, 39/43/51/55 the
 *     rotation set, and they drift for seconds after the robot stops.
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

/* the 48/08 DATA_ANALYSIS float set, in wire order: 27 31 35 39 43 47 51 55 */
#define SWTEL_FLOATS 8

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

    /* timing */
    uint64_t last_rx_at;
    uint64_t last_tx_at;
    uint64_t last_ka_at;    /* the app's 1 Hz RM/SPECIAL_CONTROL (3f/04) */
    uint64_t last_manage_at;
    uint64_t last_zero_at;
    int retries;

    /* counters + decoded telemetry */
    int n_tx, n_rx, n_stream, n_frames, n_data;
    float f[SWTEL_FLOATS];
    float fmin[SWTEL_FLOATS], fmax[SWTEL_FLOATS];
    uint8_t last12[12];    /* the 12-byte 48/08 heartbeat shape, undecoded */
    int have12;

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

/* Replay the app's hdvt VIRTUAL_BUS (48) + RM (3f) setup frames to start telemetry
 * flowing. Opt-in: actuation does not need it, and the individual frames are
 * not individually verified — see the note in swlink.c. */
void swlink_arm_telemetry(swlink_t *l);

const char *swlink_state_name(const swlink_t *l);
int swlink_is_active(const swlink_t *l);

/* max |max-min| over the translation pair — the only trustworthy "it moved"
 * signal on this link (NOTES/14 §1.9). */
float swlink_translation_spread(const swlink_t *l);

#endif /* RM3DS_SWLINK_H */
