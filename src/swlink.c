#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <3ds.h>
#include "swlink.h"
#include "net.h"
#include "duml/connect_setup.h"
#include "duml/arm_setup.h"

/* The app's own session constants, from the captures (NOTES/14 §1.7/§1.9). */
#define PKT_SRC_MOBILE 0x02
#define PKT_DST_HDVT   0x09
/* Measured off the app, two captures (NOTES/14 §1.9, NOTES/18 §3): the app sends
 * the stick frame at 48.4 Hz with a stick engaged (mask 1/2) and 12.1 Hz at mask
 * 0.  50 Hz matches the active rate and is what robomaster_web's
 * STICK_HZ_ACTIVE uses.  Deliberately NOT gated down to the idle rate here: in
 * this port every type-4 packet carries the ack slots (send_frame), so the stick
 * frame is also the flow-control ack that keeps hdvt's 99-packet window open
 * under the 720p flood.  robomaster_web can idle at 11 Hz because it has a
 * separate ack timer; adding that here is the prerequisite, and the 3DSX has
 * never been run on hardware, so the safe choice is the higher rate. */
#define STICK_HZ       50
#define STICK_PERIOD_MS (1000 / STICK_HZ)
#define KA_PERIOD_MS   1000  /* the app's 1 Hz RM/SPECIAL_CONTROL (3f/04) */
#define MANAGE_RETRY_MS 1500
#define RX_TIMEOUT_MS  3000
#define FAILSAFE_RETRY_MS 2000

/* The app's connect sequence, replayed byte-exact except for the frame seq and
 * the header crc8.  GENERATED, not typed: tools/gen_connect_setup.py in
 * dji_robomaster_re reads it off captures/app_all.pcap and emits
 * src/duml/connect_setup.h, and tests/test_swv2.c pins CONNECT_SETUP_SHA so a
 * stale table fails a test instead of showing up as a robot that will not drive.
 * The hand-typed table this replaces carried a junk "flags" field that was
 * really the crc8 byte, and only a 3 s subset of the frames -- which was then
 * measured insufficient, telemetry and acks both absent (NOTES/14 §1.9).
 *
 * Each entry records the sw_v2 packet type the app put the frame on, and every
 * connect frame rode type 5.  That is not decoration: the robot only ever
 * answers frames sent there, and the reply comes back on type 3 with cmd_type |
 * 0x80 (NOTES/14 §9).  A type-4 copy of the same bytes is silently ignored, so a
 * port that loses this field looks correct and gets nothing.
 *
 * What NOT to replay is a decision, so it lives here and not in the generated
 * data: regenerating the table from a new capture must never quietly add a clock
 * write or a WiFi country-code change to what this port sends into a robot it
 * does not own. */
typedef struct {
    uint8_t cmd_set, cmd_id;
    const char *why;
} skip_frame_t;

static const skip_frame_t SKIP_FRAMES[] = {
    { 0x02, 0x54, "writes the camera clock from the phone's wall time" },
    { 0x07, 0x30, "sets the WiFi country code (regulatory)" },
    { 0x00, 0x32, "ATIVATE_CONFIG: config-file side effects" },
    { 0x3f, 0xa3, "SCRIPT_CTRL: starts script machinery" },
    { 0x3f, 0xb3, "PLAY_SOUND_TASK: makes the robot beep" },
    { 0x3f, 0x19, "unnamed, to receiver 0x03: unknown effect" },
    { 0x02, 0x34, "SET_ZOOM_PARAM: moves the camera lens" },
    { 0x0a, 0xa3, "ENABLE_SDK_FUNC: toggles the on-robot SDK service" },
};
#define N_SKIP ((int)(sizeof SKIP_FRAMES / sizeof SKIP_FRAMES[0]))

static int skip_frame(uint8_t cmd_set, uint8_t cmd_id) {
    for (int i = 0; i < N_SKIP; i++)
        if (SKIP_FRAMES[i].cmd_set == cmd_set && SKIP_FRAMES[i].cmd_id == cmd_id)
            return 1;
    return 0;
}

/* used by swlink_stop(), which sits above them */
static int send_frame(swlink_t *l, uint8_t cmd_type, uint8_t cmd_set,
                      uint8_t cmd_id, const uint8_t *payload, int len);

static void slog(swlink_t *l, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(l->log[l->log_head], 72, fmt, ap);
    va_end(ap);
    l->log_head = (l->log_head + 1) % SWLINK_LOG_LINES;
}

static uint16_t rnd16(void) {
    uint64_t t = svcGetSystemTick();
    return (uint16_t)(t ^ (t >> 17) ^ (osGetTime() << 3));
}

void swlink_init(swlink_t *l, const char *robot_ip) {
    memset(l, 0, sizeof *l);
    l->state = SW_IDLE;
    snprintf(l->robot_ip, sizeof l->robot_ip, "%s", robot_ip);
    for (int i = 0; i < SWTEL_FLOATS; i++) {
        l->fmin[i] = 1e30f;
        l->fmax[i] = -1e30f;
    }
}

/* Fresh session parameters. The robot starts a brand-new peer at zero, so the
 * first counter must be small and non-zero, and the manage seq_field is the
 * seed the robot adopts for all three channels. */
static void reset_counters(swlink_t *l) {
    l->link_id = 0x441d; /* the app's control link id; opaque, per-session */
    l->manage_seqf = swv2_seq_field((uint16_t)(rnd16() & 0x1fff), 0);
    if (swv2_seq_of(l->manage_seqf) == 0)
        l->manage_seqf = swv2_seq_field(1, 0);
    uint16_t base = swv2_seq_of(l->manage_seqf);
    l->seq13 = (uint16_t)((base + 1) & 0x1fff);
    l->prev_seqf = l->manage_seqf;
    l->ctr = (uint16_t)((base >> 3) & 0xffff);
    l->rx_stream = 0;
    l->have_rx_stream = 0;
    l->n_robot_ch = 0;
    memset(l->robot_ch, 0, sizeof l->robot_ch);
    /* A re-manage is a fresh robot-side session, and if the robot itself
     * restarted the enable is gone with it, so arm again.  The write is an
     * idempotent config push, so repeating it costs one frame. */
    l->armed = 0;
    l->need_arm = 0;
}

void swlink_start(swlink_t *l) {
    if (l->state != SW_IDLE)
        return;
    if (rm3ds_udp_open(l->robot_ip, SWV2_CLIENT_PORT) != 0) {
        slog(l, "udp bind %d failed", SWV2_CLIENT_PORT);
        return;
    }
    reset_counters(l);
    l->state = SW_MANAGE;
    l->retries = 0;
    l->last_rx_at = l->last_manage_at = osGetTime();
    slog(l, "manage -> %s:%d", l->robot_ip, SWV2_PORT);
}

void swlink_stop(swlink_t *l) {
    /* One centred frame before we go silent. hdvt holds the last stick state
     * until its own timer expires; a clean disconnect should not depend on
     * that timer, and the idle frame is always safe to send. */
    if (l->state == SW_ACTIVE || l->state == SW_FAILSAFE) {
        int16_t zero[STICK_CHANNELS] = { 0 };
        uint8_t pay[STICK_PAYLOAD_LEN];
        stick_pack(zero, 0, 0, pay);
        send_frame(l, V2_CMD_TYPE_REQ, STICK_CMD_SET, STICK_CMD_ID,
                   pay, (int)sizeof pay);
    }
    rm3ds_udp_close();
    l->state = SW_IDLE;
    memset(l->off, 0, sizeof l->off);
    l->mask = 0;
    slog(l, "link closed");
}

/* Our three ack slots: the robot's own counters echoed back, with slot 0's
 * tx/rx replaced by the last type-2 seq_field we received.  That substitution
 * is the whole flow-control contract — without it the robot's 99-packet
 * window closes and the link goes quiet (NOTES/14 §1.4.1). */
static int ack_slots(swlink_t *l, swv2_channel_t *ch) {
    int n = l->n_robot_ch > 0 ? l->n_robot_ch : SWV2_MAX_CHANNELS;
    for (int i = 0; i < n; i++)
        ch[i] = l->robot_ch[i];
    if (l->have_rx_stream) {
        ch[0].tx_seq = l->rx_stream;
        ch[0].rx_seq = l->rx_stream;
    }
    return n;
}

/* One DUML v2 frame to hdvt, inside a type-4 control packet: header
 * seq_field 0, the ack slots, then the frame.  This is exactly the shape the
 * app's stick thread produces. */
static int send_frame(swlink_t *l, uint8_t cmd_type, uint8_t cmd_set,
                      uint8_t cmd_id, const uint8_t *payload, int len) {
    v2_frame_t f;
    memset(&f, 0, sizeof f);
    f.cmd_type = cmd_type;
    f.from = PKT_SRC_MOBILE;
    f.to = PKT_DST_HDVT;
    f.seq = l->frame_seq++;
    f.cmd_set = cmd_set;
    f.cmd_id = cmd_id;
    f.payload = payload;
    f.payload_len = len;

    uint8_t frame[128];
    int fn = v2_encode(&f, frame, (int)sizeof frame);
    if (fn <= 0)
        return -1;

    swv2_channel_t ch[SWV2_MAX_CHANNELS];
    int n = ack_slots(l, ch);
    uint8_t pkt[256];
    int m = swv2_build_control(0, l->link_id, ch, n, frame, fn, pkt, (int)sizeof pkt);
    if (m <= 0)
        return -1;
    if (rm3ds_udp_send(SWV2_PORT, pkt, m) <= 0)
        return -1;
    l->n_tx++;
    l->last_tx_at = osGetTime();
    return m;
}

static int send_manage(swlink_t *l) {
    uint8_t pkt[64];
    int m = swv2_build_manage(l->link_id, l->manage_seqf, pkt, (int)sizeof pkt);
    if (m <= 0)
        return -1;
    if (rm3ds_udp_send(SWV2_PORT, pkt, m) <= 0)
        return -1;
    l->last_manage_at = osGetTime();
    l->n_tx++;
    return m;
}

/* Send one frame on the sw_v2 channel the app used for it.  Type 5 is the only
 * channel the robot ever answers on, and it owns the sliding counters, so they
 * advance exactly once per frame sent there; a type-4 copy of the same bytes is
 * silently ignored (NOTES/14 §9).  Losing that distinction is how the actuation
 * enable was missed for so long: the frame was being sent, and never acked. */
static int send_on(swlink_t *l, uint8_t pkt_type, uint8_t cmd_type, uint8_t receiver,
                   uint8_t cmd_set, uint8_t cmd_id, const uint8_t *payload, int len) {
    v2_frame_t f;
    memset(&f, 0, sizeof f);
    f.cmd_type = cmd_type;
    f.from = PKT_SRC_MOBILE;
    f.to = receiver; /* not always hdvt: the media host is 0x28 */
    f.seq = l->frame_seq++;
    f.cmd_set = cmd_set;
    f.cmd_id = cmd_id;
    f.payload = payload;
    f.payload_len = len;

    uint8_t frame[512];
    int fn = v2_encode(&f, frame, (int)sizeof frame);
    if (fn <= 0)
        return -1;

    uint8_t pkt[600];
    int m;
    if (pkt_type == SWV2_T_P2R_RELIABLE) {
        uint16_t seqf = swv2_seq_field(l->seq13, 0);
        m = swv2_build_reliable(seqf, l->prev_seqf, l->ctr, l->link_id,
                                frame, fn, pkt, (int)sizeof pkt);
        if (m > 0) {
            l->prev_seqf = seqf;
            l->seq13 = (uint16_t)((l->seq13 + 1) & 0x1fff);
            l->ctr = (uint16_t)(l->ctr + 1);
        }
    } else {
        swv2_channel_t ch[SWV2_MAX_CHANNELS];
        int n = ack_slots(l, ch);
        m = swv2_build_control(0, l->link_id, ch, n, frame, fn, pkt,
                               (int)sizeof pkt);
    }
    if (m <= 0)
        return -1;
    if (rm3ds_udp_send(SWV2_PORT, pkt, m) <= 0)
        return -1;
    l->n_tx++;
    return m;
}

void swlink_arm_actuation(swlink_t *l) {
    if (l->state != SW_ACTIVE && l->state != SW_FAILSAFE)
        return;
    int sent = 0;
    for (int i = 0; i < N_ARM_SETUP; i++) {
        const arm_frame_t *a = &ARM_SETUP[i];
        if (send_on(l, a->pkt_type, a->cmd_type, a->receiver,
                    a->cmd_set, a->cmd_id, a->payload, a->len) > 0)
            sent++;
    }
    l->armed = sent > 0;
    l->n_arm += sent;
    /* Spelled out because the symptom of this frame missing is a robot that
     * answers every stick frame and never moves -- which reads like a dead
     * actuation path, not like a missing write. */
    slog(l, "actuation armed: %d x %02x/%02x (%d B)", sent,
         ARM_SETUP[0].cmd_set, ARM_SETUP[0].cmd_id, ARM_SETUP[0].len);
}

void swlink_subscribe(swlink_t *l) {
    if (l->state != SW_ACTIVE && l->state != SW_FAILSAFE)
        return;
    int sent = 0;
    for (int i = 0; i < N_CONNECT_SETUP; i++) {
        const connect_frame_t *a = &CONNECT_SETUP[i];
        if (a->cmd_set != 0x48)
            continue; /* VIRTUAL_BUS only: no clock, no country code, no config */
        if (send_on(l, a->pkt_type, a->cmd_type, a->receiver,
                    a->cmd_set, a->cmd_id, a->payload, a->len) > 0)
            sent++;
    }
    slog(l, "subscribed 48/08 x%d (1 Hz motion + 10 Hz gimbal)", sent);
}

void swlink_arm_telemetry(swlink_t *l) {
    if (l->state != SW_ACTIVE)
        return;
    for (int i = 0; i < N_CONNECT_SETUP; i++) {
        const connect_frame_t *a = &CONNECT_SETUP[i];
        if (skip_frame(a->cmd_set, a->cmd_id))
            continue;
        send_on(l, a->pkt_type, a->cmd_type, a->receiver,
                a->cmd_set, a->cmd_id, a->payload, a->len);
    }
    slog(l, "armed hdvt telemetry");
}

void swlink_stick_fire(swlink_t *l, const int16_t off[STICK_CHANNELS], int fire) {
    if (l->state != SW_ACTIVE && l->state != SW_FAILSAFE)
        return;
    uint64_t now = osGetTime();
    if (now - l->last_tx_at < STICK_PERIOD_MS)
        return;

    int16_t cmd[STICK_CHANNELS];
    if (l->state == SW_FAILSAFE) {
        memset(cmd, 0, sizeof cmd); /* the idle frame is the zero command */
        fire = 0;                   /* and it does not shoot either */
    } else {
        memcpy(cmd, off, sizeof cmd);
    }

    uint8_t pay[STICK_PAYLOAD_LEN];
    /* Mask derived from the offsets, fire passed through: cmd_type 0x00 (REQ)
     * is what all 2322 app stick frames carry, and it is what drives the robot.
     * Bit 85 is the trigger, verified live (NOTES/14 §1.9). */
    stick_pack(cmd, -1, fire, pay);
    memcpy(l->off, cmd, sizeof cmd);
    l->mask = stick_mask_of(cmd);
    l->fire = fire ? 1 : 0;
    send_frame(l, V2_CMD_TYPE_REQ, STICK_CMD_SET, STICK_CMD_ID,
               pay, (int)sizeof pay);
}

void swlink_stick(swlink_t *l, const int16_t off[STICK_CHANNELS]) {
    swlink_stick_fire(l, off, 0);
}

/* --------------------------------------------------------------- rx path --- */

static void note_floats(swlink_t *l, const uint8_t *p, int len) {
    /* Payload offsets, measured on the wire and named by the on-robot SDK's own
     * parsing: ns_pos (x,y,z) at 26, ns_vel ground (x,y,0) at 38, ns_vel body
     * (x,y,0) at 50.  The old 27..55 table was off by one because the cmd_id
     * byte was counted as payload byte 0, and it read noise.  NOTES/14 §1.10. */
    static const int off[SWTEL_FLOATS] = { 26, 30, 34, 38, 42, 46, 50, 54, 58 };
    for (int i = 0; i < SWTEL_FLOATS; i++) {
        if (off[i] + 4 > len)
            continue;
        uint32_t bits = (uint32_t)p[off[i]] | ((uint32_t)p[off[i] + 1] << 8) |
                        ((uint32_t)p[off[i] + 2] << 16) | ((uint32_t)p[off[i] + 3] << 24);
        float v;
        memcpy(&v, &bits, 4);
        l->f[i] = v;
        if (v < l->fmin[i]) l->fmin[i] = v;
        if (v > l->fmax[i]) l->fmax[i] = v;
    }
    l->n_data++;
}

static void walk_frames(swlink_t *l, const uint8_t *p, int len) {
    while (len > 0) {
        v2_frame_t f;
        int n = v2_decode(p, len, &f);
        if (n <= 0)
            break; /* not a frame / truncated: stop, do not hunt for SOF */
        p += n;
        len -= n;
        l->n_frames++;
        /* VIRTUAL_BUS/DATA_ANALYSIS: two subscriptions share this command id --
         * the 62-byte motion report at 1 Hz and the 11-byte gimbal_pos at 10 Hz. */
        if (f.cmd_set == 0x48 && f.cmd_id == 0x08) {
            if (f.payload_len >= 62)
                note_floats(l, f.payload, f.payload_len);
            else {
                gimbal_pos_t g;
                if (gimbal_pos_decode(f.payload, f.payload_len, &g)) {
                    uint64_t now = osGetTime();
                    /* Integrate chassis yaw with the wrap corrected.  A raw
                     * first-to-last difference of yaw_ground under-reports a spin
                     * by whole revolutions: the first yaw rate measured on this
                     * protocol read 39.5 deg/s for a ~131 deg/s turn, and the
                     * retraction is recorded in NOTES/14 §1.11. */
                    if (l->n_gimbal == 0) {
                        l->yaw_gnd_unwrapped = g.yaw_ground;
                        l->yaw_gnd_at = now;
                        l->yaw_gnd_rate = 0.0f;
                    } else {
                        float raw = g.yaw_ground - l->gimbal.yaw_ground;
                        float d = swv2_unwrap_delta(l->gimbal.yaw_ground,
                                                    g.yaw_ground);
                        l->yaw_wrapped = d != raw;
                        if (d > 100.0f || d < -100.0f) {
                            /* More than a third of a turn in one push is not a
                             * turn: at 10 Hz the measured maximum is ~27 deg per
                             * sample, so this is the pose estimate jumping or the
                             * robot having been restarted.  Re-anchor rather than
                             * invent a spin. */
                            l->yaw_gnd_unwrapped = g.yaw_ground;
                            l->yaw_gnd_rate = 0.0f;
                        } else {
                            float dt = (float)(now - l->yaw_gnd_at) / 1000.0f;
                            l->yaw_gnd_unwrapped += d;
                            l->yaw_gnd_rate = dt > 0.0f ? d / dt : 0.0f;
                        }
                        l->yaw_gnd_at = now;
                    }
                    l->gimbal = g;
                    l->have_gimbal = 1;
                    l->n_gimbal++;
                }
            }
        }
    }
}

void swlink_pump_rx(swlink_t *l) {
    /* The robot floods this socket with 1472 B type-2 H.264 packets: a bare
     * manage already streams video.  Draining is what keeps the flow-control
     * counters honest, so drain a bounded number per frame and let the rest
     * sit in the socket buffer rather than starving the input loop. */
    uint8_t buf[1600];
    for (int i = 0; i < 16; i++) {
        int n = rm3ds_udp_recv(buf, (int)sizeof buf);
        if (n <= 0)
            return;
        swv2_packet_t w;
        if (!swv2_parse(buf, n, &w))
            continue;
        l->n_rx++;
        l->last_rx_at = osGetTime();

        if (w.type == SWV2_T_R2P_STREAM) {
            if (w.link_id == l->link_id) {
                l->rx_stream = w.seq_field;
                l->have_rx_stream = 1;
                /* H.264 after the 12-byte reliable-style prefix: hand it to
                 * the sink when video is wanted; the drain happens either
                 * way, which is what keeps the flow-control honest. */
                if (l->video_sink && w.body && w.body_len > 12) {
                    l->video_sink(w.body + 12, w.body_len - 12, l->video_ctx);
                    l->n_video_bytes += w.body_len - 12;
                }
            }
            l->n_stream++;
            continue;
        }
        if (w.n_channels > 0) {
            l->n_robot_ch = w.n_channels;
            for (int k = 0; k < w.n_channels; k++)
                l->robot_ch[k] = w.ch[k];
        }
        if (l->state == SW_MANAGE) {
            l->state = SW_ACTIVE;
            l->retries = 0;
            l->last_ka_at = osGetTime();
            l->need_arm = 1; /* next tick: enable + subscribe, before sticks matter */
            slog(l, "session up link %04x", l->link_id);
        }
        walk_frames(l, w.frames, w.frames_len);
    }
}

void swlink_tick(swlink_t *l) {
    uint64_t now = osGetTime();

    switch (l->state) {
    case SW_MANAGE:
        if (now - l->last_manage_at >= MANAGE_RETRY_MS) {
            if (++l->retries >= 4) {
                l->state = SW_FAILSAFE;
                l->retries = 0;
                l->last_zero_at = now;
                slog(l, "no manage reply - robot not on 10607?");
                break;
            }
            reset_counters(l);
            send_manage(l);
        }
        break;

    case SW_ACTIVE:
        if (l->need_arm) {
            l->need_arm = 0;
            /* Order is the contract, not a style point: a cold-booted hdvt
             * answers 01/04 and does nothing until the 3f/09 write lands, so it
             * goes out before the stick stream has any effect, and the
             * subscription follows so the 48/08 readout starts flowing (NOTES/14
             * §1.9 -- manage, 3f/09, subscribe, sticks; nothing else is needed). */
            swlink_arm_actuation(l);
            swlink_subscribe(l);
        }
        if (now - l->last_ka_at >= KA_PERIOD_MS) {
            static const uint8_t KA[] = { 0x01, 0x01, 0x01 };
            send_frame(l, V2_CMD_TYPE_REQ, 0x3f, 0x04, KA, (int)sizeof KA);
            l->last_ka_at = now;
        }
        if (now - l->last_rx_at >= RX_TIMEOUT_MS) {
            l->state = SW_FAILSAFE;
            l->last_zero_at = now;
            slog(l, "rx silence - failsafe");
        }
        break;

    case SW_FAILSAFE:
        /* keep the session warm with the centred frame, and re-open the
         * robot-side session when it has clearly gone */
        if (now - l->last_manage_at >= FAILSAFE_RETRY_MS) {
            reset_counters(l);
            send_manage(l);
            l->state = SW_MANAGE;
        }
        break;

    case SW_IDLE:
    default:
        break;
    }
}

const char *swlink_state_name(const swlink_t *l) {
    switch (l->state) {
    case SW_IDLE: return "idle";
    case SW_MANAGE: return "manage";
    case SW_ACTIVE: return "ACTIVE";
    case SW_FAILSAFE: return "FAILSAFE";
    }
    return "?";
}

int swlink_is_active(const swlink_t *l) { return l->state == SW_ACTIVE; }

float swlink_translation_spread(const swlink_t *l) {
    float a = l->fmax[0] - l->fmin[0];
    float b = l->fmax[1] - l->fmin[1];
    if (l->n_data < 2)
        return 0.0f;
    return a > b ? a : b;
}
