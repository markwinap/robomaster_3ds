#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <3ds.h>
#include "session.h"
#include "net.h"
#include "duml/addressing.h"

/* subscription plan: subject index -> Hz (mirrors the portal defaults) */
static const int SUB_HZ[10] = {
    10, /* velocity */
    5,  /* position */
    10, /* attitude */
    10, /* imu */
    1,  /* battery */
    10, /* esc */
    1,  /* chassisMode */
    10, /* gimbalPos */
    10, /* tof */
    1,  /* saStatus */
};

static void slog(session_t *s, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s->log[s->log_head], 72, fmt, ap);
    va_end(ap);
    s->log_head = (s->log_head + 1) % SESSION_LOG_LINES;
}

void session_init(session_t *s, const char *robot_ip) {
    memset(s, 0, sizeof(*s));
    s->state = ST_IDLE;
    snprintf(s->robot_ip, sizeof(s->robot_ip), "%s", robot_ip);
    s->seq = 10000;
    s->msg_id = 19;
    s->pend_seq = -1;
}

void session_start(session_t *s) {
    if (s->state != ST_IDLE && s->state != ST_FAILSAFE) return;
    if (rm3ds_udp_open(s->robot_ip, RM3DS_CLIENT_PORT) != 0) {
        slog(s, "udp bind failed");
        return;
    }
    s->state = ST_OPEN;
    s->retries = 0;
    s->last_rx_at = osGetTime();
    slog(s, "connecting %s", s->robot_ip);
}

void session_stop(session_t *s) {
    if (s->state >= ST_ADDNODE && s->state <= ST_ACTIVE) {
        duml_cmd_t c;
        duml_cmd_vbus_node_reset(&c, DMUML_CLIENT_PACKID);
        session_send(s, &c, 1);
        duml_cmd_sdk_mode(&c, 0);
        session_send(s, &c, 1);
    }
    rm3ds_udp_close();
    s->state = ST_IDLE;
    s->pend_seq = -1;
    slog(s, "session closed");
}

static uint16_t next_seq(session_t *s) {
    uint16_t v = s->seq;
    s->seq = s->seq >= 20000 ? 10000 : s->seq + 1;
    return v;
}

static uint8_t next_msg_id(session_t *s) {
    s->msg_id = s->msg_id >= 255 ? 20 : s->msg_id + 1;
    return s->msg_id;
}

int session_next_action_id(session_t *s) {
    s->action_id = s->action_id >= 255 ? 1 : s->action_id + 1;
    return s->action_id;
}

void session_send(session_t *s, const duml_cmd_t *c, int fire) {
    duml_frame_t f;
    f.sender = DMUML_CLIENT_PACKID;
    /* Bridge path = raw bus: the FC dispatches on the receiver byte, so the
     * builder's device receiver is honoured verbatim (NOTES/13 §2.1). */
    f.receiver = c->receiver >= 0 ? (uint8_t)c->receiver : DMUML_TARGET_PACKID;
    f.seq = next_seq(s);
    f.attri = fire ? 0x00 : c->attri;
    f.cmd_set = c->cmd_set;
    f.cmd_id = c->cmd_id;
    f.payload = c->payload;
    f.payload_len = c->payload_len;

    uint8_t buf[DMUML_MAX_FRAME];
    int n = duml_encode(&f, buf, (int)sizeof(buf));
    if (n <= 0) return;
    int port = (c->cmd_set == CS_RM && c->cmd_id == 0xd4) ? RM3DS_PROXY_PORT : RM3DS_CMD_PORT;
    rm3ds_udp_send(port, buf, n);

    if (!fire) {
        s->pend_seq = f.seq;
        s->pend_deadline = osGetTime() + 1500;
        s->pend_step = (int)s->state;
    }
}

/* ---- connect-step completion, retcodes per NOTES/13 §8 ------------------ */

static void advance_to(session_t *s, session_state_t st) {
    s->state = st;
    s->pend_seq = -1;
    s->retries = 0;
}

static int retcode_ok(const duml_frame_t *f) {
    /* 48/01 and 48/03 accept 0x00 and 0x50; everything else wants 0x00 */
    if (f->payload_len < 1) return 1;
    uint8_t rc = f->payload[0];
    if (rc == 0) return 1;
    if ((f->cmd_set == CS_VBUS) && rc == 0x50) return 1;
    return 0;
}

static void begin_subscribes(session_t *s) {
    s->sub_cursor = 0;
    advance_to(s, ST_SUBSCRIBE);
}

static void send_next_subscribe(session_t *s) {
    while (s->sub_cursor < 10 && SUB_HZ[s->sub_cursor] == 0) s->sub_cursor++;
    if (s->sub_cursor >= 10) {
        advance_to(s, ST_ACTIVE);
        s->last_hb_at = osGetTime();
        slog(s, "session active");
        return;
    }
    int idx = s->sub_cursor;
    uint8_t id = next_msg_id(s);
    s->sub_msg[idx] = id;
    duml_cmd_t c;
    /* subscriptions outlive the link on the raw bus: delete first (retcode
     * 0x05 back means it was free), then subscribe — same transport, in order */
    duml_cmd_vbus_unsubscribe(&c, DMUML_CLIENT_PACKID, id);
    session_send(s, &c, 1);
    duml_cmd_vbus_subscribe(&c, DMUML_CLIENT_PACKID, id, 0x02 /* stop when disconnect */,
                            duml_subject_uuid(idx), (uint16_t)SUB_HZ[idx]);
    session_send(s, &c, 0);
}

static void on_ack(session_t *s, const duml_frame_t *f) {
    switch ((session_state_t)s->pend_step) {
    case ST_D4: {
        uint8_t state = f->payload_len >= 2 ? f->payload[1] : 0;
        if (state == 1) { slog(s, "3f/d4 rejected: service busy"); break; }
        slog(s, "3f/d4 accepted");
        advance_to(s, ST_ADDNODE);
        duml_cmd_t c;
        duml_cmd_vbus_add_node(&c, DMUML_CLIENT_PACKID);
        session_send(s, &c, 0);
        break;
    }
    case ST_ADDNODE:
        if (!retcode_ok(f)) { slog(s, "48/01 retcode %02x", f->payload[0]); break; }
        slog(s, "48/01 node registered");
        advance_to(s, ST_SDKMODE);
        duml_cmd_t c;
        duml_cmd_sdk_mode(&c, 1);
        session_send(s, &c, 0);
        break;
    case ST_SDKMODE:
        if (!retcode_ok(f)) { slog(s, "3f/d1 retcode %02x", f->payload[0]); break; }
        advance_to(s, ST_WORKMODE);
        /* raw-bus path needs chassis SDK work mode before any drive frame */
        duml_cmd_chassis_work_mode(&c, 1);
        session_send(s, &c, 0);
        break;
    case ST_WORKMODE:
        if (!retcode_ok(f)) slog(s, "3f/19 retcode %02x", f->payload[0]);
        begin_subscribes(s);
        break;
    case ST_SUBSCRIBE:
        if (!retcode_ok(f))
            slog(s, "subscribe %d rejected rc %02x", s->sub_cursor, f->payload[0]);
        s->sub_cursor++;
        send_next_subscribe(s);
        break;
    default:
        break; /* stray ack in ACTIVE: ignore */
    }
}

void session_pump_rx(session_t *s) {
    uint8_t buf[2048];
    int n = rm3ds_udp_recv(buf, (int)sizeof(buf));
    if (n <= 0) return;
    int off = 0;
    while (off < n) {
        duml_frame_t f;
        int used = duml_decode(buf + off, n - off, &f);
        if (used <= 0) { off += 1; continue; } /* hunt next SOF */
        off += used;
        s->last_rx_at = osGetTime();
        if (duml_is_ack(&f)) {
            if (s->pend_seq >= 0 && f.seq == (uint16_t)s->pend_seq) on_ack(s, &f);
            continue;
        }
        /* pushes */
        if (f.cmd_set == CS_VBUS && f.cmd_id == 0x08 && f.payload_len >= 3) {
            uint8_t msg_id = f.payload[1];
            for (int i = 0; i < 10; i++) {
                if (s->sub_msg[i] == msg_id) {
                    duml_parse_subject(i, f.payload + 2, f.payload_len - 2, &s->tel);
                    if (i == T_GIMBAL_POS) s->return_center = s->tel.gimbalPos.returnCenter;
                    break;
                }
            }
        }
    }
}

void session_tick(session_t *s) {
    uint64_t now = osGetTime();

    /* ack timeout with bounded retries, then failsafe */
    if (s->pend_seq >= 0 && now > s->pend_deadline) {
        s->pend_seq = -1;
        if (++s->retries >= 3) {
            slog(s, "link lost in %s", session_state_name(s));
            s->state = ST_FAILSAFE;
            s->retries = 0;
            s->last_zero_at = now;
        } else {
            /* retry the current step by re-entering it */
            switch (s->state) {
            case ST_D4: {
                duml_cmd_t c;
                duml_cmd_sdk_connection(&c, 1 /* WiFi STA */, RM3DS_CLIENT_PORT);
                session_send(s, &c, 0);
                break;
            }
            case ST_ADDNODE: {
                duml_cmd_t c;
                duml_cmd_vbus_add_node(&c, DMUML_CLIENT_PACKID);
                session_send(s, &c, 0);
                break;
            }
            case ST_SDKMODE: {
                duml_cmd_t c;
                duml_cmd_sdk_mode(&c, 1);
                session_send(s, &c, 0);
                break;
            }
            case ST_WORKMODE: {
                duml_cmd_t c;
                duml_cmd_chassis_work_mode(&c, 1);
                session_send(s, &c, 0);
                break;
            }
            case ST_SUBSCRIBE: send_next_subscribe(s); break;
            default: break;
            }
        }
    }

    switch (s->state) {
    case ST_OPEN: {
        advance_to(s, ST_D4);
        duml_cmd_t c;
        duml_cmd_sdk_connection(&c, 1 /* WiFi STA */, RM3DS_CLIENT_PORT);
        session_send(s, &c, 0);
        break;
    }
    case ST_ACTIVE: {
        if (now - s->last_hb_at >= 1000) {
            duml_cmd_t c;
            duml_cmd_heartbeat(&c);
            session_send(s, &c, 1);
            s->last_hb_at = now;
        }
        if (now - s->last_rx_at >= 3000) {
            /* robot-side session is gone (3 s heartbeat window) */
            duml_cmd_t c;
            duml_cmd_drive_speed(&c, 0, 0, 0);
            session_send(s, &c, 1);
            duml_cmd_gimbal_speed(&c, 0, 0);
            session_send(s, &c, 1);
            slog(s, "RX silence: failsafe zeroed");
            s->state = ST_FAILSAFE;
            s->last_zero_at = now;
        }
        break;
    }
    case ST_FAILSAFE:
        /* back off 2 s, then re-open the UDP socket and walk the sequence */
        if (now - s->last_zero_at >= 2000) {
            s->last_zero_at = now;
            rm3ds_udp_close();
            session_start(s);
        }
        break;
    default:
        break;
    }
}

void session_keepalive(session_t *s, float vx, float vy, float wz,
                       float gy, float gp) {
    if (s->state != ST_ACTIVE) return;
    uint64_t now = osGetTime();
    if (now - s->last_zero_at < 66) return; /* ~15 Hz */
    s->last_zero_at = now;
    duml_cmd_t c;
    duml_cmd_drive_speed(&c, vx, vy, wz);
    session_send(s, &c, 1);
    duml_cmd_gimbal_speed(&c, gy, gp);
    session_send(s, &c, 1);
}

const char *session_state_name(const session_t *s) {
    switch (s->state) {
    case ST_IDLE: return "idle";
    case ST_OPEN: return "open";
    case ST_D4: return "handshake";
    case ST_ADDNODE: return "add_node";
    case ST_SDKMODE: return "sdk_mode";
    case ST_WORKMODE: return "work_mode";
    case ST_SUBSCRIBE: return "subscribe";
    case ST_ACTIVE: return "ACTIVE";
    case ST_FAILSAFE: return "FAILSAFE";
    }
    return "?";
}

int session_is_active(const session_t *s) { return s->state == ST_ACTIVE; }
