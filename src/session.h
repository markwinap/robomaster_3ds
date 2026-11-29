/*
 * Session state machine — C port of robomaster_web packages/gateway/src/
 * robot.ts RobotLink. Non-blocking: main loop calls session_tick() at ~60 Hz
 * and session_pump_rx() to drain the socket.
 *
 * Connect sequence (hardware-verified, NOTES/13 §2/§8):
 *   3f/d4 (proxy port only) -> 48/01 add_node -> 3f/d1 sdk_mode ->
 *   3f/19 chassis work mode (raw bus only — the 3DS always rides the bridge)
 *   -> per-subject 48/04 delete then 48/03 subscribe -> ACTIVE.
 *
 * Safety model:
 *   - 1 Hz heartbeat (3f/d5); 3 s of silence kills the robot-side session
 *   - any RX silence > 3 s in ACTIVE drops to FAILSAFE: explicit zero
 *     velocity + zero gimbal speed, then full reconnect
 *   - drive/gimbal velocity commands are fire-and-forget keepalives the
 *     caller must refresh at 10-20 Hz (session_keepalive does this)
 */
#ifndef RM3DS_SESSION_H
#define RM3DS_SESSION_H

#include <stdint.h>
#include "duml/frame.h"
#include "duml/commands.h"
#include "duml/telemetry.h"

typedef enum {
    ST_IDLE,        /* not connected, START connects */
    ST_OPEN,        /* udp bound */
    ST_D4,          /* awaiting 3f/d4 ack */
    ST_ADDNODE,     /* awaiting 48/01 ack */
    ST_SDKMODE,     /* awaiting 3f/d1 ack */
    ST_WORKMODE,    /* awaiting 3f/19 ack (best effort) */
    ST_SUBSCRIBE,   /* walking the subject list */
    ST_ACTIVE,      /* driving */
    ST_FAILSAFE,    /* zeroed; retrying link */
} session_state_t;

#define SESSION_LOG_LINES 6

typedef struct {
    session_state_t state;
    char robot_ip[16];

    uint16_t seq;          /* 10000..20000 like the reference client */
    uint8_t msg_id;        /* allocates 20..255 */
    uint8_t sub_msg[10];   /* msg_id per T_* index, 0 = none */
    uint8_t action_id;     /* 1..255, fresh per action command */

    /* single outstanding request (connect steps are strictly sequential) */
    int pend_seq;          /* -1 = none */
    uint64_t pend_deadline;
    int pend_step;         /* state we advance to on ack */

    uint64_t last_hb_at;
    uint64_t last_rx_at;   /* any frame (ack or push) */
    uint64_t last_zero_at; /* last explicit zero keepalive */

    int sub_cursor;
    int retries;

    duml_telemetry_t tel;

    char log[SESSION_LOG_LINES][72];
    int log_head;

    /* gimbal return-center latch from gimbalPos flags bit 2 — while set,
     * 3f/b0 acks retcode 0 and moves nothing (NOTES/13 §2.3) */
    int return_center;
} session_t;

void session_init(session_t *s, const char *robot_ip);
void session_start(session_t *s);   /* begin connect (START button) */
void session_stop(session_t *s);    /* clean teardown (48/02 node reset) */

/* Drive the state machine + 1 Hz heartbeat. Call every frame. */
void session_tick(session_t *s);

/* Drain the UDP socket, deframe, dispatch acks/pushes. Call every frame. */
void session_pump_rx(session_t *s);

/* Send one command. fire=0x00 fire-and-forget; otherwise the builder's
 * attri is used and the frame becomes the single pending request.
 * Receiver rewrite per NOTES/13 §2.1: bridge path honours device receivers. */
void session_send(session_t *s, const duml_cmd_t *c, int fire);

/* Velocity keepalives — call at >=10 Hz while driving; sends zeros when
 * inputs are idle (the robot's own 3 s watchdog is the backstop, not us). */
void session_keepalive(session_t *s, float vx, float vy, float wz_dps,
                       float gimbal_yaw_dps, float gimbal_pitch_dps);

/* One fresh action_id per gimbal task command (b0/b2). */
int session_next_action_id(session_t *s);

const char *session_state_name(const session_t *s);
int session_is_active(const session_t *s);

#endif /* RM3DS_SESSION_H */
