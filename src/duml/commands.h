/*
 * Payload builders for every command the driving station sends —
 * dji_robomaster_re NOTES/14 §6. All integers little-endian (the only
 * big-endian field in the protocol is the TOF distance, a telemetry subject).
 *
 * Port of robomaster_web packages/core/src/commands.ts. Every builder here is
 * pinned byte-for-byte against live-verified captures in tests/test_duml.c
 * (the same frames NOTES/13 §4-§8 quotes from tools/rm_move.py).
 */
#ifndef DMUML_COMMANDS_H
#define DMUML_COMMANDS_H

#include <stdint.h>
#include "addressing.h"

#define DMUML_MAX_PAYLOAD 64

typedef struct {
    uint8_t cmd_set, cmd_id;
    int receiver; /* suggested receiver; -1 = DMUML_TARGET_PACKID. The session
                   * rewrites to 0x09 on the stock network path — the proxy
                   * dispatches there; on the raw-bus bridge this is honoured
                   * verbatim (NOTES/13 §2.1). */
    uint8_t attri; /* ack policy: 0x40 correlate, 0x20 immediate, 0x00 none */
    int payload_len;
    uint8_t payload[DMUML_MAX_PAYLOAD];
} duml_cmd_t;

void duml_cmd_init(duml_cmd_t *c, int cmd_set, int cmd_id);

/* payload writers */
void duml_put_u8(duml_cmd_t *c, int v);
void duml_put_i16(duml_cmd_t *c, int v);
void duml_put_u32(duml_cmd_t *c, uint32_t v);
void duml_put_f32(duml_cmd_t *c, float v);
void duml_put_u64(duml_cmd_t *c, uint64_t v);

/* ------------------------------------------------------------- session --- */

/* 3f/d1 SDK_MODE_SET — hard prerequisite for actuation on hardware. */
void duml_cmd_sdk_mode(duml_cmd_t *c, int enable);

/* 3f/d5 HEARTBEAT — send at 1 Hz; 3 s of silence kills the session. */
void duml_cmd_heartbeat(duml_cmd_t *c);

/* 3f/d4 SET_SDK_CONNECTION — sent to proxy port 30030 from the real socket.
 * connection: 0 WiFi AP, 1 WiFi STA, 2 RNDIS. port: our bound listen port
 * (10100-10500). */
void duml_cmd_sdk_connection(duml_cmd_t *c, int connection, uint16_t port);

/* ------------------------------------------------------------ identity --- */

/* 3f/46/47 robot work mode: 0 free, 1 gimbal-lead, 2 chassis-lead. */
void duml_cmd_robot_mode_get(duml_cmd_t *c);
void duml_cmd_robot_mode_set(duml_cmd_t *c, int mode);

/* 3f/19 RM_WORK_MODE_SET (chassis host) — the FC silently drops 3f/20/21
 * drive frames unless the chassis is in SDK work mode (1). */
void duml_cmd_chassis_work_mode(duml_cmd_t *c, int mode);

/* ------------------------------------------------------------- chassis --- */

/* 3f/21 SPEED_SET — x,y m/s ±3.5 (fwd +, left +), z DEG/s ±600 (CCW +).
 * Fire-and-forget: DJI's own client sends attri 0x00 and awaits no ack. */
void duml_cmd_drive_speed(duml_cmd_t *c, float x, float y, float z_deg_s);

/* 3f/20 WHEEL_SPEED_SET — rpm ±1000, order RF, LF, LR, RR. The wire packing
 * negates w2/w3 exactly once (user convention: all positive = forward). */
void duml_cmd_wheel_speed(duml_cmd_t *c, int w1, int w2, int w3, int w4);

/* Affine speed caps for 3f/25 — the most commonly botched fields (§6.7). */
int duml_encode_vel_xy_max(float v); /* int(160*v - 70), v in [0.5,2] m/s */
int duml_encode_agl_omg_max(float w); /* int(10*w), w in [10,540] deg/s */

/* 3f/25 POSITION_SET (action). pos metres ±5.0, yawDeg ±180. */
void duml_cmd_chassis_move(duml_cmd_t *c, int action_id, float x, float y,
                           float yaw_deg, float xy_speed, float z_speed,
                           int cancel);

/* ------------------------------------------------------------- gimbal ---- */

/* 04/0c GIMBAL_EXT_CTRL_ACCEL — direct turret velocity control. i16 deg/s +
 * u8 ctrl constant 0xdc. */
void duml_cmd_gimbal_speed(duml_cmd_t *c, float yaw_dps, float pitch_dps);

/* 3f/b0 GIMBAL_DEGREE_SET (action). coordinate: 4 YCPN absolute (verified),
 * 1 CUR relative, 3 proto default. Angles degrees, sent as 0.1° ints.
 * yaw ±250 absolute, pitch [-20,35] absolute. */
void duml_cmd_gimbal_goto(duml_cmd_t *c, int action_id, int coordinate,
                          float yaw, float roll, float pitch, float speed,
                          int cancel);

/* 3f/b2 GIMBAL_RESET_POSITION (action). */
void duml_cmd_gimbal_recenter(duml_cmd_t *c, int action_id, float speed,
                              int cancel);

/* 04/0d GIMBAL_SUSPEND_RESUME — magic values are the whole API. */
void duml_cmd_gimbal_suspend(duml_cmd_t *c, int suspend);

/* ------------------------------------------------------------- shooter --- */

/* 3f/51 SHOOT_CMD — type 0 gel/water, 1 IR; times 1-15. */
void duml_cmd_fire(duml_cmd_t *c, int type, int times);

/* --------------------------------------------------------------- LEDs ---- */

/* 3f/33 SYSTEM_LED_SET — one opcode for every RGB LED on the robot.
 * comp_mask bits 0-5 (0x3f = all); effect 0 off,1 on,2 pulse,3 flash,
 * 4 breath, 5 scrolling. */
void duml_cmd_system_led(duml_cmd_t *c, uint32_t comp_mask, int led_mask,
                         int effect, int r, int g, int b, int loop, int t1_ms,
                         int t2_ms);

/* 3f/55 GUN_LED_SET. */
void duml_cmd_gun_led(duml_cmd_t *c, int r, int g, int b, int effect);

/* --------------------------------------------------------- virtual bus --- */

/* 48/01 VBUS_ADD_NODE — pins the push endpoint to this datagram's source. */
void duml_cmd_vbus_add_node(duml_cmd_t *c, uint8_t node_id);

/* 48/02 VBUS_NODE_RESET — tears down the whole session. */
void duml_cmd_vbus_node_reset(duml_cmd_t *c, uint8_t node_id);

/* 48/03 VBUS_ADD_MSG (subscribe). Exactly ONE uuid per request with a fresh
 * msg_id — extra uuids are silently dropped by both server ends. flags:
 * bit0 timestamp, bit1 stop_when_disconnect. */
void duml_cmd_vbus_subscribe(duml_cmd_t *c, uint8_t node_id, uint8_t msg_id,
                             uint8_t flags, uint64_t uuid, uint16_t freq_hz);

/* 48/04 VBUS_DEL_MSG — note: starts with sub_mode, unlike 48/03. */
void duml_cmd_vbus_unsubscribe(duml_cmd_t *c, uint8_t node_id, uint8_t msg_id);

#endif /* DMUML_COMMANDS_H */
