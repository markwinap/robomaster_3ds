#include <string.h>
#include "commands.h"

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static int clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static int roundf_i(float v) { return (int)(v >= 0 ? v + 0.5f : v - 0.5f); }

void duml_cmd_init(duml_cmd_t *c, int cmd_set, int cmd_id) {
    c->cmd_set = (uint8_t)cmd_set;
    c->cmd_id = (uint8_t)cmd_id;
    c->receiver = -1;
    c->attri = ATTRI_ACK_ON_FINISH;
    c->payload_len = 0;
}

void duml_put_u8(duml_cmd_t *c, int v) {
    if (c->payload_len < DMUML_MAX_PAYLOAD)
        c->payload[c->payload_len++] = (uint8_t)(v & 0xff);
}
void duml_put_i16(duml_cmd_t *c, int v) {
    duml_put_u8(c, v);
    duml_put_u8(c, v >> 8);
}
void duml_put_u32(duml_cmd_t *c, uint32_t v) {
    duml_put_u8(c, (int)(v & 0xff));
    duml_put_u8(c, (int)((v >> 8) & 0xff));
    duml_put_u8(c, (int)((v >> 16) & 0xff));
    duml_put_u8(c, (int)((v >> 24) & 0xff));
}
void duml_put_f32(duml_cmd_t *c, float v) {
    uint8_t b[4];
    memcpy(b, &v, 4); /* both 3DS (armv7 LE) and host are little-endian */
    for (int i = 0; i < 4; i++) duml_put_u8(c, b[i]);
}
void duml_put_u64(duml_cmd_t *c, uint64_t v) {
    for (int i = 0; i < 8; i++) duml_put_u8(c, (int)((v >> (i * 8)) & 0xff));
}

/* ------------------------------------------------------------- session --- */

void duml_cmd_sdk_mode(duml_cmd_t *c, int enable) {
    duml_cmd_init(c, CS_RM, 0xd1);
    duml_put_u8(c, enable ? 1 : 0);
}

void duml_cmd_heartbeat(duml_cmd_t *c) {
    duml_cmd_init(c, CS_RM, 0xd5);
    c->attri = ATTRI_ACK_IMMEDIATE; /* live capture: attri 0x20 */
}

void duml_cmd_sdk_connection(duml_cmd_t *c, int connection, uint16_t port) {
    duml_cmd_init(c, CS_RM, 0xd4);
    duml_put_u8(c, 0); /* control, always 0 */
    duml_put_u8(c, 0); /* host, always 0 (packid is in the header) */
    duml_put_u8(c, connection);
    duml_put_u8(c, 0); /* protocol 0 = udp */
    for (int i = 0; i < 4; i++) duml_put_u8(c, 0); /* ip 0.0.0.0 = source addr */
    duml_put_i16(c, (int)port);
}

/* ------------------------------------------------------------ identity --- */

void duml_cmd_robot_mode_get(duml_cmd_t *c) { duml_cmd_init(c, CS_RM, 0x47); }

void duml_cmd_robot_mode_set(duml_cmd_t *c, int mode) {
    duml_cmd_init(c, CS_RM, 0x46);
    duml_put_u8(c, mode);
}

void duml_cmd_chassis_work_mode(duml_cmd_t *c, int mode) {
    duml_cmd_init(c, CS_RM, 0x19);
    c->receiver = PK_CHASSIS;
    duml_put_u8(c, mode);
}

/* ------------------------------------------------------------- chassis --- */

void duml_cmd_drive_speed(duml_cmd_t *c, float x, float y, float z_deg_s) {
    duml_cmd_init(c, CS_RM, 0x21);
    c->receiver = PK_CHASSIS;
    c->attri = 0x00; /* fire-and-forget, like DJI's own client */
    duml_put_f32(c, clampf(x, -3.5f, 3.5f));
    duml_put_f32(c, clampf(y, -3.5f, 3.5f));
    duml_put_f32(c, clampf(z_deg_s, -600.0f, 600.0f));
}

void duml_cmd_wheel_speed(duml_cmd_t *c, int w1, int w2, int w3, int w4) {
    duml_cmd_init(c, CS_RM, 0x20);
    c->receiver = PK_CHASSIS;
    int a = clampi(w1, -1000, 1000), b = clampi(w2, -1000, 1000);
    int d = clampi(w3, -1000, 1000), e = clampi(w4, -1000, 1000);
    duml_put_i16(c, a);
    duml_put_i16(c, -b); /* exactly one negation (NOTES/13 §5.2) */
    duml_put_i16(c, -d);
    duml_put_i16(c, e);
}

int duml_encode_vel_xy_max(float v) {
    return (int)(160.0f * clampf(v, 0.5f, 2.0f) - 70.0f);
}
int duml_encode_agl_omg_max(float w) { return (int)(clampf(w, 10.0f, 540.0f) * 10.0f); }

void duml_cmd_chassis_move(duml_cmd_t *c, int action_id, float x, float y,
                           float yaw_deg, float xy_speed, float z_speed,
                           int cancel) {
    duml_cmd_init(c, CS_RM, 0x25);
    c->receiver = PK_CHASSIS;
    duml_put_u8(c, action_id);
    duml_put_u8(c, (cancel ? 1 : 0) | (1 << 2)); /* push 5 Hz */
    duml_put_u8(c, 0); /* ctrl_mode constant */
    duml_put_u8(c, 0); /* axis_mode constant */
    duml_put_i16(c, roundf_i(clampf(x, -5, 5) * 100));
    duml_put_i16(c, roundf_i(clampf(y, -5, 5) * 100));
    duml_put_i16(c, roundf_i(clampf(yaw_deg, -180, 180) * 10));
    duml_put_u8(c, duml_encode_vel_xy_max(xy_speed));
    duml_put_i16(c, duml_encode_agl_omg_max(z_speed));
}

/* ------------------------------------------------------------- gimbal ---- */

void duml_cmd_gimbal_speed(duml_cmd_t *c, float yaw_dps, float pitch_dps) {
    duml_cmd_init(c, CS_GIMBAL, 0x0c);
    c->receiver = PK_GIMBAL;
    c->attri = 0x00; /* gen-A sends GIMBAL_EXT_CTRL_ACCEL with no ack */
    duml_put_i16(c, roundf_i(clampf(yaw_dps, -540, 540)));
    duml_put_i16(c, 0); /* roll */
    duml_put_i16(c, roundf_i(clampf(pitch_dps, -540, 540)));
    duml_put_u8(c, 0xdc); /* ctrl constant */
    duml_put_u8(c, 0);
}

void duml_cmd_gimbal_goto(duml_cmd_t *c, int action_id, int coordinate,
                          float yaw, float roll, float pitch, float speed,
                          int cancel) {
    duml_cmd_init(c, CS_RM, 0xb0);
    c->receiver = PK_GIMBAL;
    int valid = 0;
    if (1) valid |= 0b001; /* yaw */
    if (0) valid |= 0b010; /* roll: never commanded on the S1 */
    if (1) valid |= 0b100; /* pitch */
    int spd = roundf_i(clampf(speed, 0, 540));
    duml_put_u8(c, action_id);
    duml_put_u8(c, (cancel ? 1 : 0) | (1 << 2)); /* push 5 Hz */
    duml_put_u8(c, valid | (coordinate << 3));
    duml_put_i16(c, roundf_i(yaw * 10));
    duml_put_i16(c, roundf_i(roll * 10));
    duml_put_i16(c, roundf_i(pitch * 10));
    duml_put_i16(c, 0); /* error */
    duml_put_i16(c, spd);
    duml_put_i16(c, spd);
    duml_put_i16(c, spd);
}

void duml_cmd_gimbal_recenter(duml_cmd_t *c, int action_id, float speed,
                              int cancel) {
    duml_cmd_init(c, CS_RM, 0xb2);
    c->receiver = PK_GIMBAL;
    int spd = roundf_i(clampf(speed, 0, 540));
    duml_put_u8(c, action_id);
    duml_put_u8(c, (cancel ? 1 : 0) | (1 << 2));
    duml_put_u8(c, 0b111);
    duml_put_i16(c, spd);
    duml_put_i16(c, spd);
    duml_put_i16(c, spd);
}

void duml_cmd_gimbal_suspend(duml_cmd_t *c, int suspend) {
    duml_cmd_init(c, CS_GIMBAL, 0x0d);
    c->receiver = PK_GIMBAL;
    duml_put_i16(c, suspend ? 0x2ab5 : 0x7ef2);
}

/* ------------------------------------------------------------- shooter --- */

void duml_cmd_fire(duml_cmd_t *c, int type, int times) {
    duml_cmd_init(c, CS_RM, 0x51);
    c->receiver = PK_BLASTER; /* gun host — rm_module.py:338 */
    duml_put_u8(c, ((type ? 1 : 0) << 4) | (clampi(times, 1, 15) & 0x0f));
}

/* --------------------------------------------------------------- LEDs ---- */

void duml_cmd_system_led(duml_cmd_t *c, uint32_t comp_mask, int led_mask,
                         int effect, int r, int g, int b, int loop, int t1_ms,
                         int t2_ms) {
    duml_cmd_init(c, CS_RM, 0x33);
    duml_put_u32(c, comp_mask);
    duml_put_i16(c, led_mask);
    duml_put_u8(c, (0 << 4) | effect);
    duml_put_u8(c, r);
    duml_put_u8(c, g);
    duml_put_u8(c, b);
    duml_put_u8(c, loop);
    duml_put_i16(c, t1_ms);
    duml_put_i16(c, t2_ms);
}

void duml_cmd_gun_led(duml_cmd_t *c, int r, int g, int b, int effect) {
    duml_cmd_init(c, CS_RM, 0x55);
    duml_put_u8(c, (0 << 4) | effect);
    duml_put_u8(c, r);
    duml_put_u8(c, g);
    duml_put_u8(c, b);
    duml_put_u8(c, 1);
    duml_put_i16(c, 500);
    duml_put_i16(c, 500);
}

/* --------------------------------------------------------- virtual bus --- */

void duml_cmd_vbus_add_node(duml_cmd_t *c, uint8_t node_id) {
    duml_cmd_init(c, CS_VBUS, 0x01);
    duml_put_u8(c, node_id);
    duml_put_u32(c, 0x03000000u);
}

void duml_cmd_vbus_node_reset(duml_cmd_t *c, uint8_t node_id) {
    duml_cmd_init(c, CS_VBUS, 0x02);
    duml_put_u8(c, node_id);
}

void duml_cmd_vbus_subscribe(duml_cmd_t *c, uint8_t node_id, uint8_t msg_id,
                             uint8_t flags, uint64_t uuid, uint16_t freq_hz) {
    duml_cmd_init(c, CS_VBUS, 0x03);
    duml_put_u8(c, node_id);
    duml_put_u8(c, msg_id);
    duml_put_u8(c, flags);
    duml_put_u8(c, 0); /* sub_mode 0 = periodic */
    duml_put_u8(c, 1); /* sub_data_num — always 1 (NOTES/13 §8.1) */
    duml_put_u64(c, uuid);
    duml_put_i16(c, (int)freq_hz);
}

void duml_cmd_vbus_unsubscribe(duml_cmd_t *c, uint8_t node_id, uint8_t msg_id) {
    duml_cmd_init(c, CS_VBUS, 0x04);
    duml_put_u8(c, 0); /* sub_mode first — unlike 48/03 */
    duml_put_u8(c, node_id);
    duml_put_u8(c, msg_id);
}
