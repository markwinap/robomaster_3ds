/*
 * Host-side test harness: compiles the exact C codec the 3DS uses and pins
 * every command byte-for-byte against golden frames produced by
 * dji_robomaster_re/tools/duml_codec.py (the reference codec extracted from
 * DJI's own /data/dji_scratch/src/robomaster sources).
 *
 * Build & run:  make -C tests test   (or: cc -I src test_duml.c src/duml sources
 *               and run the resulting binary)
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "duml/crc.h"
#include "duml/frame.h"
#include "duml/commands.h"
#include "duml/telemetry.h"
#include "golden.h"

static int failures;

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (!(cond)) {                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);     \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
            failures++;                                     \
        }                                                   \
    } while (0)

static void check_frame(const char *name, const duml_cmd_t *c, uint16_t seq,
                        const uint8_t *golden, int glen) {
    duml_frame_t f;
    f.sender = DMUML_CLIENT_PACKID;
    f.receiver = c->receiver >= 0 ? (uint8_t)c->receiver : DMUML_TARGET_PACKID;
    f.seq = seq;
    f.attri = c->attri;
    f.cmd_set = c->cmd_set;
    f.cmd_id = c->cmd_id;
    f.payload = c->payload;
    f.payload_len = c->payload_len;

    uint8_t out[DMUML_MAX_FRAME];
    int n = duml_encode(&f, out, (int)sizeof(out));
    CHECK(n == glen, "%s: len %d != %d", name, n, glen);
    if (n == glen)
        CHECK(memcmp(out, golden, (size_t)glen) == 0, "%s: bytes differ\n  got:  %02x...\n  want: %02x...",
              name, out[0], golden[0]);

    /* decode round-trip */
    duml_frame_t d;
    int used = duml_decode(golden, glen, &d);
    CHECK(used == glen, "%s: decode consumed %d", name, used);
    CHECK(d.sender == f.sender && d.receiver == f.receiver && d.seq == seq,
          "%s: decode addressing", name);
    CHECK(d.cmd_set == f.cmd_set && d.cmd_id == f.cmd_id && d.attri == f.attri,
          "%s: decode opcode", name);
    CHECK(d.payload_len == f.payload_len &&
              (f.payload_len == 0 || memcmp(d.payload, f.payload, (size_t)f.payload_len) == 0),
          "%s: decode payload", name);
    if (failures == 0) printf("  ok %s\n", name);
}

int main(void) {
    duml_cmd_t c;

    printf("== CRC self-test (vs DJI tables, NOTES/14 §2) ==\n");
    /* the empty-body heartbeat header crc8 over 55 0d 04 is 0x33 (golden) */
    CHECK(duml_crc8((const uint8_t *)g_heartbeat_frame, 3) == g_heartbeat_frame[3], "crc8 header");
    /* crc16 over everything before the trailer must equal the golden trailer */
    CHECK(duml_crc16(g_heartbeat_frame, (int)sizeof(g_heartbeat_frame) - 2) ==
              (uint16_t)(g_heartbeat_frame[sizeof(g_heartbeat_frame) - 2] |
                         (g_heartbeat_frame[sizeof(g_heartbeat_frame) - 1] << 8)),
          "crc16 heartbeat");

    printf("== golden frames (duml_codec.py reference) ==\n");
    duml_cmd_sdk_connection(&c, 1, 10100);
    check_frame("sdk_connection", &c, 10001, g_sdk_connection_frame, (int)sizeof(g_sdk_connection_frame));
    duml_cmd_heartbeat(&c);
    check_frame("heartbeat", &c, 10002, g_heartbeat_frame, (int)sizeof(g_heartbeat_frame));
    duml_cmd_sdk_mode(&c, 1);
    check_frame("sdk_mode_on", &c, 10003, g_sdk_mode_on_frame, (int)sizeof(g_sdk_mode_on_frame));
    duml_cmd_chassis_work_mode(&c, 1);
    check_frame("chassis_work_mode", &c, 10004, g_chassis_work_mode_frame, (int)sizeof(g_chassis_work_mode_frame));
    duml_cmd_drive_speed(&c, 1.2f, -0.5f, 90.0f);
    check_frame("drive_speed", &c, 10005, g_drive_speed_frame, (int)sizeof(g_drive_speed_frame));
    duml_cmd_drive_speed(&c, 0, 0, 0);
    check_frame("drive_zero", &c, 10006, g_drive_zero_frame, (int)sizeof(g_drive_zero_frame));
    duml_cmd_wheel_speed(&c, 300, 300, 300, 300);
    check_frame("wheel_speed", &c, 10007, g_wheel_speed_frame, (int)sizeof(g_wheel_speed_frame));
    duml_cmd_gimbal_speed(&c, -60, 30);
    check_frame("gimbal_speed", &c, 10008, g_gimbal_speed_frame, (int)sizeof(g_gimbal_speed_frame));
    duml_cmd_gimbal_goto(&c, 7, 4, 45.0f, 0.0f, -12.0f, 180.0f, 0);
    check_frame("gimbal_goto", &c, 10009, g_gimbal_goto_frame, (int)sizeof(g_gimbal_goto_frame));
    duml_cmd_gimbal_recenter(&c, 8, 180.0f, 0);
    check_frame("gimbal_recenter", &c, 10010, g_gimbal_recenter_frame, (int)sizeof(g_gimbal_recenter_frame));
    duml_cmd_gimbal_suspend(&c, 1);
    check_frame("gimbal_suspend", &c, 10011, g_gimbal_suspend_frame, (int)sizeof(g_gimbal_suspend_frame));
    duml_cmd_fire(&c, 0, 3);
    check_frame("fire_gel", &c, 10012, g_fire_gel_frame, (int)sizeof(g_fire_gel_frame));
    duml_cmd_fire(&c, 1, 1);
    check_frame("fire_ir", &c, 10013, g_fire_ir_frame, (int)sizeof(g_fire_ir_frame));
    duml_cmd_system_led(&c, 0x3f, 0x0f, 1, 255, 0, 128, 1, 500, 500);
    check_frame("system_led", &c, 10014, g_system_led_frame, (int)sizeof(g_system_led_frame));
    duml_cmd_gun_led(&c, 10, 20, 30, 2);
    check_frame("gun_led", &c, 10015, g_gun_led_frame, (int)sizeof(g_gun_led_frame));
    duml_cmd_vbus_add_node(&c, 0xc9);
    check_frame("vbus_add_node", &c, 10016, g_vbus_add_node_frame, (int)sizeof(g_vbus_add_node_frame));
    duml_cmd_vbus_node_reset(&c, 0xc9);
    check_frame("vbus_node_reset", &c, 10017, g_vbus_node_reset_frame, (int)sizeof(g_vbus_node_reset_frame));
    duml_cmd_vbus_subscribe(&c, 0xc9, 20, 0x02, SUBJ_VELOCITY, 10);
    check_frame("vbus_subscribe", &c, 10018, g_vbus_subscribe_frame, (int)sizeof(g_vbus_subscribe_frame));
    duml_cmd_vbus_unsubscribe(&c, 0xc9, 20);
    check_frame("vbus_unsubscribe", &c, 10019, g_vbus_unsubscribe_frame, (int)sizeof(g_vbus_unsubscribe_frame));

    printf("== decode resync over junk (NOTES/13 §3) ==\n");
    {
        uint8_t stream[64];
        int n = 0;
        stream[n++] = 0x00; stream[n++] = 0x13; stream[n++] = 0x37; /* junk */
        memcpy(stream + n, g_heartbeat_frame, sizeof(g_heartbeat_frame));
        n += (int)sizeof(g_heartbeat_frame);
        int off = 0, found = 0;
        while (off < n) {
            duml_frame_t d;
            int used = duml_decode(stream + off, n - off, &d);
            if (used <= 0) { off++; continue; }
            if (d.cmd_set == CS_RM && d.cmd_id == 0xd5) found++;
            off += used;
        }
        CHECK(found == 1, "resync found %d heartbeats", found);
    }

    printf("== telemetry parsers (NOTES/14 §7 layouts) ==\n");
    {
        duml_telemetry_t tel;
        memset(&tel, 0, sizeof(tel));
        uint8_t body[36];
        /* velocity: six f32 */
        float vs[6] = { 0, 0, 1.5f, 0.25f, -0.5f, 0.0f };
        memcpy(body, vs, 24);
        CHECK(duml_parse_subject(T_VELOCITY, body, 24, &tel) == 0, "velocity parse");
        CHECK(tel.velocity.vbx == 0.25f && tel.velocity.vby == -0.5f, "velocity fields");
        /* battery: u16 adc, i16 temp, i32 mA, u8 % */
        uint8_t bat[9] = { 0x10, 0x27, 0x0e, 0x00, 0x88, 0x13, 0x00, 0x00, 0x4b };
        CHECK(duml_parse_subject(T_BATTERY, bat, 9, &tel) == 0, "battery parse");
        CHECK(tel.battery.adc == 0x2710 && tel.battery.temperature == 14 &&
                  tel.battery.current == 5000 && tel.battery.percent == 75,
              "battery fields");
        /* gimbal pos: 4xi16/10 + flags */
        uint8_t gp[9] = { 0x2c, 0x01, 0x88, 0xff, 0xc8, 0x00, 0x22, 0xff, 0x05 };
        CHECK(duml_parse_subject(T_GIMBAL_POS, gp, 9, &tel) == 0, "gimbalPos parse");
        CHECK(fabsf(tel.gimbalPos.yaw - 20.0f) < 1e-4f &&
                  fabsf(tel.gimbalPos.pitch + 22.2f) < 1e-4f &&
                  fabsf(tel.gimbalPos.yawGround - 30.0f) < 1e-4f &&
                  tel.gimbalPos.returnCenter == 1,
              "gimbalPos fields");
        /* tof: 4 x (cmdId, direct, flag, be16 mm) — the only BE field */
        uint8_t tof[20] = { 0, 0, 0, 0x01, 0x2c, 0, 0, 0, 0x00, 0x00, 0, 0, 0, 0x00, 0x00, 0, 0, 0, 0x00, 0x00 };
        CHECK(duml_parse_subject(T_TOF, tof, 20, &tel) == 0, "tof parse");
        CHECK(tel.tof[0].distanceMm == 300, "tof big-endian distance");
        /* short body must be rejected, not read OOB */
        CHECK(duml_parse_subject(T_ESC, body, 12, &tel) == -1, "esc short body rejected");
    }

    printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASS", failures);
    return failures ? 1 : 0;
}
