/*
 * robomaster_3ds — DJI RoboMaster S1 driving station on Nintendo 3DS.
 *
 * Top screen: telemetry HUD. Bottom screen: control legend + session log.
 * Circle pad drives, C stick (or D-pad on old 3DS) aims the turret.
 *
 * Transport: WiFi UDP to the on-robot DUML bus bridge
 * (robomaster_web/tools/duml_bus_bridge.py, UDP 20020/30030). The network
 * must already be saved in system settings: either join the robot's AP
 * (robot at 192.168.2.1) or a LAN where the bridge runs.
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <3ds.h>
#include <citro2d.h>

#include "net.h"
#include "session.h"
#include "duml/addressing.h"
#include "duml/commands.h"

/* Robot address presets. SELECT cycles. Edit LAN_IP for your network. */
#define AP_IP   "192.168.2.1"   /* robot's own access point */
#define LAN_IP  "192.168.1.100" /* host running duml_bus_bridge.py on your LAN */

#define TOP_W 400
#define TOP_H 240
#define BOT_W 320
#define BOT_H 240

#define DEADZONE 30
#define DRIVE_MAX 1.5f   /* m/s at full stick (spec allows 3.5) */
#define TURN_MAX 150.0f  /* deg/s yaw */
#define AIM_MAX  120.0f  /* turret deg/s */

static session_t sess;
static C2D_TextBuf gbuf;
static C3D_RenderTarget *scr_top, *scr_bottom;

static float deadzone(float v) {
    return (v > -DEADZONE && v < DEADZONE) ? 0.0f : v;
}

/* map circle/cstick [-155..155] to [-1..1] with deadzone */
static float stick_norm(s16 v) {
    float f = deadzone((float)v) / 155.0f;
    if (f > 1.0f) f = 1.0f;
    if (f < -1.0f) f = -1.0f;
    return f;
}

static void draw_text(float x, float y, float scale, u32 color, const char *fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    C2D_Text t;
    memset(&t, 0, sizeof(t));
    if (!C2D_TextParse(&t, gbuf, buf)) return;
    C2D_TextOptimize(&t);
    C2D_DrawText(&t, C2D_WithColor, x, y, 0.0f, scale, scale, color);
}

static void render_top(void) {
    const duml_telemetry_t *t = &sess.tel;
    u32 white = C2D_Color32(235, 235, 235, 255);
    u32 dim = C2D_Color32(150, 150, 150, 255);
    u32 good = C2D_Color32(80, 220, 120, 255);
    u32 bad = C2D_Color32(240, 90, 90, 255);
    u32 warn = C2D_Color32(240, 200, 80, 255);

    u64 now = osGetTime();
    u64 rx_age = now - sess.last_rx_at;

    draw_text(4, 2, 0.42f, session_is_active(&sess) ? good : (sess.state == ST_IDLE ? dim : warn),
              "S1 %s  %s  rx %llums", sess.robot_ip, session_state_name(&sess),
              (unsigned long long)rx_age);

    float y = 18;
    if (t->seen & (1u << T_BATTERY))
        draw_text(4, y, 0.42f, t->battery.percent < 20 ? bad : white,
                  "BAT %3u%%  %+5d mA  %2d C", t->battery.percent,
                  t->battery.current, t->battery.temperature / 10);
    else
        draw_text(4, y, 0.42f, dim, "BAT --");
    y += 15;
    if (t->seen & (1u << T_VELOCITY))
        draw_text(4, y, 0.42f, white, "VEL  x %+5.2f  y %+5.2f  w %+6.1f",
                  t->velocity.vbx, t->velocity.vby, t->velocity.vgz);
    else
        draw_text(4, y, 0.42f, dim, "VEL  --");
    y += 15;
    if (t->seen & (1u << T_ATTITUDE))
        draw_text(4, y, 0.42f, white, "ATT  y %+6.1f  p %+6.1f  r %+6.1f",
                  t->attitude.yaw, t->attitude.pitch, t->attitude.roll);
    else
        draw_text(4, y, 0.42f, dim, "ATT  --");
    y += 15;
    if (t->seen & (1u << T_GIMBAL_POS))
        draw_text(4, y, 0.42f, sess.return_center ? warn : white,
                  "GUN  y %+6.1f  p %+6.1f %s", t->gimbalPos.yaw, t->gimbalPos.pitch,
                  sess.return_center ? "[CENTER-LATCH]" : "");
    else
        draw_text(4, y, 0.42f, dim, "GUN  --");
    y += 15;
    if (t->seen & (1u << T_TOF))
        draw_text(4, y, 0.42f, white, "TOF  %4u %4u %4u %4u mm",
                  t->tof[0].distanceMm, t->tof[1].distanceMm,
                  t->tof[2].distanceMm, t->tof[3].distanceMm);
    else
        draw_text(4, y, 0.42f, dim, "TOF  --");
    y += 15;
    if (t->seen & (1u << T_ESC))
        draw_text(4, y, 0.42f, white, "ESC  %+5d %+5d %+5d %+5d rpm  st %u%u%u%u",
                  t->esc.rpm[0], t->esc.rpm[1], t->esc.rpm[2], t->esc.rpm[3],
                  t->esc.state[0], t->esc.state[1], t->esc.state[2], t->esc.state[3]);
    else
        draw_text(4, y, 0.42f, dim, "ESC  --");
    y += 15;
    if (t->seen & (1u << T_CHASSIS_MODE))
        draw_text(4, y, 0.42f, t->chassisMode.sdkCurType == 1 ? good : warn,
                  "MODE mis=%u sdk=%u", t->chassisMode.misCurType, t->chassisMode.sdkCurType);
    y += 15;
    if (t->seen & (1u << T_SA_STATUS)) {
        static const char *names[8] = { "stat", "hill", "down", "slp", "pkup", "slip", "impX", "impY" };
        char fl[96] = "SA   ";
        for (int i = 0; i < 8; i++)
            if ((t->saStatus.saFlags >> i) & 1) strncat(fl, names[i], 8);
        draw_text(4, y, 0.42f, t->saStatus.saFlags ? warn : dim, "%s", fl);
    }
}

static void render_bottom(u32 held, u32 pressed) {
    u32 white = C2D_Color32(230, 230, 230, 255);
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);

    draw_text(4, 2, 0.42f, hot, "RoboMaster S1 station");
    draw_text(4, 17, 0.40f, dim, "pad:drive  cstick/dpad:turret");
    draw_text(4, 31, 0.40f, dim, "X:gel  R:IR  Y:recenter  A:estop");
    draw_text(4, 45, 0.40f, dim, "L:slow  START:%s  SELECT:ip",
              sess.state == ST_IDLE ? "connect" : "disconnect");

    draw_text(4, 64, 0.40f, dim, "log:");
    for (int i = 0; i < SESSION_LOG_LINES; i++) {
        int idx = (sess.log_head + i) % SESSION_LOG_LINES;
        if (sess.log[idx][0])
            draw_text(4, 78 + i * 14, 0.40f, white, "%s", sess.log[idx]);
    }

    if (pressed & KEY_START) draw_text(240, 2, 0.40f, hot, "[START]");
    if (held & KEY_L) draw_text(4, 170, 0.40f, hot, "SLOW MODE");
    if (sess.state == ST_FAILSAFE)
        draw_text(4, 210, 0.45f, C2D_Color32(240, 90, 90, 255), "FAILSAFE - robot zeroed");
}

int main(void) {
    gfxInitDefault();
    C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
    C2D_Init(C2D_DEFAULT_MAX_OBJECTS);
    C2D_Prepare();
    gbuf = C2D_TextBufNew(2048);
    scr_top = C2D_CreateScreenTarget(GFX_TOP, GFX_LEFT);
    scr_bottom = C2D_CreateScreenTarget(GFX_BOTTOM, GFX_LEFT);

    hidInit();
    /* C stick needs the IR service; absent on old 3DS — D-pad fallback */
    bool has_cstick = R_SUCCEEDED(irrstInit());

    if (rm3ds_net_init() != 0) {
        /* no saved WiFi connection: keep the HUD up and explain */
        while (aptMainLoop()) {
            gspWaitForVBlank();
            hidScanInput();
            if (hidKeysDown() & KEY_START) break;
            C2D_TextBufClear(gbuf);
            C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
            C2D_TargetClear(scr_top, C2D_Color32(16, 16, 22, 255));
            C2D_TargetClear(scr_bottom, C2D_Color32(16, 16, 22, 255));
            C2D_SceneBegin(scr_top);
            draw_text(10, 100, 0.5f, C2D_Color32(240, 90, 90, 255),
                      "socInit failed - join the robot AP or your LAN");
            draw_text(10, 130, 0.45f, C2D_Color32(200, 200, 200, 255),
                      "in System Settings first, then relaunch.");
            C3D_FrameEnd(0);
        }
        goto cleanup_netfail;
    }

    session_init(&sess, AP_IP);

    u32 fire_cooldown = 0;
    u64 recenter_at = 0;

    while (aptMainLoop()) {
        gspWaitForVBlank();
        hidScanInput();
        u32 held = hidKeysHeld();
        u32 pressed = hidKeysDown();

        /* ---- control ---- */
        if (pressed & KEY_START) {
            if (sess.state == ST_IDLE) session_start(&sess);
            else session_stop(&sess);
        }
        if (pressed & KEY_SELECT) {
            const char *next = strcmp(sess.robot_ip, AP_IP) == 0 ? LAN_IP : AP_IP;
            bool was = session_is_active(&sess) || sess.state != ST_IDLE;
            session_stop(&sess);
            snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", next);
            if (was) session_start(&sess);
        }

        circlePosition pad = { 0, 0 };
        hidCircleRead(&pad);
        float vx = 0, vy = 0, wz = 0, gy = 0, gp = 0;
        if (session_is_active(&sess)) {
            float speed = (held & KEY_L) ? 0.4f : 1.0f;
            vx = stick_norm(pad.dx) * DRIVE_MAX * speed;   /* pad up = forward */
            vy = -stick_norm(pad.dy) * DRIVE_MAX * speed;  /* pad left = strafe left (+y) */
            wz = -stick_norm(pad.dx) * TURN_MAX * speed;   /* pad right = yaw CW (-z) */
            if (has_cstick) {
                circlePosition cs = { 0, 0 };
                hidCstickRead(&cs);
                gy = -stick_norm(cs.dx) * AIM_MAX;  /* cstick right = yaw right */
                gp = stick_norm(cs.dy) * AIM_MAX;   /* cstick up = pitch up */
            } else {
                if (held & KEY_DUP) gp = AIM_MAX;
                if (held & KEY_DDOWN) gp = -AIM_MAX;
                if (held & KEY_DLEFT) gy = AIM_MAX;
                if (held & KEY_DRIGHT) gy = -AIM_MAX;
            }
            if (held & KEY_A) vx = vy = wz = gy = gp = 0; /* estop */
        }
        session_keepalive(&sess, vx, vy, wz, gy, gp);

        u64 now = osGetTime();
        if (session_is_active(&sess)) {
            if (pressed & KEY_X && now > fire_cooldown) {
                duml_cmd_t c;
                duml_cmd_fire(&c, 0, 1);
                session_send(&sess, &c, 1);
                fire_cooldown = (u32)(now + 250);
            }
            if (pressed & KEY_R && now > fire_cooldown) {
                duml_cmd_t c;
                duml_cmd_fire(&c, 1, 1);
                session_send(&sess, &c, 1);
                fire_cooldown = (u32)(now + 250);
            }
            if (pressed & KEY_Y && now > recenter_at && !sess.return_center) {
                duml_cmd_t c;
                duml_cmd_gimbal_recenter(&c, session_next_action_id(&sess), 180, 0);
                session_send(&sess, &c, 1);
                recenter_at = now + 1500;
            }
        }

        session_tick(&sess);
        session_pump_rx(&sess);

        /* ---- render ---- */
        C2D_TextBufClear(gbuf);
        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C2D_TargetClear(scr_top, C2D_Color32(16, 16, 22, 255));
        C2D_TargetClear(scr_bottom, C2D_Color32(16, 16, 22, 255));
        C2D_SceneBegin(scr_top);
        render_top();
        C2D_SceneBegin(scr_bottom);
        render_bottom(held, pressed);
        C3D_FrameEnd(0);
    }

    session_stop(&sess);
    rm3ds_net_exit();
cleanup_netfail:
    if (has_cstick) irrstExit();
    C2D_TextBufDelete(gbuf);
    C2D_Fini();
    C3D_Fini();
    gfxExit();
    return 0;
}
