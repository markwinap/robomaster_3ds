/*
 * robomaster_3ds — DJI RoboMaster S1 driving station on Nintendo 3DS.
 *
 * Top screen: telemetry HUD. Bottom screen: control legend + session log.
 * Circle pad drives, C stick turns the chassis and pitches the turret.
 *
 * Two transports, B switches between them:
 *
 *   STOCK (default) — the official app's own wireless protocol: UDP 10607,
 *     sw_v2 packets carrying DUML v2 frames, actuated by the app's
 *     SPECIAL/RM_CONTROL (01/04) stick frame. No robot-side install, no key, no SDK service
 *     (src/swlink.c; dji_robomaster_re NOTES/14 §1.9). Join the robot's AP
 *     or any LAN that reaches it.
 *   BRIDGE — v1 DUML over the on-robot bus bridge (UDP 20020/30030,
 *     src/session.c). Needs duml_bus_bridge.py deployed on the robot, so it
 *     is the fallback; it does give the full SDK subject telemetry and the
 *     shooter commands.
 *
 * The network must already be saved in system settings: join the robot's AP
 * (robot at 192.168.2.1), or a LAN that reaches the robot / the bridge host.
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <3ds.h>
#include <citro2d.h>

#include "net.h"
#include "session.h"
#include "swlink.h"
#include "swv2.h"
#include "duml/addressing.h"
#include "duml/commands.h"

/* Robot address presets. SELECT cycles. Edit STA_IP/LAN_IP for your network. */
#define AP_IP   "192.168.2.1"   /* robot's own access point */
#define STA_IP  "192.168.1.172" /* robot joined to your LAN (STA mode) */
#define LAN_IP  "192.168.1.100" /* host running duml_bus_bridge.py on your LAN */

static const char *IP_PRESET[] = { AP_IP, STA_IP, LAN_IP };
static const char *IP_LABEL[] = { "AP", "STA", "bridge-host" };
#define N_IP ((int)(sizeof IP_PRESET / sizeof IP_PRESET[0]))

#define DEADZONE 30
#define DRIVE_MAX 1.5f   /* m/s at full stick (SDK spec allows 3.5) */
#define TURN_MAX 150.0f  /* deg/s yaw, bridge path */
#define AIM_MAX  120.0f  /* turret deg/s, bridge path */

static session_t sess;
static swlink_t swl;
static int use_stock = 1; /* 1 = UDP 10607 stock path, 0 = bus bridge */
static int ip_index;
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

/* Stock-path HUD: the 48/08 DATA_ANALYSIS float set is all this link reports, and only its
 * spread means anything — a tilted robot sits at a constant value, motion is
 * the value changing (NOTES/14 §1.9). */
static void render_top_stock(void) {
    u32 white = C2D_Color32(235, 235, 235, 255);
    u32 dim = C2D_Color32(150, 150, 150, 255);
    u32 good = C2D_Color32(80, 220, 120, 255);
    u32 warn = C2D_Color32(240, 200, 80, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);

    u64 now = osGetTime();
    u64 rx_age = now - swl.last_rx_at;
    u32 col = swlink_is_active(&swl) ? good : (swl.state == SW_IDLE ? dim : warn);

    draw_text(4, 2, 0.42f, col, "S1 stock %s %s  rx %llums",
              swl.robot_ip, swlink_state_name(&swl), (unsigned long long)rx_age);
    draw_text(4, 17, 0.42f, hot, "link %04x  tx %d  rx %d  video %d  arm %d",
              swl.link_id, swl.n_tx, swl.n_rx, swl.n_stream, swl.n_arm);

    float y = 34;
    draw_text(4, y, 0.42f, swl.mask ? good : dim,
              "STICK mask %u  ch0 %+5d ch1 %+5d", swl.mask, swl.off[0], swl.off[1]);
    y += 15;
    draw_text(4, y, 0.42f, swl.mask ? good : dim,
              "      ch4 %+5d ch6 %+5d  (of +-%d)", swl.off[4], swl.off[6], STICK_TRAVEL);
    y += 15;
    /* What those offsets buy, at the measured full-travel response (NOTES/14
     * §1.11): 660 counts is 0.65 m/s forward, 0.15 m/s strafe, 273 deg/s yaw and
     * 21 deg/s gimbal.  Strafe is its own number because it is not a scaled copy
     * of forward -- same travel, ~4x less motion, and nothing at 25% travel. */
    draw_text(4, y, 0.42f, dim,
              "  = %+.2f/%+.2f m/s  yaw %+5.0f  pitch %+5.0f deg/s",
              (double)(swl.off[1] / (float)STICK_TRAVEL * STICK_FULL_VX_M_S),
              (double)(swl.off[0] / (float)STICK_TRAVEL * STICK_FULL_STRAFE_M_S),
              (double)(swl.off[6] / (float)STICK_TRAVEL * STICK_FULL_WZ_DEG_S),
              (double)(swl.off[4] / (float)STICK_TRAVEL * STICK_FULL_PITCH_DEG_S));
    y += 20;

    if (swl.n_data) {
        draw_text(4, y, 0.42f, white, "48/08 x%d  spread %.3f",
                  swl.n_data, (double)swlink_translation_spread(&swl));
        y += 15;
        draw_text(4, y, 0.42f, white, "  pos %+6.3f %+6.3f m",
                  (double)swl.f[SWTEL_POS_X], (double)swl.f[SWTEL_POS_Y]);
        y += 15;
        draw_text(4, y, 0.42f, dim, "  v   %+6.3f %+6.3f m/s",
                  (double)swl.f[SWTEL_VGND_X], (double)swl.f[SWTEL_VGND_Y]);
        y += 15;
        draw_text(4, y, 0.42f, dim, "      %+6.3f %+6.3f body",
                  (double)swl.f[SWTEL_VBODY_X], (double)swl.f[SWTEL_VBODY_Y]);
        y += 15;
        if (swl.have_gimbal) {
            /* 10 Hz, and pitch_cur is the angle ch4 commands: this is the line to
             * read a gimbal calibration off, not the 1 Hz position estimate.  The
             * chassis yaw is the integrated, wrap-corrected one: yaw_ground itself
             * wraps at +-180 deg, and reading it straight off the push is how a
             * 131 deg/s turn got reported as 39.5 deg/s (NOTES/14 §1.11). */
            draw_text(4, y, 0.42f, dim, "  gimbal x%d  pitch %+6.1f  yaw %+6.1f",
                      swl.n_gimbal, (double)swl.gimbal.pitch_cur,
                      (double)swl.gimbal.yaw_cur);
            y += 15;
            draw_text(4, y, 0.42f, dim, "  chassis %+7.1f deg  %+6.1f deg/s%s",
                      (double)swl.yaw_gnd_unwrapped, (double)swl.yaw_gnd_rate,
                      swl.yaw_wrapped ? " wrapped" : "");
        }
    } else {
        draw_text(4, y, 0.42f, dim, "48/08 none - Y replays the hdvt setup");
    }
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
              "S1 bridge %s  %s  rx %llums", sess.robot_ip, session_state_name(&sess),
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

static void render_bottom(u32 held) {
    u32 white = C2D_Color32(230, 230, 230, 255);
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);
    u32 bad = C2D_Color32(240, 90, 90, 255);
    int connected = use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE;

    draw_text(4, 2, 0.42f, hot, "RoboMaster S1 station  [%s]",
              use_stock ? "STOCK 10607" : "BRIDGE 20020");
    draw_text(4, 17, 0.40f, dim, "pad:drive  cstick:turn+pitch");
    draw_text(4, 31, 0.40f, dim, "A:estop  L:slow  B:transport  SELECT:%s",
              IP_LABEL[ip_index]);
    if (use_stock)
        draw_text(4, 45, 0.40f, dim, "arm+sub auto  Y:hdvt setup  START:%s",
                  connected ? "disconnect" : "connect");
    else
        draw_text(4, 45, 0.40f, dim, "X:gel R:IR Y:recenter  START:%s",
                  connected ? "disconnect" : "connect");

    draw_text(4, 64, 0.40f, dim, "log:");
    int nlog = use_stock ? SWLINK_LOG_LINES : SESSION_LOG_LINES;
    for (int i = 0; i < nlog; i++) {
        const char *line;
        if (use_stock)
            line = swl.log[(swl.log_head + i) % SWLINK_LOG_LINES];
        else
            line = sess.log[(sess.log_head + i) % SESSION_LOG_LINES];
        if (line[0])
            draw_text(4, 78 + i * 14, 0.40f, white, "%s", line);
    }

    if (held & KEY_L) draw_text(4, 170, 0.40f, hot, "SLOW MODE");
    if (held & KEY_A) draw_text(120, 170, 0.40f, bad, "E-STOP");
    if ((use_stock && swl.state == SW_FAILSAFE) || sess.state == ST_FAILSAFE)
        draw_text(4, 210, 0.45f, bad, "FAILSAFE - sticks zeroed");
}

/* one transport is live at a time; switching closes the other cleanly */
static void link_stop_all(void) {
    if (swl.state != SW_IDLE) swlink_stop(&swl);
    if (sess.state != ST_IDLE) session_stop(&sess);
}

static void link_start(void) {
    if (use_stock) swlink_start(&swl);
    else session_start(&sess);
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

    session_init(&sess, IP_PRESET[ip_index]);
    swlink_init(&swl, IP_PRESET[ip_index]);

    u32 fire_cooldown = 0;
    u64 recenter_at = 0;

    while (aptMainLoop()) {
        gspWaitForVBlank();
        hidScanInput();
        u32 held = hidKeysHeld();
        u32 pressed = hidKeysDown();

        /* ---- control ---- */
        if (pressed & KEY_START) {
            if (use_stock ? swl.state == SW_IDLE : sess.state == ST_IDLE)
                link_start();
            else
                link_stop_all();
        }
        if (pressed & KEY_SELECT) {
            ip_index = (ip_index + 1) % N_IP;
            bool was = (use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE);
            link_stop_all();
            snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", IP_PRESET[ip_index]);
            snprintf(swl.robot_ip, sizeof(swl.robot_ip), "%s", IP_PRESET[ip_index]);
            if (was) link_start();
        }
        if (pressed & KEY_B) {
            link_stop_all();
            use_stock = !use_stock;
        }

        /* Circle pad: forward + strafe. C stick: chassis yaw + gimbal pitch —
         * the app aims by rotating the chassis, and the stock stick frame has
         * no gimbal-yaw channel (NOTES/14 §1.9 channel map). */
        circlePosition pad = { 0, 0 };
        hidCircleRead(&pad);
        float fwd = -stick_norm(pad.dy);    /* pad up = forward */
        float strafe = -stick_norm(pad.dx); /* pad left = strafe left */
        float yaw = 0, pitch = 0;
        if (has_cstick) {
            circlePosition cs = { 0, 0 };
            hidCstickRead(&cs);
            yaw = stick_norm(cs.dx);   /* right = clockwise seen from above */
            pitch = -stick_norm(cs.dy); /* up = head up */
        } else {
            if (held & KEY_DUP) pitch = 1.0f;
            if (held & KEY_DDOWN) pitch = -1.0f;
            if (held & KEY_DRIGHT) yaw = 1.0f;
            if (held & KEY_DLEFT) yaw = -1.0f;
        }
        float speed = (held & KEY_L) ? 0.4f : 1.0f;
        if (held & KEY_A) fwd = strafe = yaw = pitch = 0; /* e-stop */

        if (use_stock) {
            int16_t off[STICK_CHANNELS] = { 0 };
            off[0] = (int16_t)(strafe * STICK_TRAVEL * speed); /* + = left */
            off[1] = (int16_t)(fwd * STICK_TRAVEL * speed);    /* + = forward */
            off[4] = (int16_t)(pitch * STICK_TRAVEL * speed);  /* + = up */
            off[6] = (int16_t)(yaw * STICK_TRAVEL * speed);    /* + = clockwise */
            swlink_stick(&swl, off);
        } else if (session_is_active(&sess)) {
            session_keepalive(&sess, fwd * DRIVE_MAX * speed,
                              strafe * DRIVE_MAX * speed,
                              -yaw * TURN_MAX * speed,  /* SDK z+ is CCW */
                              0.0f, pitch * AIM_MAX * speed);
        }

        u64 now = osGetTime();
        if (use_stock) {
            if (pressed & KEY_Y) swlink_arm_telemetry(&swl);
        } else if (session_is_active(&sess)) {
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

        if (use_stock) {
            swlink_tick(&swl);
            swlink_pump_rx(&swl);
        } else {
            session_tick(&sess);
            session_pump_rx(&sess);
        }

        /* ---- render ---- */
        C2D_TextBufClear(gbuf);
        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C2D_TargetClear(scr_top, C2D_Color32(16, 16, 22, 255));
        C2D_TargetClear(scr_bottom, C2D_Color32(16, 16, 22, 255));
        C2D_SceneBegin(scr_top);
        if (use_stock) render_top_stock();
        else render_top();
        C2D_SceneBegin(scr_bottom);
        render_bottom(held);
        C3D_FrameEnd(0);
    }

    link_stop_all();
    rm3ds_net_exit();
cleanup_netfail:
    if (has_cstick) irrstExit();
    C2D_TextBufDelete(gbuf);
    C2D_Fini();
    C3D_Fini();
    gfxExit();
    return 0;
}
