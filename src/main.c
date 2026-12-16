/*
 * robomaster_3ds — DJI RoboMaster S1 driving station on Nintendo 3DS.
 *
 * Top screen: telemetry HUD (toggleable, default on) + session log.  Bottom
 * screen: the aim pad, drawn where it is so it can be found by feel, plus
 * status.
 *
 * Aiming is by finger, like the official Android app: the bottom screen has a
 * circular pad whose **centre is neutral**, and the offset from the centre is
 * the rate.  The circle pad drives; the C stick also aims, when the handheld
 * has one.  Every other control is a remappable action (src/input.c), and on a
 * machine with no working C stick — the original 2DS has none at all, and the
 * original 3DS reads its nub through an IR pad that can fail to initialise —
 * the D-pad takes yaw and pitch by default, so the robot can still be turned.
 * Touch the MAP corner to rebind on the console; every change is saved to the
 * SD card at once, as plain text, so a restart never loses a mapping.
 *
 * Two transports, and the action bound to "link" switches between them:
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
#include <errno.h>
#include <sys/stat.h>
#include <3ds.h>
#include <3ds/archive.h> /* archiveMountSdmc: this app has no appInit() */
#include <citro2d.h>

#include "net.h"
#include "session.h"
#include "swlink.h"
#include "swv2.h"
#include "input.h"
#include "discovery.h"
#include "mvdvideo.h"
#include "streambuf.h"
#include "duml/addressing.h"
#include "duml/commands.h"

/* Robot address presets. The "ip_next" action cycles them. In STA mode the
 * robot's address is a DHCP lease that moves, so "find" (the find action) is
 * the reliable way in: it listens for the robot's SN advertisement on 40927
 * and falls back to a manage-request sweep of the /24 (src/discovery.c).
 * When neither works — a router that isolates clients, a lease the sweep
 * cannot see — the "IP" corner button (or the ip_set action) opens a touch
 * keypad to type the address at runtime; the last accepted one is saved to
 * sdmc:/3ds/robomaster_3ds/robot_ip.txt and loaded on the next start. */
#define AP_IP   "192.168.2.1"   /* robot's own access point (VERIFIED, NOTES/14 §1.12) */
#define STA_IP  "192.168.1.172" /* robot joined to your LAN (STA mode; a lease, not a promise) */
#define LAN_IP  "192.168.1.100" /* host running duml_bus_bridge.py on your LAN */

static const char *IP_PRESET[] = { AP_IP, STA_IP, LAN_IP };
static const char *IP_LABEL[] = { "AP", "STA", "bridge-host" };
#define N_IP ((int)(sizeof IP_PRESET / sizeof IP_PRESET[0]))

#define ROBOT_IP_PATH "sdmc:/3ds/robomaster_3ds/robot_ip.txt"

#define DEADZONE 30
#define DRIVE_MAX 1.5f   /* m/s at full stick (SDK spec allows 3.5) */
#define TURN_MAX 150.0f  /* deg/s yaw, bridge path */
#define AIM_MAX  120.0f  /* turret deg/s, bridge path */

/* Plain text on purpose: a mapping a player wants to keep can be written on a
 * PC with no build involved, and a typo is reported on screen rather than
 * silently ignored. */
#define MAP_PATH "sdmc:/3ds/robomaster_3ds/keymap.txt"

/* The few non-button preferences (currently just the telemetry HUD flag) live
 * in their own plain-text file, same convention as the map and the IP. */
#define SETTINGS_PATH "sdmc:/3ds/robomaster_3ds/settings.txt"

static session_t sess;
static swlink_t swl;
static int use_stock = 1; /* 1 = UDP 10607 stock path, 0 = bus bridge */
static int ip_index;
static C2D_TextBuf gbuf;
static C3D_RenderTarget *scr_top, *scr_bottom;

static keymap_t kmap;
static int setup_open;          /* the on-console mapping screen */
static int capture_act = -1;    /* row waiting for a button press */
static int capture_slot;
static int ip_open;             /* the manual IP entry screen */
static char ipbuf[IP_MAXLEN];   /* IP being typed */
static int ipbuf_len;
static int ip_is_manual;        /* target came from the keypad, not a preset */
static int has_cstick;          /* nub present and readable */
static int irrst_up;            /* irrst is initialised, so it must be exited */
static int telemetry_shown = 1; /* top-screen readouts, persisted in settings.txt */

/* The video scenario, chosen on the startup screen and persisted in
 * settings.txt:
 *
 *   robot — decode the stock 10607 stream directly.  The SPS pixel-budget
 *           gate in mvdvideo refuses anything over 864x480 before MVD is
 *           touched (run 9: the frame store is fixed at 720x576 at init, a
 *           720p picture faults the service and takes the app with it), so
 *           the robot has to be lowered to <= 864x480 for a picture.
 *   proxy — a companion box transcodes the robot's 720p stream (ffmpeg) and
 *           pushes Annex-B datagrams to the 3DS on UDP 41621; the 3DS only
 *           listens.  See dji_robomaster_re/tools/ for the proxy CLI. */
#define VIDEO_ROBOT 0
#define VIDEO_PROXY 1
static int video_mode = VIDEO_ROBOT;
static int video_menu_open = 1; /* the choice screen, shown at every start */
static int video_started;       /* mvdvideo_init succeeded */
static streambuf_t vsb;         /* Annex-B reassembler, both scenarios */
static uint8_t vsb_buf[256 * 1024];
static aim_pad_t aim_pad;
static char note[96];           /* one-line feedback: map saved, load errors */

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

static float clamp1(float v) {
    if (v > 1.0f) return 1.0f;
    if (v < -1.0f) return -1.0f;
    return v;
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

/* ------------------------------------------------------- button mapping -- */

/* Our own button enum -> ctru key mask.  Kept here rather than in input.c so
 * that file stays free of ctru and testable on a PC. */
static u32 key_btn_bit(btn_t b) {
    switch (b) {
    case BTN_A:      return KEY_A;
    case BTN_B:      return KEY_B;
    case BTN_X:      return KEY_X;
    case BTN_Y:      return KEY_Y;
    case BTN_L:      return KEY_L;
    case BTN_R:      return KEY_R;
    case BTN_ZL:     return KEY_ZL;
    case BTN_ZR:     return KEY_ZR;
    case BTN_START:  return KEY_START;
    case BTN_SELECT: return KEY_SELECT;
    case BTN_DUP:    return KEY_DUP;
    case BTN_DDOWN:  return KEY_DDOWN;
    case BTN_DLEFT:  return KEY_DLEFT;
    case BTN_DRIGHT: return KEY_DRIGHT;
    default:         return 0;
    }
}

static int act_held(u32 held, act_t a) {
    u32 m = key_btn_bit(keymap_get(&kmap, a, 0)) | key_btn_bit(keymap_get(&kmap, a, 1));
    return (held & m) != 0;
}

static int act_pressed(u32 pressed, act_t a) {
    u32 m = key_btn_bit(keymap_get(&kmap, a, 0)) | key_btn_bit(keymap_get(&kmap, a, 1));
    return (pressed & m) != 0;
}

/* A pair of bound buttons as one analog axis: holding both cancels out, which
 * is what a player expects from two buttons standing in for a stick. */
static float btn_axis(u32 held, act_t neg, act_t pos) {
    float v = 0.0f;
    if (act_held(held, pos)) v += 1.0f;
    if (act_held(held, neg)) v -= 1.0f;
    return v;
}

static void map_dir(void) {
    /* mkdir on the 3DS returns -1/EEXIST for an existing directory, which is
     * not an error here. */
    mkdir("sdmc:/3ds", 0777);
    mkdir("sdmc:/3ds/robomaster_3ds", 0777);
}

static void keymap_load(void) {
    char buf[2048];
    FILE *f = fopen(MAP_PATH, "rb");

    keymap_default(&kmap, has_cstick);
    if (!f) {
        snprintf(note, sizeof note, "map: defaults (%s)",
                 has_cstick ? "nub aims" : "D-pad aims, no nub");
        return;
    }
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = '\0';

    char err[56];
    int bad = keymap_parse(&kmap, buf, err, sizeof err);
    if (bad)
        snprintf(note, sizeof note, "map: %d bad line(s): %s", bad, err);
    else
        snprintf(note, sizeof note, "map: loaded keymap.txt");
}

static void keymap_save(void) {
    char buf[2048];
    int n = keymap_format(&kmap, buf, sizeof buf);

    if (n < 0) {
        snprintf(note, sizeof note, "map: too big to save");
        return;
    }
    map_dir();
    FILE *f = fopen(MAP_PATH, "wb");
    if (!f) {
        snprintf(note, sizeof note, "map: cannot open %s (SD?)", MAP_PATH);
        return;
    }
    size_t w = fwrite(buf, 1, (size_t)n, f);
    fclose(f);
    if (w != (size_t)n)
        snprintf(note, sizeof note, "map: short write (%d/%d)", (int)w, n);
    else
        snprintf(note, sizeof note, "map: saved to SD");
}

/* ---------------------------------------------------------- settings ---- */

/* The non-button preferences.  Plain text, one `key = value` per line, so a
 * preference can be set from a PC exactly like the map and the IP file:
 *
 *   telemetry  = on|off
 *   video_mode = robot|proxy   (the startup screen's choice)
 *
 * A missing file or an unknown value keeps the compiled default (shown); only
 * a parseable line overrides it, so a typo cannot hide the HUD by accident. */

static void settings_load(void)
{
    char buf[512];
    FILE *f = fopen(SETTINGS_PATH, "rb");

    telemetry_shown = 1;
    if (!f)
        return; /* compiled default: shown */
    size_t n = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[n] = '\0';

    for (char *p = buf; *p;) {
        char *nl = strchr(p, '\n');
        if (nl)
            *nl = '\0';
        char *eq = strchr(p, '=');
        if (eq) {
            *eq = '\0';
            /* trim both sides of the key, and skip comments like the map file */
            char *k = p;
            while (*k == ' ' || *k == '\t') k++;
            char *ke = k + strlen(k);
            while (ke > k && (ke[-1] == ' ' || ke[-1] == '\t' ||
                              ke[-1] == '\r')) *--ke = '\0';
            char *v = eq + 1;
            while (*v == ' ' || *v == '\t') v++;
            char *ve = v + strlen(v);
            while (ve > v && (ve[-1] == ' ' || ve[-1] == '\t' ||
                              ve[-1] == '\r')) *--ve = '\0';
            if (*k != '#' && strcmp(k, "telemetry") == 0) {
                if (strcmp(v, "off") == 0 || strcmp(v, "0") == 0)
                    telemetry_shown = 0;
                else if (strcmp(v, "on") == 0 || strcmp(v, "1") == 0)
                    telemetry_shown = 1;
            } else if (*k != '#' && strcmp(k, "video_mode") == 0) {
                if (strcmp(v, "proxy") == 0 || strcmp(v, "box") == 0)
                    video_mode = VIDEO_PROXY;
                else if (strcmp(v, "robot") == 0 || strcmp(v, "stock") == 0)
                    video_mode = VIDEO_ROBOT;
            }
        }
        if (!nl)
            break;
        p = nl + 1;
    }
}

static void settings_save(void)
{
    map_dir();
    FILE *f = fopen(SETTINGS_PATH, "wb");
    if (!f) {
        snprintf(note, sizeof note, "settings: cannot open %s (SD?)", SETTINGS_PATH);
        return;
    }
    fprintf(f, "# robomaster_3ds settings -- edit on a PC if you like.\n");
    fprintf(f, "telemetry = %s\n", telemetry_shown ? "on" : "off");
    fprintf(f, "video_mode = %s\n", video_mode == VIDEO_PROXY ? "proxy" : "robot");
    fclose(f);
}

/* ------------------------------------------------------- manual robot IP -- */

/* defined further down: the IP screen must be able to restart a live link */
static void link_stop_all(void);
static void link_start(void);

/* The address typed on the keypad screen.  Saved as plain text so a stale
 * lease can be fixed from a PC without reflashing, and loaded at start so the
 * robot does not have to be re-typed every boot. */
static void robot_ip_load(void)
{
    char buf[32];
    uint32_t ip;
    FILE *f = fopen(ROBOT_IP_PATH, "rb");

    if (!f)
        return;
    {
        size_t n = fread(buf, 1, sizeof buf - 1, f);
        fclose(f);
        buf[n] = '\0';
    }
    /* strip a trailing newline from hand-edited files */
    {
        size_t n = strlen(buf);
        while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r' ||
                         buf[n - 1] == ' '))
            buf[--n] = '\0';
    }
    if (ip_parse(buf, &ip)) {
        snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", buf);
        snprintf(swl.robot_ip, sizeof(swl.robot_ip), "%s", buf);
        ip_is_manual = 1;
        snprintf(note, sizeof(note), "manual IP %s loaded", buf);
    }
}

static void robot_ip_save(void)
{
    map_dir();
    {
        FILE *f = fopen(ROBOT_IP_PATH, "wb");
        if (!f) {
            snprintf(note, sizeof note, "IP set (not saved - SD?)");
            return;
        }
        fputs(ipbuf, f);
        fclose(f);
    }
}

/* Apply the typed address to both links and restart a live one on it. */
static void robot_ip_apply(void)
{
    uint32_t ip;
    int was = (use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE);

    if (!ip_parse(ipbuf, &ip)) {
        snprintf(note, sizeof note, "bad IP: %s", ipbuf);
        return;
    }
    link_stop_all();
    snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", ipbuf);
    snprintf(swl.robot_ip, sizeof(swl.robot_ip), "%s", ipbuf);
    ip_is_manual = 1;
    robot_ip_save();
    if (was)
        link_start();
    snprintf(note, sizeof note, "target manual %s", ipbuf);
}

static void ip_entry_open(void)
{
    ipbuf_reset(ipbuf, &ipbuf_len);
    /* prefill with the current target so a one-digit fix is enough */
    {
        const char *cur = use_stock ? swl.robot_ip : sess.robot_ip;
        size_t n = strlen(cur);
        if (n > IP_MAXLEN - 1)
            n = IP_MAXLEN - 1;
        memcpy(ipbuf, cur, n);
        ipbuf[n] = '\0';
        ipbuf_len = (int)n;
    }
    ip_open = 1;
}

/* ------------------------------------------------------------- HUD ------ */

/* Stock-path HUD: the 48/08 DATA_ANALYSIS float set is all this link reports, and only its
 * spread means anything — a tilted robot sits at a constant value, motion is
 * the value changing (NOTES/14 §1.9).  Returns the next free line. */
static float render_top_stock(void) {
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

    /* Hidden by the telemetry toggle: state and link counters stay, the stick
     * echo and the 48/08 readouts go, and the log takes the room. */
    if (!telemetry_shown)
        return 34;

    float y = 34;
    draw_text(4, y, 0.42f, swl.mask ? good : dim,
              "STICK mask %u  ch0 %+5d ch1 %+5d", swl.mask, swl.off[0], swl.off[1]);
    y += 15;
    draw_text(4, y, 0.42f, swl.mask ? good : dim,
              "      ch4 %+5d ch6 %+5d  fire %d  (of +-%d)",
              swl.off[4], swl.off[6], swl.fire, STICK_TRAVEL);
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
            y += 15;
        }
    } else {
        draw_text(4, y, 0.42f, dim, "48/08 none - Y replays the hdvt setup");
        y += 15;
    }
    return y;
}

/* Bridge-path HUD: the full SDK subject set.  Returns the next free line. */
static float render_top(void) {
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

    /* Hidden by the telemetry toggle: the link status line stays so the screen
     * is never blank, and the log takes the room below it. */
    if (!telemetry_shown)
        return 18;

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
        y += 15;
    }
    return y;
}

/* The session log lives on the top screen: the bottom screen is the aim pad's,
 * and a finger has to be able to find the pad without covering text. */
static void render_log(float y) {
    u32 white = C2D_Color32(205, 205, 205, 255);
    int nlog = use_stock ? SWLINK_LOG_LINES : SESSION_LOG_LINES;
    int maxl = (int)((236.0f - y) / 13.0f);
    if (maxl <= 0)
        return;
    if (maxl > nlog)
        maxl = nlog;
    for (int i = 0; i < maxl; i++) {
        int idx = nlog - maxl + i; /* newest lines, oldest first */
        const char *line = use_stock
            ? swl.log[(swl.log_head + idx) % SWLINK_LOG_LINES]
            : sess.log[(sess.log_head + idx) % SESSION_LOG_LINES];
        if (line[0])
            draw_text(4, y + i * 13, 0.38f, white, "%s", line);
    }
}

/* Driving screen: the aim pad, drawn where it actually is.  Like the Android
 * app's gimbal pad the centre is neutral, so the ring is the full-travel limit
 * and the small ring is the deadzone — a player can see how far out they are. */
static void render_bottom(u32 held, int aiming, float yaw, float pitch) {
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);
    u32 bad = C2D_Color32(240, 90, 90, 255);
    u32 good = C2D_Color32(80, 220, 120, 255);
    u32 ring = C2D_Color32(70, 78, 100, 255);
    u32 cross = C2D_Color32(52, 58, 76, 255);
    int connected = use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE;
    float r = (float)aim_pad.saturate;

    draw_text(4, 2, 0.42f, hot, "S1 station [%s%s]",
              use_stock ? "STOCK 10607" : "BRIDGE 20020",
              ip_is_manual ? " + manual ip" : "");

    /* The only way into the mapping screen without a keyboard, and it sits
     * outside the pad circle so it cannot be hit by accident while aiming. */
    C2D_DrawRectSolid(SETUP_BTN_X0, 2, 0.0f, 320 - SETUP_BTN_X0 - 2,
                      SETUP_BTN_Y1 - 2, C2D_Color32(38, 44, 62, 255));
    draw_text(SETUP_BTN_X0 + 6, 8, 0.40f, hot, "MAP");

    /* Manual robot IP: the STA lease moves, so the address has to be typeable
     * at runtime (and it is saved to the SD card). */
    C2D_DrawRectSolid(IPBTN_X0, 2, 0.0f, IPBTN_X1 - IPBTN_X0 + 1,
                      IPBTN_Y1 - 2, C2D_Color32(38, 44, 62, 255));
    draw_text(IPBTN_X0 + 10, 8, 0.40f, hot, "IP");

    draw_text(4, 17, 0.40f, aiming ? good : dim, "aim: %s   yaw %+5.2f pitch %+5.2f",
              aiming ? "TOUCH" : (has_cstick ? "nub" : "buttons"),
              (double)yaw, (double)pitch);
    draw_text(4, 30, 0.40f, dim, "slow %s  estop %s  gel %s  ir %s  find %s",
              key_btn_name(keymap_get(&kmap, ACT_SLOW, 0)),
              key_btn_name(keymap_get(&kmap, ACT_ESTOP, 0)),
              key_btn_name(keymap_get(&kmap, ACT_FIRE_GEL, 0)),
              key_btn_name(keymap_get(&kmap, ACT_FIRE_IR, 0)),
              key_btn_name(keymap_get(&kmap, ACT_FIND, 0)));

    /* rings and crosshair first, then the pointer on top */
    C2D_DrawCircle(aim_pad.cx, aim_pad.cy, 0.0f, r, ring, ring, ring, ring);
    C2D_DrawCircle(aim_pad.cx, aim_pad.cy, 0.0f, (float)aim_pad.deadzone + 1.0f,
                   cross, cross, cross, cross);
    C2D_DrawLine(aim_pad.cx - r, aim_pad.cy, cross, aim_pad.cx + r, aim_pad.cy,
                 cross, 1.0f, 0.0f);
    C2D_DrawLine(aim_pad.cx, aim_pad.cy - r, cross, aim_pad.cx, aim_pad.cy + r,
                 cross, 1.0f, 0.0f);
    if (aiming) {
        u32 ptr = C2D_Color32(240, 200, 80, 255);
        float ex = aim_pad.cx + yaw * r;
        float ey = aim_pad.cy - pitch * r;
        C2D_DrawLine(aim_pad.cx, aim_pad.cy, ptr, ex, ey, ptr, 2.0f, 0.0f);
        C2D_DrawCircleSolid(ex, ey, 0.0f, 4.0f, ptr);
    }

    float fy = aim_pad.cy + aim_pad.saturate + 6; /* below the ring */
    draw_text(4, fy, 0.40f, dim, "%s  %s",
              connected ? "connected" : "not connected", note);
    /* Video state on its own line (fy+26) so a stalled stream is visible at a
     * glance without colliding with the note line (fy) or SLOW/E-STOP (fy+13). */
    if (video_started) {
        char vstat[96];
        mvdvideo_status(vstat, sizeof vstat);
        u32 vcol = mvdvideo_state() == MV_VID_LIVE ? good :
                   mvdvideo_state() == MV_VID_UNSUPPORTED ? bad : dim;
        draw_text(4, fy + 26, 0.40f, vcol, "%s", vstat);
    }
    if (act_held(held, ACT_SLOW)) draw_text(4, fy + 13, 0.40f, hot, "SLOW MODE");
    if (act_held(held, ACT_ESTOP)) draw_text(120, fy + 13, 0.40f, bad, "E-STOP");
    if ((use_stock && swl.state == SW_FAILSAFE) || sess.state == ST_FAILSAFE)
        draw_text(4, 224, 0.45f, bad, "FAILSAFE - sticks zeroed");
}

/* The mapping screen.  Touch a row half, press a button; every change saves
 * to the SD card at once (SAVE re-writes on demand, RESET restores defaults). */
static void render_setup(void) {
    u32 white = C2D_Color32(230, 230, 230, 255);
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);
    u32 warn = C2D_Color32(240, 200, 80, 255);
    static const char *keys[4] = { "SAVE", "RESET", "C-STICK", "EXIT" };

    draw_text(4, 2, 0.42f, hot, "Buttons: touch a row, press a button");
    draw_text(4, 17, 0.38f, dim, "left half primary, right half secondary");
    draw_text(4, 30, 0.38f, dim, "press again to unbind - changes save at once");

    for (int a = 0; a < N_ACT; a++) {
        float y = SETUP_ROW_Y0 + a * SETUP_ROW_H;
        int on = capture_act == a;
        if (on)
            C2D_DrawRectSolid(0, y - 1, 0.0f, 320, SETUP_ROW_H - 1,
                              C2D_Color32(52, 44, 22, 255));
        draw_text(4, y, 0.40f, on ? warn : white, "%-11s", key_act_name((act_t)a));
        draw_text(112, y, 0.40f, on ? warn : white, "%-8s",
                  key_btn_name(keymap_get(&kmap, (act_t)a, 0)));
        draw_text(176, y, 0.40f, on ? warn : dim, "%-8s",
                  key_btn_name(keymap_get(&kmap, (act_t)a, 1)));
        if (on)
            draw_text(250, y, 0.40f, warn, "<- press");
    }

    int foot = SETUP_ROW_Y0 + N_ACT * SETUP_ROW_H;
    for (int i = 0; i < 4; i++) {
        C2D_DrawRectSolid(i * 80 + 2, foot + 1, 0.0f, 76, 13,
                          C2D_Color32(38, 44, 62, 255));
        draw_text(i * 80 + 10, foot + 2, 0.40f, hot, "%s", keys[i]);
    }
    draw_text(4, foot + 15, 0.38f, dim, "C stick %s   %s",
              has_cstick ? "on" : "OFF (D-pad aims)", note);
}

/* The manual IP entry screen: buffer readout on top, 3x4 digit grid, OK /
 * CANCEL at the right.  Touch-only — it replaces the aim pad while open. */
static void render_ip_entry(void) {
    u32 white = C2D_Color32(230, 230, 230, 255);
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);
    u32 key = C2D_Color32(38, 44, 62, 255);
    static const char grid[4][3] = {
        { '1', '2', '3' },
        { '4', '5', '6' },
        { '7', '8', '9' },
        { '.', '0', 'B' },
    };
    int r, c;

    draw_text(4, 2, 0.42f, hot, "Robot IP  (STA: type the address your router gave it)");
    /* buffer readout */
    C2D_DrawRectSolid(4, 16, 0.0f, 312, 16, C2D_Color32(20, 24, 34, 255));
    draw_text(8, 17, 0.45f, white, "%s%s", ipbuf, ipbuf_len < IP_MAXLEN - 1 ? "_" : "");

    for (r = 0; r < 4; r++) {
        for (c = 0; c < 3; c++) {
            int x = IPGRID_X0 + c * IPKEY_W;
            int y = IPGRID_Y0 + r * IPKEY_H;
            C2D_DrawRectSolid(x + 1, y + 1, 0.0f, IPKEY_W - 3, IPKEY_H - 3, key);
            draw_text(x + 18, y + 8, 0.5f, white, "%c", grid[r][c]);
        }
    }
    C2D_DrawRectSolid(181, IPGRID_Y0 + 1, 0.0f, 138, IPKEY_H - 3,
                      C2D_Color32(28, 62, 38, 255));
    draw_text(228, IPGRID_Y0 + 8, 0.5f, white, "OK");
    C2D_DrawRectSolid(181, IPGRID_Y0 + IPKEY_H + 7, 0.0f, 138, IPKEY_H - 3, key);
    draw_text(214, IPGRID_Y0 + IPKEY_H + 14, 0.5f, white, "CANCEL");

    draw_text(4, 178, 0.40f, dim,
              "saved to SD as robot_ip.txt; find action re-discovers");
    draw_text(4, 191, 0.40f, dim, "AP mode is always 192.168.2.1 (AP preset)");
    draw_text(4, 216, 0.40f, dim, "%s", note);
}

/* ---- video pipeline ------------------------------------------------------
 * Both scenarios end in the same place: streambuf reassembles Annex-B into
 * whole NALs, mvdvideo feeds MVD behind the pixel-budget gate.  They differ
 * only in where the bytes come from -- the stock link's type-2 payloads, or
 * the proxy box's datagrams on RM3DS_VIDEO_PORT. */

static void video_nal_sink(const uint8_t *nal, size_t len, void *ctx) {
    (void)ctx;
    mvdvideo_feed(nal, len);
}

static void video_chunk_sink(const uint8_t *body, int len, void *ctx) {
    (void)ctx;
    streambuf_feed(&vsb, body, (size_t)len);
}

/* Bring the decoder up for the chosen scenario.  Called when the startup
 * menu is answered; safe to call again (it tears the old pipeline down). */
static void video_apply(void) {
    streambuf_reset(&vsb);
    if (video_started) {
        mvdvideo_exit();
        video_started = 0;
    }
    swl.video_sink = NULL;
    if (mvdvideo_init() != 0) {
        snprintf(note, sizeof note, "video: %s", mvdvideo_err());
        return;
    }
    video_started = 1;
    streambuf_init(&vsb, vsb_buf, sizeof vsb_buf, video_nal_sink, NULL);
    if (video_mode == VIDEO_ROBOT) {
        swl.video_sink = video_chunk_sink; /* stock type-2 payloads */
        snprintf(note, sizeof note, "video: robot stream (SPS must be <= %u px)",
                 (unsigned)MVDVIDEO_PIXEL_BUDGET);
    } else {
        if (rm3ds_video_open(RM3DS_VIDEO_PORT) != 0) {
            snprintf(note, sizeof note, "video: listen bind failed (port %d)",
                     RM3DS_VIDEO_PORT);
            return;
        }
        snprintf(note, sizeof note, "video: proxy box, listening on UDP %d",
                 RM3DS_VIDEO_PORT);
    }
}

/* The startup video-scenario choice, shown at every start: tap one side, or
 * START to keep the highlighted (last saved) choice. */
static void render_video_menu(void) {
    u32 white = C2D_Color32(230, 230, 230, 255);
    u32 dim = C2D_Color32(140, 140, 140, 255);
    u32 hot = C2D_Color32(120, 200, 255, 255);
    u32 key = C2D_Color32(38, 44, 62, 255);
    u32 sel = C2D_Color32(28, 62, 38, 255);

    draw_text(4, 2, 0.42f, hot, "Video: how should the 3DS get it?");
    C2D_DrawRectSolid(6, 18, 0.0f, 150, 58,
                      video_mode == VIDEO_ROBOT ? sel : key);
    draw_text(12, 22, 0.42f, white, "ROBOT RES");
    draw_text(12, 38, 0.36f, dim, "decode the stock stream");
    draw_text(12, 50, 0.36f, dim, "robot needs <= 864x480");
    C2D_DrawRectSolid(164, 18, 0.0f, 150, 58,
                      video_mode == VIDEO_PROXY ? sel : key);
    draw_text(170, 22, 0.42f, white, "PROXY BOX");
    draw_text(170, 38, 0.36f, dim, "box transcodes + pushes");
    draw_text(170, 50, 0.36f, dim, "to UDP 41621");
    draw_text(4, 84, 0.38f, dim, "tap one to choose - saved to settings.txt");
    draw_text(4, 97, 0.38f, dim, "START keeps the highlighted choice");
    draw_text(4, 216, 0.40f, dim, "%s", note);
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

/* The nub is the one control that may simply not be there: the original 2DS has
 * no C stick at all, and an original 3DS reads it through an IR pad whose
 * service can fail.  irrst succeeding is not proof the nub reports anything, so
 * this is also a switch the player can flip when the readings look dead. */
static void set_cstick(int want) {
    if (!want) {
        has_cstick = 0;
        snprintf(note, sizeof note, "C stick off - D-pad aims");
        return;
    }
    if (!irrst_up) {
        if (R_FAILED(irrstInit())) {
            snprintf(note, sizeof note, "C stick: irrst init failed");
            return;
        }
        irrst_up = 1;
    }
    has_cstick = 1;
    snprintf(note, sizeof note, "C stick on");
}

int main(void) {
    gfxInitDefault();
    C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
    C2D_Init(C2D_DEFAULT_MAX_OBJECTS);
    C2D_Prepare();
    gbuf = C2D_TextBufNew(4096);
    scr_top = C2D_CreateScreenTarget(GFX_TOP, GFX_LEFT);
    scr_bottom = C2D_CreateScreenTarget(GFX_BOTTOM, GFX_LEFT);

    hidInit();
    irrst_up = R_SUCCEEDED(irrstInit());
    has_cstick = irrst_up;
    aim_pad_default(&aim_pad);

    /* The button map is a plain-text file on the SD card.  There is no appInit()
     * here, so sdmc:/ has to be mounted by hand: fsInit() plus the archive
     * mount appInit would otherwise do.  Loaded after the nub check, because the
     * default map depends on whether the nub is there. */
    fsInit();
    if (R_FAILED(archiveMountSdmc()))
        snprintf(note, sizeof note, "SD not mounted - using default buttons");
    else {
        keymap_load();
        settings_load();
    }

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
            C2D_SceneBegin(scr_bottom);
            draw_text(4, 100, 0.42f, C2D_Color32(160, 160, 160, 255), "%s", note);
            C3D_FrameEnd(0);
        }
        goto cleanup_netfail;
    }

    session_init(&sess, IP_PRESET[ip_index]);
    swlink_init(&swl, IP_PRESET[ip_index]);
    /* A manually typed address from a previous run beats the compiled
     * presets: the router's lease is what changed last time. */
    robot_ip_load();

    u32 fire_cooldown = 0;
    u64 recenter_at = 0;
    int touch_was = 0;

    while (aptMainLoop()) {
        gspWaitForVBlank();
        hidScanInput();
        u32 held = hidKeysHeld();
        u32 pressed = hidKeysDown();

        /* A tap is a touch that just started: without that edge a finger
         * resting on the screen would keep re-selecting rows. */
        touchPosition tp = { 0, 0 };
        hidTouchRead(&tp);
        int touching = (tp.px || tp.py);
        int tap = touching && !touch_was;
        touch_was = touching;

        /* ---- the mapping screen takes the input while it is open ---- */
        int consumed = 0;
        if (video_menu_open) {
            /* The startup video-scenario choice is modal too: nothing drives
             * until it is answered.  Tap a side to choose, START keeps the
             * highlighted (last saved) one. */
            if (tap) {
                if (tp.py >= 18 && tp.py <= 76 && tp.px < 320) {
                    video_mode = tp.px < 160 ? VIDEO_ROBOT : VIDEO_PROXY;
                    settings_save();
                    video_apply();
                    video_menu_open = 0;
                    consumed = 1;
                }
            } else if (pressed & KEY_START) {
                settings_save();
                video_apply();
                video_menu_open = 0;
                consumed = 1;
            }
        } else if (ip_open) {
            /* The keypad screen is modal: taps edit the buffer, buttons do
             * nothing until OK or CANCEL closes it. */
            if (tap) {
                int k = ipkey_at(tp.px, tp.py);
                if (k == 'o') {
                    robot_ip_apply();
                    ip_open = 0;
                } else if (k == 'c') {
                    ip_open = 0;
                    snprintf(note, sizeof note, "IP entry cancelled");
                } else if (k == 8) {
                    ipbuf_back(ipbuf, &ipbuf_len);
                } else if (k) {
                    ipbuf_push(ipbuf, &ipbuf_len, (char)k);
                }
                consumed = 1;
            }
        } else if (setup_open) {
            if (tap) {
                setup_key_t k = setup_key_at(tp.px, tp.py);
                int row = setup_row_at(tp.py);
                if (k == SK_SAVE) {
                    keymap_save();
                    consumed = 1;
                } else if (k == SK_RESET) {
                    keymap_default(&kmap, has_cstick);
                    keymap_save();
                    capture_act = -1;
                    snprintf(note, sizeof note, "defaults restored - saved");
                    consumed = 1;
                } else if (k == SK_CSTICK) {
                    set_cstick(!has_cstick);
                    consumed = 1;
                } else if (k == SK_EXIT) {
                    setup_open = 0;
                    capture_act = -1;
                    consumed = 1;
                } else if (row >= 0) {
                    capture_act = row;
                    capture_slot = setup_slot_at(tp.px);
                    consumed = 1;
                }
            }
            /* Capture: the next button press belongs to the armed row, not to
             * the action it normally drives.  Every change is written to the SD
             * card immediately: a player who closes the screen with EXIT, or
             * the app with HOME, must not lose a mapping they just made. */
            if (capture_act >= 0 && !consumed) {
                for (int b = BTN_A; b < N_BTN; b++) {
                    if (!(pressed & key_btn_bit((btn_t)b)))
                        continue;
                    act_t a = (act_t)capture_act;
                    if (keymap_get(&kmap, a, capture_slot) == (btn_t)b) {
                        keymap_bind(&kmap, a, capture_slot, BTN_NONE);
                        keymap_save();
                        snprintf(note, sizeof note, "%s unbound - saved",
                                 key_act_name(a));
                    } else {
                        keymap_bind(&kmap, a, capture_slot, (btn_t)b);
                        keymap_save();
                        snprintf(note, sizeof note, "%s = %s - saved",
                                 key_act_name(a), key_btn_name((btn_t)b));
                    }
                    capture_act = -1;
                    consumed = 1;
                    break;
                }
            }
        } else if (tap && setup_open_at(tp.px, tp.py)) {
            setup_open = 1;
            capture_act = -1;
        } else if (tap && ip_open_at(tp.px, tp.py)) {
            ip_entry_open();
        }

        /* ---- session actions ---- */
        if (!consumed) {
            if (act_pressed(pressed, ACT_CONNECT)) {
                if (use_stock ? swl.state == SW_IDLE : sess.state == ST_IDLE)
                    link_start();
                else
                    link_stop_all();
            }
            if (act_pressed(pressed, ACT_FIND)) {
                /* Blocking on purpose: ~1 s when the SN advertisement finds
                 * it, ~4 s worst case.  The link is stopped first so the
                 * sweep's manage probes do not fight the live session, and
                 * the found address replaces the preset in both links. */
                disc_result_t dr;
                int was = (use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE);

                link_stop_all();
                if (disc_find(&dr)) {
                    char ip[16];
                    snprintf(ip, sizeof ip, "%u.%u.%u.%u",
                             (unsigned)((dr.ip >> 24) & 0xff), (unsigned)((dr.ip >> 16) & 0xff),
                             (unsigned)((dr.ip >> 8) & 0xff), (unsigned)(dr.ip & 0xff));
                    snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", ip);
                    snprintf(swl.robot_ip, sizeof(swl.robot_ip), "%s", ip);
                    ip_is_manual = 0;
                    link_start();
                    if (dr.sn[0])
                        snprintf(note, sizeof note, "found %s  SN %s", ip, dr.sn);
                    else if (dr.by_rbi)
                        snprintf(note, sizeof note, "found %s%s (RBI 45678)", ip,
                                 dr.is_pairing ? ", pairing" : "");
                    else
                        snprintf(note, sizeof note, "found %s (answered 10607)", ip);
                } else {
                    if (was) link_start();
                    snprintf(note, sizeof note, "no robot found - check WiFi");
                }
            }
            if (act_pressed(pressed, ACT_IP_SET)) {
                ip_entry_open();
            }
            if (act_pressed(pressed, ACT_IP_NEXT)) {
                ip_index = (ip_index + 1) % N_IP;
                int was = (use_stock ? swl.state != SW_IDLE : sess.state != ST_IDLE);
                link_stop_all();
                snprintf(sess.robot_ip, sizeof(sess.robot_ip), "%s", IP_PRESET[ip_index]);
                snprintf(swl.robot_ip, sizeof(swl.robot_ip), "%s", IP_PRESET[ip_index]);
                ip_is_manual = 0;
                if (was) link_start();
                snprintf(note, sizeof note, "target %s %s", IP_LABEL[ip_index],
                         IP_PRESET[ip_index]);
            }
            if (act_pressed(pressed, ACT_LINK)) {
                link_stop_all();
                use_stock = !use_stock;
            }
            if (act_pressed(pressed, ACT_SETUP)) {
                setup_open = !setup_open;
                capture_act = -1;
            }
            if (act_pressed(pressed, ACT_TELEMETRY)) {
                telemetry_shown = !telemetry_shown;
                settings_save();
                snprintf(note, sizeof note, "telemetry %s",
                          telemetry_shown ? "shown" : "hidden");
            }
        }

        /* ---- drive + aim ----
         * Circle pad: forward + strafe.  Aim comes from the nub and/or the
         * bound buttons, and a finger on the pad replaces both — the app aims
         * by finger too, and the pad is the only analog aim device a nub-less
         * handheld has.  The stock stick frame has no gimbal-yaw channel: the
         * app aims by rotating the chassis (ch6), see NOTES/14 §1.9. */
        circlePosition pad = { 0, 0 };
        hidCircleRead(&pad);
        /* HID convention (3dbrew): the circle pad's dy is POSITIVE when the pad
         * is pushed up — the opposite of screen coordinates.  The old sign here
         * made up = backward, which is what the player reported inverted. */
        float fwd = stick_norm(pad.dy);     /* pad up = forward */
        float strafe = -stick_norm(pad.dx); /* pad left = strafe left (dx + = right) */
        float yaw = 0, pitch = 0;
        if (has_cstick) {
            circlePosition cs = { 0, 0 };
            hidCstickRead(&cs);
            yaw = stick_norm(cs.dx);    /* right = clockwise seen from above */
            pitch = -stick_norm(cs.dy); /* up = head up */
        }
        yaw += btn_axis(held, ACT_YAW_LEFT, ACT_YAW_RIGHT);
        pitch += btn_axis(held, ACT_PITCH_DOWN, ACT_PITCH_UP);
        yaw = clamp1(yaw);
        pitch = clamp1(pitch);

        float t_yaw = 0, t_pitch = 0;
        int aiming = !setup_open && !ip_open && !video_menu_open &&
                     aim_from_touch(tp.px, tp.py, &aim_pad, &t_yaw, &t_pitch);
        if (aiming) {
            yaw = t_yaw;
            pitch = t_pitch;
        }

        float speed = act_held(held, ACT_SLOW) ? 0.4f : 1.0f;
        if (act_held(held, ACT_ESTOP) || setup_open || ip_open || video_menu_open)
            fwd = strafe = yaw = pitch = 0; /* opening a screen stops the robot */

        if (use_stock) {
            int16_t off[STICK_CHANNELS] = { 0 };
            off[0] = (int16_t)(strafe * STICK_TRAVEL * speed); /* + = left */
            off[1] = (int16_t)(fwd * STICK_TRAVEL * speed);    /* + = forward */
            off[4] = (int16_t)(pitch * STICK_TRAVEL * speed);  /* + = up */
            off[6] = (int16_t)(yaw * STICK_TRAVEL * speed);    /* + = clockwise */
            /* Bit 85 is a level, not an edge: hold it and the launcher keeps
             * feeding (NOTES/14 §1.9).  Bit 85 is the gel trigger and the only
             * verified stock fire; the IR laser has no stock-path wire (the
             * 3f cmdset is not relayed on 10607), so ACT_FIRE_IR is bridge-only. */
            swlink_stick_fire(&swl, off,
                              (setup_open || ip_open || video_menu_open)
                                  ? 0 : act_held(held, ACT_FIRE_GEL));
        } else if (session_is_active(&sess)) {
            session_keepalive(&sess, fwd * DRIVE_MAX * speed,
                              strafe * DRIVE_MAX * speed,
                              -yaw * TURN_MAX * speed,  /* SDK z+ is CCW */
                              0.0f, pitch * AIM_MAX * speed);
        }

        u64 now = osGetTime();
        if (use_stock) {
            /* Fixed key, not a binding: the hdvt VIRTUAL_BUS replay is a
             * fallback for when 48/08 does not arrive on its own, and the
             * automatic path is swlink_subscribe() inside swlink_tick(). */
            if (!setup_open && (pressed & KEY_Y))
                swlink_arm_telemetry(&swl);
        } else if (session_is_active(&sess) && !setup_open) {
            /* 3f/51 payload u8 (type<<4)|(count&0x0f): type 0 = gel, type 1 =
             * IR (rm_module.py Gun.set_cmd_fire; rm_ctrl.py:1276-1280).  Both
             * are bindings now — the IR one used to be a fixed R handler. */
            if (act_pressed(pressed, ACT_FIRE_GEL) && now > fire_cooldown) {
                duml_cmd_t c;
                duml_cmd_fire(&c, 0, 1);
                session_send(&sess, &c, 1);
                fire_cooldown = (u32)(now + 250);
            }
            if (act_pressed(pressed, ACT_FIRE_IR) && now > fire_cooldown) {
                duml_cmd_t c;
                duml_cmd_fire(&c, 1, 1);
                session_send(&sess, &c, 1);
                fire_cooldown = (u32)(now + 250);
            }
            /* Bridge-only extra, not remappable: the gimbal recenter command
             * has no stock-path equivalent. */
            if ((pressed & KEY_Y) && now > recenter_at && !sess.return_center) {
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

        /* Proxy-box video: the 3DS only listens, the box pushes.  Drain a
         * bounded number of datagrams per frame so a busy stream cannot
         * starve the input loop; the rest waits in the socket buffer. */
        if (video_started && video_mode == VIDEO_PROXY) {
            uint8_t vbuf[1600];
            for (int i = 0; i < 16; i++) {
                int n = rm3ds_video_recv(vbuf, (int)sizeof vbuf);
                if (n <= 0)
                    break;
                streambuf_feed(&vsb, vbuf, (size_t)n);
            }
        }

        /* ---- render ---- */
        C2D_TextBufClear(gbuf);
        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C2D_TargetClear(scr_top, C2D_Color32(16, 16, 22, 255));
        C2D_TargetClear(scr_bottom, C2D_Color32(16, 16, 22, 255));
        C2D_SceneBegin(scr_top);
        render_log(use_stock ? render_top_stock() : render_top());
        C2D_SceneBegin(scr_bottom);
        if (video_menu_open)
            render_video_menu();
        else if (ip_open)
            render_ip_entry();
        else if (setup_open)
            render_setup();
        else
            render_bottom(held, aiming, yaw, pitch);
        C3D_FrameEnd(0);
        /* Video covers the top screen only when frames are actually flowing:
         * the blit lands after this frame's C2D HUD draw, so a stalled
         * stream leaves the last good picture (or the HUD) up, not garbage. */
        if (video_started && mvdvideo_take_fresh())
            mvdvideo_blit_top();
    }

    link_stop_all();
    if (video_started) {
        mvdvideo_exit();
        video_started = 0;
    }
    rm3ds_net_exit();
cleanup_netfail:
    if (irrst_up) irrstExit();
    C2D_TextBufDelete(gbuf);
    C2D_Fini();
    C3D_Fini();
    gfxExit();
    return 0;
}
