/*
 * Host tests for the mapping + touch-aim layer.  These are the parts of the
 * control path that decide what the robot receives, and they run on hardware
 * we cannot test on, so they are pinned here.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "input.h"

static int fails;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
            fails++;                                                       \
        }                                                                  \
    } while (0)

static int nearf(float a, float b)
{
    return fabsf(a - b) < 0.001f;
}

/* ------------------------------------------------------------ defaults -- */

static void test_defaults(void)
{
    keymap_t m;

    /* With the nub working, the D-pad stays free: nothing is stolen from it. */
    keymap_default(&m, 1);
    CHECK(keymap_get(&m, ACT_YAW_LEFT, 0) == BTN_NONE);
    CHECK(keymap_get(&m, ACT_YAW_RIGHT, 0) == BTN_NONE);
    CHECK(keymap_get(&m, ACT_PITCH_UP, 0) == BTN_NONE);
    /* gel keeps the verified trigger default (ZR = stick bit 85); the IR laser
     * takes R, the key the fixed handler used before the split */
    CHECK(keymap_get(&m, ACT_FIRE_GEL, 0) == BTN_ZR);
    CHECK(keymap_get(&m, ACT_FIRE_IR, 0) == BTN_R);
    CHECK(keymap_get(&m, ACT_ESTOP, 0) == BTN_A);
    CHECK(keymap_get(&m, ACT_SLOW, 0) == BTN_L);
    CHECK(keymap_get(&m, ACT_CONNECT, 0) == BTN_START);
    CHECK(keymap_get(&m, ACT_IP_NEXT, 0) == BTN_SELECT);
    CHECK(keymap_get(&m, ACT_LINK, 0) == BTN_B);
    /* telemetry defaults to X: the one face button free on every variant */
    CHECK(keymap_get(&m, ACT_TELEMETRY, 0) == BTN_X);

    /* No nub: the D-pad has to carry yaw and pitch, or the robot cannot turn.
     * This is the original-3DS / 2DS case the whole feature exists for. */
    keymap_default(&m, 0);
    CHECK(keymap_get(&m, ACT_YAW_LEFT, 0) == BTN_DLEFT);
    CHECK(keymap_get(&m, ACT_YAW_RIGHT, 0) == BTN_DRIGHT);
    CHECK(keymap_get(&m, ACT_PITCH_UP, 0) == BTN_DUP);
    CHECK(keymap_get(&m, ACT_PITCH_DOWN, 0) == BTN_DDOWN);
    /* and the rest of the map is unchanged by that choice */
    CHECK(keymap_get(&m, ACT_FIRE_GEL, 0) == BTN_ZR);
    CHECK(keymap_get(&m, ACT_FIRE_IR, 0) == BTN_R);
    CHECK(keymap_get(&m, ACT_CONNECT, 0) == BTN_START);
    CHECK(keymap_get(&m, ACT_TELEMETRY, 0) == BTN_X);

    /* Every action name round-trips, so the save file and the on-screen table
     * cannot drift apart from the enum. */
    for (int a = 0; a < N_ACT; a++)
        CHECK(key_act_from_name(key_act_name((act_t)a)) == a);
    for (int b = 0; b < N_BTN; b++)
        CHECK((int)key_btn_from_name(key_btn_name((btn_t)b)) == b);
    CHECK(key_act_from_name("nope") == -1);
    CHECK(key_btn_from_name("nope") == BTN_NONE);
    CHECK(key_btn_from_name(NULL) == BTN_NONE);
}

/* ------------------------------------------------------------- binding -- */

static void test_binding(void)
{
    keymap_t m;

    keymap_default(&m, 1);
    CHECK(keymap_bind(&m, ACT_FIRE_GEL, 1, BTN_A) == 0);
    CHECK(keymap_get(&m, ACT_FIRE_GEL, 1) == BTN_A);

    /* A button cannot serve two actions: binding A to yaw_left has to take it
     * away from whatever already owns it (estop by default, and the secondary
     * slot we just set), not leave both live. */
    CHECK(keymap_bind(&m, ACT_YAW_LEFT, 0, BTN_A) == 0);
    CHECK(keymap_get(&m, ACT_YAW_LEFT, 0) == BTN_A);
    CHECK(keymap_get(&m, ACT_FIRE_GEL, 1) == BTN_NONE);
    CHECK(keymap_get(&m, ACT_ESTOP, 0) != BTN_A);
    CHECK(keymap_get(&m, ACT_ESTOP, 0) == BTN_NONE);

    /* Unbinding, and bad arguments. */
    CHECK(keymap_bind(&m, ACT_YAW_LEFT, 0, BTN_NONE) == 0);
    CHECK(keymap_get(&m, ACT_YAW_LEFT, 0) == BTN_NONE);
    CHECK(keymap_bind(&m, ACT_FIRE_GEL, 2, BTN_A) == -1);
    CHECK(keymap_bind(&m, N_ACT, 0, BTN_A) == -1);
    CHECK(keymap_bind(&m, ACT_FIRE_GEL, 0, N_BTN) == -1);
    CHECK(keymap_bind(NULL, ACT_FIRE_GEL, 0, BTN_A) == -1);
    CHECK(keymap_get(NULL, ACT_FIRE_GEL, 0) == BTN_NONE);
}

/* ----------------------------------------------------------- save file -- */

static void test_save_file(void)
{
    keymap_t m, back;
    char buf[4096];
    char err[128];
    int n;

    keymap_default(&m, 0);
    keymap_bind(&m, ACT_FIRE_GEL, 1, BTN_L);
    n = keymap_format(&m, buf, sizeof(buf));
    CHECK(n > 0);
    CHECK((int)strlen(buf) == n);

    keymap_default(&back, 1);
    CHECK(keymap_parse(&back, buf, err, sizeof(err)) == 0);
    CHECK(err[0] == '\0');
    for (int a = 0; a < N_ACT; a++) {
        CHECK(keymap_get(&back, (act_t)a, 0) == keymap_get(&m, (act_t)a, 0));
        CHECK(keymap_get(&back, (act_t)a, 1) == keymap_get(&m, (act_t)a, 1));
    }

    /* Hand-edited file: comments, blank lines, CRLF, one and two buttons. */
    keymap_default(&back, 1);
    CHECK(keymap_parse(&back,
                       "# my map\r\n"
                       "\n"
                       "   fire_gel = zl   \n"
                       "yaw_left = left a\n"
                       "yaw_right = right b\n", err, sizeof(err)) == 0);
    CHECK(keymap_get(&back, ACT_FIRE_GEL, 0) == BTN_ZL);
    CHECK(keymap_get(&back, ACT_YAW_LEFT, 0) == BTN_DLEFT);
    CHECK(keymap_get(&back, ACT_YAW_LEFT, 1) == BTN_A);
    CHECK(keymap_get(&back, ACT_YAW_RIGHT, 0) == BTN_DRIGHT);

    /* Typos are reported, not swallowed: a silently dead binding is the worst
     * outcome on a console with no keyboard. */
    keymap_default(&back, 1);
    CHECK(keymap_parse(&back, "fire_gel = q\n", err, sizeof(err)) == 1);
    CHECK(strstr(err, "q") != NULL);
    CHECK(keymap_parse(&back, "flame = a\n", err, sizeof(err)) == 1);
    CHECK(strstr(err, "flame") != NULL);
    CHECK(keymap_parse(&back, "fire_gel a\n", err, sizeof(err)) == 1);
    CHECK(keymap_parse(&back, "fire_gel = a\nbogus\n", err, sizeof(err)) == 1);

    /* The pre-split "fire" name is gone: an old save file reports it rather
     * than silently keeping a dead action. */
    keymap_default(&back, 1);
    CHECK(keymap_parse(&back, "fire = zr\n", err, sizeof(err)) == 1);
    CHECK(strstr(err, "fire") != NULL);

    /* "none" is a word, not an unknown button. */
    keymap_default(&back, 1);
    CHECK(keymap_parse(&back, "fire_gel = none\n", err, sizeof(err)) == 0);
    CHECK(keymap_get(&back, ACT_FIRE_GEL, 0) == BTN_NONE);

    /* A buffer that is too small fails instead of writing half a file. */
    CHECK(keymap_format(&m, buf, 8) == -1);
    CHECK(keymap_parse(NULL, "fire_gel = a", NULL, 0) == -1);
}

/* -------------------------------------------------------- touch aim ----- */

static void test_touch_aim(void)
{
    aim_pad_t pad;
    float yaw, pitch;

    aim_pad_default(&pad);
    CHECK(pad.cx == 160 && pad.cy == 100);
    CHECK(pad.saturate > pad.deadzone);

    /* Not touching the pad: the caller keeps the stick's answer. */
    yaw = 0.7f;
    pitch = -0.3f;
    CHECK(aim_from_touch(10, 10, &pad, &yaw, &pitch) == 0);
    CHECK(nearf(yaw, 0.7f) && nearf(pitch, -0.3f));

    /* Centre = neutral, exactly like the Android app's gimbal pad. */
    CHECK(aim_from_touch(pad.cx, pad.cy, &pad, &yaw, &pitch) == 1);
    CHECK(nearf(yaw, 0.0f) && nearf(pitch, 0.0f));

    /* Right of centre turns right; above centre pitches up (screen y is
     * inverted, and getting that backwards is the classic bug here). */
    CHECK(aim_from_touch(pad.cx + pad.saturate, pad.cy, &pad, &yaw, &pitch) == 1);
    CHECK(nearf(yaw, 1.0f) && nearf(pitch, 0.0f));
    CHECK(aim_from_touch(pad.cx, pad.cy - pad.saturate, &pad, &yaw, &pitch) == 1);
    CHECK(nearf(yaw, 0.0f) && nearf(pitch, 1.0f));
    CHECK(aim_from_touch(pad.cx - pad.saturate / 2, pad.cy, &pad, &yaw, &pitch) == 1);
    CHECK(yaw < 0.0f && yaw > -1.0f);
    CHECK(aim_from_touch(pad.cx, pad.cy + pad.saturate / 2, &pad, &yaw, &pitch) == 1);
    CHECK(pitch < 0.0f && pitch > -1.0f);

    /* The ramp starts at the deadzone, not at the centre: half way out is
     * (r-dz)/(saturate-dz), which is what makes the pad usable at low rates. */
    float half = (float)pad.saturate * 0.5f;
    float want = (half - (float)pad.deadzone) / (float)(pad.saturate - pad.deadzone);
    CHECK(aim_from_touch(pad.cx + (int)half, pad.cy, &pad, &yaw, &pitch) == 1);
    CHECK(fabsf(yaw - want) < 0.02f);

    /* Half travel at half the saturation radius, and a monotonic ramp. */
    float prev = -1.0f;
    for (int d = 0; d <= 120; d += 10) {
        CHECK(aim_from_touch(pad.cx + d, pad.cy, &pad, &yaw, &pitch) >= 0);
        if (d > pad.deadzone)
            CHECK(yaw >= prev);
        if (d >= pad.saturate)
            CHECK(nearf(yaw, 1.0f));
        prev = yaw;
    }

    /* A circular field: a diagonal corner is not more command than an edge, and
     * nothing ever exceeds full travel. */
    for (int ty = -150; ty <= 150; ty += 15) {
        for (int tx = -200; tx <= 200; tx += 15) {
            if (aim_from_touch(pad.cx + tx, pad.cy + ty, &pad, &yaw, &pitch)) {
                float mag = sqrtf(yaw * yaw + pitch * pitch);
                CHECK(mag <= 1.0001f);
            }
        }
    }
    /* 45 degrees out at the saturation radius: both axes at 1/sqrt(2). */
    float q = (float)pad.saturate * 0.7071f;
    CHECK(aim_from_touch(pad.cx + (int)q, pad.cy - (int)q, &pad, &yaw, &pitch) == 1);
    CHECK(fabsf(yaw - 0.7071f) < 0.02f && fabsf(pitch - 0.7071f) < 0.02f);

    /* Deadzone still counts as "pad in use", so a resting finger holds the
     * turret instead of handing aim back to the stick. */
    yaw = 0.9f;
    CHECK(aim_from_touch(pad.cx + 2, pad.cy - 2, &pad, &yaw, &pitch) == 1);
    CHECK(nearf(yaw, 0.0f));

    /* Degenerate pad geometry must not divide by zero. */
    aim_pad_t tiny = { 160, 120, 0, 0 };
    CHECK(aim_from_touch(160, 120, &tiny, &yaw, &pitch) == 1);
    CHECK(aim_from_touch(161, 120, &tiny, &yaw, &pitch) >= 0);
    CHECK(aim_from_touch(160, 120, NULL, &yaw, &pitch) == 0);
    CHECK(aim_from_touch(160, 120, &pad, NULL, NULL) == 0);
}

/* ------------------------------------------------- mapping screen hit --- */

static void test_setup_hits(void)
{
    CHECK(setup_row_at(0) == -1);
    CHECK(setup_row_at(SETUP_ROW_Y0 - 1) == -1);
    CHECK(setup_row_at(SETUP_ROW_Y0) == 0);
    CHECK(setup_row_at(SETUP_ROW_Y0 + SETUP_ROW_H - 1) == 0);
    CHECK(setup_row_at(SETUP_ROW_Y0 + SETUP_ROW_H) == 1);
    CHECK(setup_row_at(SETUP_ROW_Y0 + (N_ACT - 1) * SETUP_ROW_H) == N_ACT - 1);
    CHECK(setup_row_at(SETUP_ROW_Y0 + N_ACT * SETUP_ROW_H) == -1);
    CHECK(setup_row_at(100000) == -1);

    int foot = SETUP_ROW_Y0 + N_ACT * SETUP_ROW_H;
    CHECK(foot < 240); /* the footer has to fit on the screen */
    CHECK(setup_key_at(0, foot - 1) == SK_NONE);
    CHECK(setup_key_at(0, foot) == SK_SAVE);
    CHECK(setup_key_at(79, foot) == SK_SAVE);
    CHECK(setup_key_at(80, foot) == SK_RESET);
    CHECK(setup_key_at(159, foot + 5) == SK_RESET);
    CHECK(setup_key_at(160, foot) == SK_CSTICK);
    CHECK(setup_key_at(239, foot) == SK_CSTICK);
    CHECK(setup_key_at(240, foot) == SK_EXIT);
    CHECK(setup_key_at(319, foot + 20) == SK_EXIT);
    CHECK(setup_key_at(300, 240) == SK_NONE);
    CHECK(setup_key_at(-1, foot) == SK_SAVE); /* left edge still SAVE */
    CHECK(setup_key_at(-400, foot) == SK_NONE || setup_key_at(-400, foot) == SK_SAVE);

    /* Binding columns: left half of the row is the primary, right half the
     * secondary, so one touch picks both the action and the slot. */
    CHECK(setup_slot_at(0) == 0);
    CHECK(setup_slot_at(159) == 0);
    CHECK(setup_slot_at(160) == 1);
    CHECK(setup_slot_at(319) == 1);

    /* The way in without a keyboard, and it must not sit inside the aim pad. */
    CHECK(setup_open_at(319, 0) == 1);
    CHECK(setup_open_at(SETUP_BTN_X0, SETUP_BTN_Y1) == 1);
    CHECK(setup_open_at(SETUP_BTN_X0 - 1, SETUP_BTN_Y1) == 0);
    CHECK(setup_open_at(SETUP_BTN_X0, SETUP_BTN_Y1 + 1) == 0);
    aim_pad_t pad;
    aim_pad_default(&pad);
    for (int ty = 0; ty <= SETUP_BTN_Y1; ty++)
        for (int tx = SETUP_BTN_X0; tx < 320; tx++)
            CHECK(aim_from_touch(tx, ty, &pad, &(float){0}, &(float){0}) == 0);
}

/* ------------------------------------------------ manual IP screen hit --- */

static void test_ip_hits(void)
{
    /* The IP button: top band, left of MAP, outside the aim pad's circle. */
    CHECK(ip_open_at(IPBTN_X0, 0) == 1);
    CHECK(ip_open_at(IPBTN_X1, IPBTN_Y1) == 1);
    CHECK(ip_open_at(IPBTN_X0 - 1, 10) == 0);
    CHECK(ip_open_at(IPBTN_X1 + 1, 10) == 0);
    CHECK(ip_open_at(IPBTN_X0, IPBTN_Y1 + 1) == 0);
    aim_pad_t pad;
    aim_pad_default(&pad);
    for (int ty = 0; ty <= IPBTN_Y1; ty++)
        for (int tx = IPBTN_X0; tx <= IPBTN_X1; tx++)
            CHECK(aim_from_touch(tx, ty, &pad, &(float){0}, &(float){0}) == 0);

    /* digit grid: rows of 123/456/789, bottom row . 0 Bk */
    CHECK(ipkey_at(IPGRID_X0, IPGRID_Y0) == '1');
    CHECK(ipkey_at(IPGRID_X0 + IPKEY_W, IPGRID_Y0) == '2');
    CHECK(ipkey_at(IPGRID_X0 + 2 * IPKEY_W, IPGRID_Y0) == '3');
    CHECK(ipkey_at(IPGRID_X0, IPGRID_Y0 + IPKEY_H) == '4');
    CHECK(ipkey_at(IPGRID_X0 + 2 * IPKEY_W, IPGRID_Y0 + 2 * IPKEY_H) == '9');
    CHECK(ipkey_at(IPGRID_X0, IPGRID_Y0 + 3 * IPKEY_H) == '.');
    CHECK(ipkey_at(IPGRID_X0 + IPKEY_W, IPGRID_Y0 + 3 * IPKEY_H) == '0');
    CHECK(ipkey_at(IPGRID_X0 + 2 * IPKEY_W, IPGRID_Y0 + 3 * IPKEY_H) == 8);

    /* OK and CANCEL on the right of the grid */
    CHECK(ipkey_at(180, IPGRID_Y0) == 'o');
    CHECK(ipkey_at(319, IPGRID_Y0 + IPKEY_H - 1) == 'o');
    CHECK(ipkey_at(180, IPGRID_Y0 + IPKEY_H + 6) == 'c');
    CHECK(ipkey_at(319, IPGRID_Y0 + IPKEY_H * 2 + 5) == 'c');

    /* dead zones between and around the keys */
    CHECK(ipkey_at(0, 0) == 0);
    CHECK(ipkey_at(170, IPGRID_Y0) == 0);              /* gap before OK */
    CHECK(ipkey_at(IPGRID_X0, IPGRID_Y0 + 4 * IPKEY_H) == 0);
    CHECK(ipkey_at(IPGRID_X0 + 3 * IPKEY_W, IPGRID_Y0) == 0);
    CHECK(ipkey_at(200, 200) == 0);                    /* below CANCEL */
}

static void test_ip_buffer(void)
{
    char buf[IP_MAXLEN];
    int len;

    ipbuf_reset(buf, &len);
    CHECK(len == 0 && buf[0] == '\0');

    const char *ip = "192.168.1.23";
    for (const char *p = ip; *p; p++)
        CHECK(ipbuf_push(buf, &len, *p) == 1);
    CHECK(strcmp(buf, ip) == 0);
    CHECK(len == (int)strlen(ip));

    /* refuses letters, a leading dot, a doubled dot, and the 15-char cap */
    CHECK(ipbuf_push(buf, &len, 'x') == 0);
    CHECK(ipbuf_push(buf, &len, '.') == 1); /* trailing dot: valid prefix */
    CHECK(ipbuf_push(buf, &len, '.') == 0);
    ipbuf_reset(buf, &len);
    CHECK(ipbuf_push(buf, &len, '.') == 0); /* leading dot refused */
    CHECK(len == 0);
    ipbuf_reset(buf, &len);
    while (len < IP_MAXLEN - 1)
        CHECK(ipbuf_push(buf, &len, '1') == 1);
    CHECK(len == IP_MAXLEN - 1);
    CHECK(ipbuf_push(buf, &len, '2') == 0);

    /* backspace */
    ipbuf_reset(buf, &len);
    ipbuf_push(buf, &len, '7');
    ipbuf_push(buf, &len, '7');
    ipbuf_back(buf, &len);
    CHECK(strcmp(buf, "7") == 0 && len == 1);
    ipbuf_back(buf, &len);
    CHECK(len == 0 && buf[0] == '\0');
    ipbuf_back(buf, &len); /* empty: no-op, not underflow */
    CHECK(len == 0);
}

static void test_ip_parse(void)
{
    uint32_t v = 0xdeadbeef;

    CHECK(ip_parse("192.168.1.23", &v) == 1);
    CHECK(v == 0xC0A80117u);
    CHECK(ip_parse("192.168.2.1", &v) == 1 && v == 0xC0A80201u);
    CHECK(ip_parse("0.0.0.0", &v) == 1 && v == 0);
    CHECK(ip_parse("255.255.255.255", &v) == 1 && v == 0xFFFFFFFFu);
    CHECK(ip_parse("192.168.01.2", &v) == 1); /* leading zero tolerated */

    /* everything else is refused */
    CHECK(ip_parse("192.168.1.256", &v) == 0);
    CHECK(ip_parse("192.168.1", &v) == 0);
    CHECK(ip_parse("192.168.1.2.3", &v) == 0);
    CHECK(ip_parse("192.168.1.", &v) == 0);
    CHECK(ip_parse(".192.168.1.2", &v) == 0);
    CHECK(ip_parse("1234.1.1.1", &v) == 0);
    CHECK(ip_parse("192.168.1.-2", &v) == 0);
    CHECK(ip_parse("", &v) == 0);
    CHECK(ip_parse(NULL, &v) == 0);
    CHECK(ip_parse("192.168.1.2", NULL) == 0);
}

int main(void)
{
    test_defaults();
    test_binding();
    test_save_file();
    test_touch_aim();
    test_setup_hits();
    test_ip_hits();
    test_ip_buffer();
    test_ip_parse();

    if (fails) {
        printf("%d check(s) FAILED\n", fails);
        return 1;
    }
    printf("input: all checks passed\n");
    return 0;
}
