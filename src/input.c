#include "input.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* ---------------------------------------------------------------- names -- */

static const char *const btn_names[N_BTN] = {
    "none",
    "a", "b", "x", "y",
    "l", "r", "zl", "zr",
    "start", "select",
    "up", "down", "left", "right",
};

static const char *const act_names[N_ACT] = {
    "yaw_left", "yaw_right",
    "pitch_up", "pitch_down",
    "fire_gel", "fire_ir", "estop", "slow",
    "connect", "find", "ip_next", "ip_set", "link", "setup", "telemetry",
};

const char *key_btn_name(btn_t b)
{
    /* Only an upper bound is checked: these enums are unsigned on ARM, so a `<
     * 0` guard is dead code, and every value that reaches here comes from the
     * enum or from key_btn_from_name, which cannot return a negative. */
    if (b >= N_BTN)
        return "none";
    return btn_names[b];
}

btn_t key_btn_from_name(const char *name)
{
    int i;

    if (!name)
        return BTN_NONE;
    for (i = 0; i < N_BTN; i++)
        if (strcmp(name, btn_names[i]) == 0)
            return (btn_t)i;
    return BTN_NONE;
}

const char *key_act_name(act_t a)
{
    if (a >= N_ACT)
        return "?";
    return act_names[a];
}

int key_act_from_name(const char *name)
{
    int i;

    if (!name)
        return -1;
    for (i = 0; i < N_ACT; i++)
        if (strcmp(name, act_names[i]) == 0)
            return i;
    return -1;
}

/* ------------------------------------------------------------- keymap --- */

void keymap_default(keymap_t *m, int has_cstick)
{
    int a;

    if (!m)
        return;
    for (a = 0; a < N_ACT; a++) {
        m->bind[a].b[0] = BTN_NONE;
        m->bind[a].b[1] = BTN_NONE;
    }

    /* The nub owns yaw and pitch when it works.  When it does not, the D-pad is
     * the only replacement, so it takes those four axes. */
    if (!has_cstick) {
        m->bind[ACT_YAW_LEFT].b[0] = BTN_DLEFT;
        m->bind[ACT_YAW_RIGHT].b[0] = BTN_DRIGHT;
        m->bind[ACT_PITCH_UP].b[0] = BTN_DUP;
        m->bind[ACT_PITCH_DOWN].b[0] = BTN_DDOWN;
    }

    /* Gel keeps the old fire default (ZR, the verified bit-85 trigger); the IR
     * laser takes R, which was a fixed handler before the split made it a
     * binding.  On the stock path IR has no wire effect — see input.h. */
    m->bind[ACT_FIRE_GEL].b[0] = BTN_ZR;
    m->bind[ACT_FIRE_IR].b[0] = BTN_R;
    m->bind[ACT_ESTOP].b[0] = BTN_A;
    m->bind[ACT_SLOW].b[0] = BTN_L;
    m->bind[ACT_CONNECT].b[0] = BTN_START;
    m->bind[ACT_FIND].b[0] = BTN_ZL;
    m->bind[ACT_IP_NEXT].b[0] = BTN_SELECT;
    /* ip_set defaults to unbound: it is reachable from the driving screen's
     * "IP" corner button, and a player who wants a key can bind it. */
    m->bind[ACT_IP_SET].b[0] = BTN_NONE;
    m->bind[ACT_LINK].b[0] = BTN_B;
    m->bind[ACT_SETUP].b[0] = BTN_NONE; /* touch-only: the MAP corner */
    /* X is the one face button nothing else uses on any console variant (with
     * no C stick the D-pad takes four axes, so only X and Y stay free), which
     * makes it the safe default for the telemetry toggle. */
    m->bind[ACT_TELEMETRY].b[0] = BTN_X;
}

int keymap_bind(keymap_t *m, act_t a, int slot, btn_t b)
{
    int other;

    if (!m || a >= N_ACT || slot < 0 || slot > 1 || b >= N_BTN)
        return -1;

    /* One button cannot command two actions at once: that is how a "dead"
     * binding appears, and it is silent.  Drop it from the other action rather
     * than letting the later poll win.  BTN_NONE is allowed many times. */
    if (b != BTN_NONE) {
        for (other = 0; other < N_ACT; other++) {
            if (other == (int)a)
                continue;
            if (m->bind[other].b[0] == b)
                m->bind[other].b[0] = m->bind[other].b[1];
            if (m->bind[other].b[1] == b)
                m->bind[other].b[1] = BTN_NONE;
        }
    }
    m->bind[a].b[slot] = b;
    return 0;
}

btn_t keymap_get(const keymap_t *m, act_t a, int slot)
{
    if (!m || a >= N_ACT || slot < 0 || slot > 1)
        return BTN_NONE;
    return m->bind[a].b[slot];
}

/* --------------------------------------------------------- save file ---- */

/* Trim in place and skip comments/blank lines. */
static char *trim(char *s)
{
    char *end;

    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n')
        s++;
    end = s + strlen(s);
    while (end > s && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r' ||
                       end[-1] == '\n'))
        *--end = '\0';
    return s;
}

int keymap_parse(keymap_t *m, const char *text, char *err, int errlen)
{
    char line[128];
    const char *p = text;
    int bad = 0;

    if (!m || !text)
        return -1;
    if (err && errlen > 0)
        err[0] = '\0';

    while (p && *p) {
        const char *nl = strchr(p, '\n');
        size_t n = nl ? (size_t)(nl - p) : strlen(p);
        char *s;
        char *eq;
        char *act_word;
        int act;
        int slot;

        if (n >= sizeof(line))
            n = sizeof(line) - 1;
        memcpy(line, p, n);
        line[n] = '\0';
        p = nl ? nl + 1 : p + strlen(p);

        s = trim(line);
        if (*s == '\0' || *s == '#')
            continue;

        eq = strchr(s, '=');
        if (!eq) {
            bad++;
            if (err && errlen > 0 && err[0] == '\0')
                snprintf(err, errlen, "no '=' in: %s", s);
            continue;
        }
        *eq = '\0';
        act_word = trim(s);
        act = key_act_from_name(act_word);
        if (act < 0) {
            bad++;
            if (err && errlen > 0 && err[0] == '\0')
                snprintf(err, errlen, "unknown action: %s", act_word);
            continue;
        }

        slot = 0;
        s = trim(eq + 1);
        while (*s && slot < 2) {
            char *sp = strchr(s, ' ');
            char *word = s;
            btn_t b;

            if (sp) {
                *sp = '\0';
                s = trim(sp + 1);
            } else {
                s = "";
            }
            if (*word == '\0')
                continue;
            b = key_btn_from_name(word);
            if (b == BTN_NONE && strcmp(word, "none") != 0) {
                bad++;
                if (err && errlen > 0 && err[0] == '\0')
                    snprintf(err, errlen, "unknown button: %s", word);
                continue;
            }
            keymap_bind(m, (act_t)act, slot, b);
            slot++;
        }
    }
    return bad;
}

int keymap_format(const keymap_t *m, char *out, int outlen)
{
    int a;
    int used = 0;

    if (!m || !out || outlen <= 0)
        return -1;

    /* Header first, then one line per action.  Written by hand rather than
     * sprintf into a fixed buffer so a short buffer fails cleanly instead of
     * truncating mid-line into a file the console then mis-reads. */
    static const char *const header =
        "# robomaster_3ds button map -- edit on a PC if you like.\n"
        "# one action per line:  name = button [button]\n"
        "# buttons: a b x y l r zl zr start select up down left right none\n"
        "# the circle pad (drive) and the C stick (when present) are always live.\n\n";

    used = snprintf(out, (size_t)outlen, "%s", header);
    if (used < 0 || used >= outlen)
        return -1;

    for (a = 0; a < N_ACT; a++) {
        int n = snprintf(out + used, (size_t)(outlen - used), "%s = %s %s\n",
                         key_act_name((act_t)a),
                         key_btn_name(m->bind[a].b[0]),
                         key_btn_name(m->bind[a].b[1]));
        if (n < 0 || used + n >= outlen)
            return -1;
        used += n;
    }
    return used;
}

/* ------------------------------------------------------- touch aiming --- */

void aim_pad_default(aim_pad_t *pad)
{
    if (!pad)
        return;
    /* Slightly above the middle of the bottom screen: the legend is one line at
     * the top, the status footer and log sit below the circle, and the "map"
     * button is in the top-right corner.  70 px of travel is still finer than
     * the nub, which is the point of aiming by finger. */
    pad->cx = 160;
    pad->cy = 100;
    pad->saturate = 70;
    pad->deadzone = 8;
}

int aim_from_touch(int tx, int ty, const aim_pad_t *pad, float *yaw, float *pitch)
{
    float dx, dy;
    float r;
    float gain;

    if (!pad || !yaw || !pitch)
        return 0;

    dx = (float)(tx - pad->cx);
    dy = (float)(pad->cy - ty); /* screen y grows down; up = positive pitch */
    r = sqrtf(dx * dx + dy * dy);

    /* Anything inside the pad's bounding box counts as "the pad is in use", so
     * a finger resting in the deadzone holds the turret still instead of
     * releasing it to the stick. */
    if (r > (float)pad->saturate)
        return 0;
    if (r <= (float)pad->deadzone) {
        *yaw = 0.0f;
        *pitch = 0.0f;
        return 1;
    }

    if (pad->saturate <= pad->deadzone)
        gain = 1.0f;
    else
        gain = (r - (float)pad->deadzone) / (float)(pad->saturate - pad->deadzone);
    if (gain > 1.0f)
        gain = 1.0f;

    *yaw = dx / r * gain;
    *pitch = dy / r * gain;
    return 1;
}

/* ------------------------------------------------- mapping screen hit --- */

#define SETUP_FOOT_Y (SETUP_ROW_Y0 + N_ACT * SETUP_ROW_H)

int setup_row_at(int ty)
{
    if (ty < SETUP_ROW_Y0)
        return -1;
    if (ty >= SETUP_FOOT_Y)
        return -1;
    return (ty - SETUP_ROW_Y0) / SETUP_ROW_H;
}

setup_key_t setup_key_at(int tx, int ty)
{
    if (ty < SETUP_FOOT_Y || ty >= 240)
        return SK_NONE;
    int band = tx / 80;
    if (tx < 0)
        band = 0;
    if (band > 3)
        band = 3;
    return (setup_key_t)(SK_SAVE + band);
}

int setup_slot_at(int tx)
{
    return tx < 160 ? 0 : 1;
}

int setup_open_at(int tx, int ty)
{
    return tx >= SETUP_BTN_X0 && ty <= SETUP_BTN_Y1;
}

/* ------------------------------------------------- manual IP screen hit --- */

/* Keypad geometry (bottom screen, 320x240):
 *
 *   y 0..30    buffer readout ("IP  192.168.1.23_")
 *   y 34..170  3x4 digit grid, keys 50x34 at x 10/60/110:
 *                  1 2 3        4 5 6        7 8 9        . 0 Bk
 *   x 180..320 OK (y 34..70) and CANCEL (y 76..112)
 *
 * The grid stays left of the aim pad's x-range overlap check: the screen is
 * only shown while ip_open, so nothing else is live underneath it. */

int ipkey_at(int tx, int ty)
{
    if (tx >= 180 && tx < 320) {
        if (ty >= IPGRID_Y0 && ty < IPGRID_Y0 + IPKEY_H * 1)
            return 'o';
        if (ty >= IPGRID_Y0 + IPKEY_H + 6 && ty < IPGRID_Y0 + IPKEY_H * 2 + 6)
            return 'c';
        return 0;
    }
    if (tx < IPGRID_X0 || tx >= IPGRID_X0 + 3 * IPKEY_W ||
        ty < IPGRID_Y0 || ty >= IPGRID_Y0 + 4 * IPKEY_H)
        return 0;
    {
        int col = (tx - IPGRID_X0) / IPKEY_W; /* 0..2 */
        int row = (ty - IPGRID_Y0) / IPKEY_H; /* 0..3 */
        if (row < 3)
            return (char)('1' + row * 3 + col);
        if (col == 0)
            return '.';
        if (col == 1)
            return '0';
        return 8; /* backspace */
    }
}

int ip_open_at(int tx, int ty)
{
    return tx >= IPBTN_X0 && tx <= IPBTN_X1 && ty <= IPBTN_Y1;
}

void ipbuf_reset(char *buf, int *len)
{
    if (!buf || !len)
        return;
    buf[0] = '\0';
    *len = 0;
}

int ipbuf_push(char *buf, int *len, char c)
{
    if (!buf || !len)
        return 0;
    if (*len >= IP_MAXLEN - 1)
        return 0;
    if (c == '.') {
        /* one dot per octet: refuse a leading or doubled one */
        if (*len == 0 || buf[*len - 1] == '.')
            return 0;
    } else if (c < '0' || c > '9') {
        return 0;
    }
    buf[(*len)++] = c;
    buf[*len] = '\0';
    return 1;
}

void ipbuf_back(char *buf, int *len)
{
    if (!buf || !len || *len <= 0)
        return;
    buf[--(*len)] = '\0';
}

int ip_parse(const char *s, uint32_t *ip)
{
    uint32_t out = 0;
    uint32_t v = 0;
    int octets = 0;
    int digits = 0;
    const char *p;

    if (!s || !ip)
        return 0;
    for (p = s;; p++) {
        if (*p >= '0' && *p <= '9') {
            if (++digits > 3)
                return 0;
            v = v * 10 + (uint32_t)(*p - '0');
            continue;
        }
        if (*p != '.' && *p != '\0')
            return 0;
        if (digits < 1 || v > 255)
            return 0;
        out |= v << (8 * (3 - octets)); /* first octet in the high byte */
        octets++;
        digits = 0;
        v = 0;
        if (*p == '\0')
            break;
    }
    if (octets != 4)
        return 0;
    *ip = out;
    return 1;
}
