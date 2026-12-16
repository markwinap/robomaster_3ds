/*
 * Input mapping and touch aiming — the part of the control path that has to
 * work on hardware we cannot test on, so it is kept free of ctru and unit
 * tested on the host (tests/test_input.c).
 *
 * Two problems this solves.
 *
 * 1. The C stick (the second nub) is the only thing that turns the chassis and
 *    pitches the turret, and it is the one control the older handhelds read
 *    badly or not at all: on an original 3DS / 2DS the C stick is an IR pad
 *    behind the screen and needs the irrst service, which can fail to init, and
 *    a worn or missing nub reads as nothing.  With no C stick the robot simply
 *    cannot be turned, because the stock stick frame has no separate gimbal-yaw
 *    channel — the app turns the head by rotating the chassis (ch6), see
 *    dji_robomaster_re NOTES/14 §1.9.  So every axis the nub owns has to be
 *    bindable to an ordinary button.  (Driving is not affected: the circle pad
 *    is on every model in the family.)
 * 2. The official Android app aims the turret on the **touch screen**, with the
 *    pad centre as the neutral point.  A 3DS has a touch screen too, and it is
 *    the most precise aim device it owns: a position, not a rate button.
 *
 * Buttons here are our own enum, not ctru KEY_* masks, because this file is
 * compiled on the host for the tests.  main.c converts them with key_btn_bit().
 */
#ifndef RM3DS_INPUT_H
#define RM3DS_INPUT_H

#include <stdint.h>

typedef enum {
    BTN_NONE = 0,
    BTN_A, BTN_B, BTN_X, BTN_Y,
    BTN_L, BTN_R, BTN_ZL, BTN_ZR,
    BTN_START, BTN_SELECT,
    BTN_DUP, BTN_DDOWN, BTN_DLEFT, BTN_DRIGHT,
    N_BTN
} btn_t;

/* Everything the user can put a button on.  The circle pad (drive) and the C
 * stick (when present) are never remapped: they are analog and always live. */
typedef enum {
    ACT_YAW_LEFT,    /* chassis yaw, counter-clockwise (stick ch6 negative) */
    ACT_YAW_RIGHT,   /* chassis yaw, clockwise          (stick ch6 positive) */
    ACT_PITCH_UP,    /* gimbal pitch up                 (stick ch4 positive) */
    ACT_PITCH_DOWN,  /* gimbal pitch down               (stick ch4 negative) */
    /* Two firings, because the two paths carry two different ones and the
     * player asked for both to be mappable.  Gel (type 0) is the verified
     * trigger: stick-frame bit 85 on the stock path (NOTES/14 §1.9, causal),
     * 3f/51 type 0 on the bridge.  IR (type 1) is the laser blaster: bridge
     * 3f/51 type 1 only — the stock path relays no 3f cmdset (falsified), so
     * on stock this action has no wire effect and is documented as such. */
    ACT_FIRE_GEL,    /* gel beads */
    ACT_FIRE_IR,     /* laser / IR blaster */
    ACT_ESTOP,       /* hold: every channel centred */
    ACT_SLOW,        /* hold: speed scaled down */
    ACT_CONNECT,     /* connect / disconnect the live link */
    ACT_FIND,        /* discover the robot's address (SN listen + 10607 sweep) */
    ACT_IP_NEXT,     /* cycle the robot address preset */
    ACT_IP_SET,      /* open the manual IP entry screen (touch keypad) */
    ACT_LINK,        /* toggle stock (10607) <-> bus bridge */
    ACT_SETUP,       /* open the on-console mapping screen */
    ACT_TELEMETRY,   /* toggle the telemetry readouts on the top screen */
    N_ACT
} act_t;

/* One primary and one secondary button per action.  The secondary exists so a
 * binding can be added without taking a button away from something else — the
 * 3DS has 14 mappable buttons and 15 actions, so the defaults leave one button
 * (Y) and the two touch-only actions unbound. */
typedef struct {
    btn_t b[2];
} keybind_t;

typedef struct {
    keybind_t bind[N_ACT];
} keymap_t;

/* The touch aim pad, in bottom-screen pixels.  Like the Android app's gimbal
 * pad, the command is the **offset from the pad centre**, not where the finger
 * is: touch the centre and nothing happens, push out and the rate grows, and
 * past `saturate` it is full travel.  A circular field, so a diagonal corner is
 * not treated as more command than an edge. */
typedef struct {
    int cx, cy;     /* pad centre */
    int saturate;   /* px from centre that commands full travel */
    int deadzone;   /* px from centre that still commands nothing */
} aim_pad_t;

/* ---- names (the save file and the on-screen table both use these) ---- */
const char *key_btn_name(btn_t b);
btn_t key_btn_from_name(const char *name); /* BTN_NONE if unknown */
const char *key_act_name(act_t a);
int key_act_from_name(const char *name);   /* -1 if unknown */

/* Defaults.  With no C stick the D-pad takes the nub's four axes, because it is
 * otherwise unused; with one, it stays free.  Gel fires on ZR: it is the
 * verified trigger on this transport, a trigger under a finger that is not
 * steering, and it needs a deliberate press (NOTES/14 §1.9 verified bit 85
 * fires the gel blaster).  IR (the laser) takes R, the key the fixed handler
 * used before it became mappable.  The session keys keep the letters this
 * build shipped with before mapping existed -- START connect, SELECT address,
 * B transport, L slow, A estop -- so muscle memory survives the change. */
void keymap_default(keymap_t *m, int has_cstick);

/* Set one slot; BTN_NONE unbinds. Returns 0 on success, -1 on bad args. */
int keymap_bind(keymap_t *m, act_t a, int slot, btn_t b);
btn_t keymap_get(const keymap_t *m, act_t a, int slot);

/*
 * Save file, plain text so it can be edited on a PC instead:
 *
 *   # comment
 *   yaw_left = none
 *   fire = zr a
 *
 * One action per line, `name = btn [btn]`.  Unknown actions and unknown button
 * words are counted and reported rather than silently dropped — a typo in a
 * hand-edited file that quietly does nothing is the worst failure here.
 * keymap_parse returns the number of bad lines (0 = clean).
 */
int keymap_parse(keymap_t *m, const char *text, char *err, int errlen);
/* Writes the whole file, including the header comment. Returns the length, or
 * -1 if outlen is too small. */
int keymap_format(const keymap_t *m, char *out, int outlen);

/* ---- touch aiming ---- */

/* The bottom screen is 320x240.  Centre the pad on it and saturate at half the
 * screen height, which leaves the legend and log readable at the edges while
 * still giving full travel well inside the screen. */
void aim_pad_default(aim_pad_t *pad);

/*
 * Touch -> normalised aim.  Returns 1 if the pad is being touched (with the
 * rates set, possibly to 0 inside the deadzone) or 0 if it is not (rates
 * untouched).  yaw follows the finger: touch right = turn right.  pitch is
 * inverted: touch up = head up.  Both are clamped to [-1,1] on a circle, so
 * dx and dy together never exceed full travel.
 */
int aim_from_touch(int tx, int ty, const aim_pad_t *pad, float *yaw, float *pitch);

/* ---- the on-console mapping screen (hit testing only; drawing is main.c) ---- */
#define SETUP_ROW_Y0 46
/* 15 actions x 11 px must leave the footer (buttons + status line) on the
 * 240 px screen: 46 + 15*11 = 211, footer keys run to ~225, status at ~226.
 * The row text is ~10 px at 0.40 scale, so 11 px of pitch still reads — it is
 * one px tighter than before, which is what the gel/IR split costs. */
#define SETUP_ROW_H  11
typedef enum { SK_NONE = 0, SK_SAVE, SK_RESET, SK_CSTICK, SK_EXIT } setup_key_t;

/* Row index for a touch, or -1 if the touch is not on a row. */
int setup_row_at(int ty);
/* Soft key under a touch, in the footer band below the rows.  Four equal bands:
 * save, reset to defaults, toggle the C stick (the nub is missing or worn on
 * the original 2DS and unreliable on the original 3DS, and turning it off hands
 * yaw and pitch to the D-pad bindings), exit. */
setup_key_t setup_key_at(int tx, int ty);
/* Which binding column a touch on a row falls in: 0 = primary, 1 = secondary. */
int setup_slot_at(int tx);
/* The "map" button on the driving screen, which is the only way in without a
 * keyboard.  It sits in the top-right corner, outside the aim pad's circle. */
#define SETUP_BTN_X0 244
#define SETUP_BTN_Y1 30
int setup_open_at(int tx, int ty);

/* ---- the manual IP entry screen (hit testing only; drawing is main.c) ----
 *
 * In STA mode the robot's address is a DHCP lease the router moves, and the
 * presets compiled into main.c go stale.  This screen types an address with
 * the touchscreen instead: a 3x4 digit grid plus OK / CANCEL, with the buffer
 * shown above.  The accepted address is persisted to the SD card so a lease
 * only has to be re-typed when it actually changes. */

/* The "IP" button on the driving screen, left of MAP, outside the aim pad. */
#define IPBTN_X0 196
#define IPBTN_X1 243
#define IPBTN_Y1 30
int ip_open_at(int tx, int ty);

#define IP_MAXLEN 16 /* a dotted quad is at most 15 chars + NUL */

/* Keypad geometry (bottom screen, 320x240): a 3x4 digit grid, keys 50x34 at
 * x 10/60/110, y 34/68/102/136; OK and CANCEL sit at x 180..318 to the
 * right.  main.c draws against the same constants. */
#define IPGRID_X0 10
#define IPGRID_Y0 34
#define IPKEY_W   50
#define IPKEY_H   34

/* Keypad key under a touch: '0'-'9', '.', 8 = backspace,
 * 'o' = OK, 'c' = cancel, 0 = no key here. */
int ipkey_at(int tx, int ty);

/* Buffer editing.  push refuses a second '.', anything non-digit, and the
 * 15-char cap; backspace removes the last char. */
void ipbuf_reset(char *buf, int *len);
int ipbuf_push(char *buf, int *len, char c);
void ipbuf_back(char *buf, int *len);

/* Strict dotted-quad validation: exactly 4 octets of 1..3 digits, each
 * 0..255.  *ip is host order with the first octet in the high byte, the same
 * convention as disc_result_t.ip.  Returns 1 when valid. */
int ip_parse(const char *s, uint32_t *ip);

#endif /* RM3DS_INPUT_H */
