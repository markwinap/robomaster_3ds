# robomaster_3ds

Drive a DJI RoboMaster S1 from a modded Nintendo 3DS. A libctru homebrew app
that speaks DJI's own wireless protocol over WiFi UDP — the 3DS counterpart of
[robomaster_web](https://github.com/markwinap/robomaster_web).

Two transports, switched live with the `link` action (`B` by default):

```
STOCK (default)  3DS ──UDP 10607──► dji_hdvt_uav on the S1
                 sw_v2 packets + DUML v2 frames, the official app's own
                 01/04 stick frame.  Nothing installed on the robot.

BRIDGE (fallback) 3DS ──UDP 20020/30030──► duml_bus_bridge.py (on the S1)
                 DUML v1 frames ──► abstract unix bus \0/duss/mb/0x906
                 ──► router 0x900 ──► FCs.  Needs the script deployed first.
```

## Why two

The stock path is the default because it needs nothing on the robot: no
script, no key, no SDK service, no firmware change. It is the app's own
session, reproduced — one manage request on UDP 10607 allocates the peer
session, one `3f/09` parameter write enables actuation, three `48/*` frames
subscribe telemetry, and after that the app's actuation frame drives the
robot. Verified live in `dji_robomaster_re/NOTES/14_raw_protocol_spec.md` §1.9.

The bridge path is the fallback because it needs `duml_bus_bridge.py` running
on the robot (`robomaster_web/tools/deploy_bus_bridge.sh`). What it buys is
the parts the stock link does not carry: the full SDK subject telemetry
(battery, velocity, attitude, TOF, ESCs) and the shooter / gimbal-task
commands.

| | stock 10607 | bridge 20020 |
|---|---|---|
| robot-side install | none | python script |
| frame format | DUML v2 (11-byte header) | DUML v1 (11-byte header) |
| drive | `01/04` stick frame, 50 Hz | `3f/21` velocity keepalive |
| gimbal yaw | **no channel** — turn the chassis | yes |
| shooter | stick bit 85 = fire (robot answers `3f/50` SHOOT_EVENT) | gel + IR |
| telemetry | `48/08` DATA_ANALYSIS float set only | full SDK subjects |
| video | arrives (~440 pkt/s), discarded | n/a |

## What the stock path actually sends

SPECIAL / RM_CONTROL — v2 `cmd_type 0x00`, `cmd_set 0x01`, `cmd_id 0x04` —
mobile `0x02` → hdvt `0x09`, inside a type-4 sw_v2 packet, one frame per stick
sample at ~50 Hz. Payload is 11 bytes, an 88-bit little-endian bitfield:
channel *k* at bit `8+11k` (11 bits, centre 1024), **bits 0–1 an engaged-stick
mask that gates actuation** — deflected channels with mask 0 are answered and
ignored — and **bit 85 the fire button**, which the app sets on 155 of its
2 322 stick frames while the robot pushes 16 `RM/SHOOT_EVENT` back. The mask is
derived from the offsets, so it is always 3 the moment any stick moves and 0
when every channel is centred, matching the app's idle constant. (The web
gateway instead sends a constant 3 while driving; both work, and constant 3 is
the configuration driven on hardware — `dji_robomaster_re/NOTES/14_raw_protocol_spec.md` §1.9.)
Channel map, measured on the ground:

```
ch1 chassis forward   + = forward        ch4 gimbal pitch   + = head up
ch0 chassis strafe    + = left           ch6 chassis yaw    + = clockwise
ch2 ch3 ch5  centred in the app, never decoded
```

Travel is ±660 (the app's own measured range). What that travel buys, measured
on the robot and read back from its own 10 Hz `gimbal_pos` push (`NOTES/14`
§1.11) — these are the numbers the HUD prints next to the offsets:

```
ch1  0.65 m/s      ch0  0.15 m/s      ch6  273 deg/s     ch4  21 deg/s
```

They are **not** the SDK commands' wire maxima (±3.5 m/s, ±600 deg/s, 0–540
deg/s), which belong to the wired path and are ~5× / 2.2× / 26× too big here.
Two shape facts follow: strafe is not a scaled copy of forward (same travel,
~4× less motion, nothing at all at 25% travel — the app never sends `ch0` alone
above 27 counts), and yaw is non-linear (25% travel is already 132 deg/s), so a
linear stick mapping under-commands mid-stick. `L` scales travel to 40%.

Before any of that moves the robot, one write has to land. A cold-booted hdvt
answers a byte-perfect `01/04` and never moves until the app's `40/3f/09`
parameter write (236 bytes, to hdvt `0x09`) has been replayed, and a power
cycle clears it again — verified on four boots. `swlink_tick()` sends it by
itself as soon as the session comes up, on packet type 5, which is the only
channel the robot acks; a type-4 copy of the same bytes is silently ignored.
The bytes live in `src/duml/arm_setup.h`, generated from a capture of the app's
own session by `dji_robomaster_re/tools/gen_arm_setup.py`, and the test pins
its digest so the two ports cannot drift.

Two flow-control details decide whether a third-party client works at all,
both handled in `src/swlink.c`: the manage request is the only packet that
makes the robot allocate session state, and ack channel slot 0 must carry the
`seq_field` of the last type-2 packet received — otherwise the robot's
99-packet window closes and the link goes quiet.

## Prerequisites

- Modded 3DS (Luma3DS) + Homebrew Launcher (`.3dsx`) or FBI (`.cia`)
- **Save the WiFi network in System Settings first** — homebrew cannot join
  networks itself. Either join the robot's AP (robot = `192.168.2.1`) or a LAN
  that reaches it. `ZL` **finds the robot automatically** (see *Finding the
  robot*); `SELECT` cycles the address presets `AP` / `STA` (edit `STA_IP`) /
  `bridge-host` (edit `LAN_IP`) when you already know the address; the **IP**
  corner button types any address by hand (see *Manual IP*).
  Note the robot's AP allows **one client** (`max_num_sta=1`, `NOTES/14`): if
  a phone is joined to `RMS1-…`, the 3DS cannot join until the phone lets go.
- Only for the bridge path: the bus bridge deployed on the robot

## Controls

Everything except the two analog sticks is a **remappable action**, edited on
the console (touch `MAP`) or on a PC as a text file. Defaults:

| Input | Action |
|---|---|
| Circle pad | drive: forward + strafe (always live, analog) |
| Touch pad, bottom screen | **aim**: chassis yaw + gimbal pitch |
| C stick | aim, same two axes, when the handheld has a working nub |
| D-pad | aim — bound by default only when the nub is missing or dead |
| ZR | fire — stock: bit 85 of the stick frame · bridge: gel blaster |
| A | emergency stop (centred sticks / zero velocity) |
| L | slow mode (40%) |
| B | switch transport: stock 10607 ↔ bridge 20020 |
| START | connect / disconnect |
| ZL | find the robot (SN listen on 40927, then a 10607 sweep of the /24) |
| SELECT | cycle robot address preset |
| touch **IP** (top-right, left of MAP) | type the robot's address by hand (see *Manual IP*) |
| Y | stock: replay the app's full hdvt setup burst (opt-in extras) · bridge: recenter gimbal |
| R | bridge only: fire IR |

### Finding the robot

In STA mode the robot's address is a DHCP lease — the `STA` preset goes stale
the moment the router moves it. Discovery rides the robot's own beacon:
`dji_network` broadcasts to UDP 40927 (SN string) and 45678 (a 24-byte
`RobotBoardcastInfo`) once per cycle — that is how the official app finds the
robot too (`dji_robomaster_re` `NOTES/21`). **The beacon only runs while
`dji_network` itself manages the WiFi** — i.e. AP mode, or STA credentials
that came through the app/QR pairing (the gates are `prefer.fw == 2` +
`broadcast_session`, NOTES/21 §21.2). A hand-run `wpa_cli` join silences it;
fix that on the robot first (NOTES/21 §21.6). This port uses the two probes
that are VERIFIED alive whenever the beacon runs (`src/discovery.c`):

1. **SN advertisement** — the robot broadcasts its serial as a plain string
   to UDP 40927 at ~2 Hz, unprompted, on a cold boot with no app connected
   (`NOTES/14` §1.12). Bind 40927, and the source address of that datagram
   *is* the robot. One stage, both WiFi modes, ~1 s.
2. **Manage sweep** — one sw_v2 manage request to 255.255.255.255 and to
   every address in the /24 on UDP 10607; whoever answers is a robot this
   client can session with (the `udp` mode of `find_robot.py`, and it leaves
   the same harmless peer mark).

`ZL` runs both, prints the found address (plus the SN when the advertisement
confirmed it) in the status line, and reconnects. If the sweep finds nothing,
the two AP addresses (`192.168.2.1`, `192.168.239.1`) get a direct probe.

### Manual IP

When discovery finds nothing — a router that isolates clients, a lease the
sweep cannot see, a network the 3DS is not on at all — the **IP** corner
button (top-right, left of MAP) opens a touch keypad: a 3x4 digit grid plus
OK / CANCEL, prefilled with the current target so a one-digit fix is enough.
Strict dotted-quad validation (four octets, 0–255), and OK applies the address
to both transports, restarting a live link on it immediately.

The accepted address is saved as plain text to `sdmc:/3ds/robomaster_3ds/robot_ip.txt`
and loaded on the next start, so a lease only has to be re-typed when it
actually changes — and it can be edited from a PC without reflashing. Preset
cycling (`SELECT`) and `ZL` discovery clear the manual flag; the manual address
outranks both compiled presets. AP mode needs none of this: the robot is always
`192.168.2.1` there.

### Aiming by finger

The bottom screen carries a circular pad whose **centre is neutral**, like the
official Android app's gimbal pad: the offset from the centre is the rate, full
travel at 70 px, nothing inside 8 px. It is drawn — ring at full travel, small
ring at the deadzone, pointer at the current command — so it can be found by
feel. A finger on the pad takes aim over the nub; a finger resting inside the
deadzone holds the turret still rather than handing control back.

The stock stick frame has **no gimbal-yaw channel**: the app aims by rotating
the chassis (`ch6`) and so does this (`NOTES/14` §1.9).

### No C stick

The nub is the one control that may simply not be there — the original 2DS has
no C stick at all, and an original 3DS reads its pad through an IR service that
can fail to initialise — and with no aim input the robot cannot be turned. So:

- if `irrstInit()` fails at boot, the D-pad is bound to the two aim axes;
- `C-STICK` in the mapping screen toggles that at any time, which also covers a
  nub that initialises fine but reads dead;
- any aim axis can also be bound to any button.

### Remapping

Touch `MAP` (top-right corner, outside the pad) → touch the left or right half
of a row to pick the action and the primary/secondary slot → press the button.
Pressing the button already in that slot unbinds it. `SAVE` writes
`sdmc:/3ds/robomaster_3ds/keymap.txt`; `RESET` restores the defaults. One button
cannot drive two actions: binding it moves it rather than leaving both live,
because a silently contested binding is indistinguishable from a dead button.

The file is plain text and can be written on a PC:

```
fire = zr a
yaw_left = left
yaw_right = right
```

Unknown actions and unknown button words are counted and reported on screen — a
typo that quietly does nothing is the worst failure mode on a console with no
keyboard.

Top screen: HUD. On the stock path that is the stick mask, the offsets being
sent and what they mean in m/s and deg/s, and both `48/08` subscriptions: the
DATA_ANALYSIS position and velocity — **1 Hz**, and **condition-gated**, so a
missing 62-byte push is not a fault and the spread over a phase is the only
readable number: a tilted robot sits at a constant number, motion is that
number changing, and the velocity keeps drifting for seconds after it stops —
plus `gimbal_pos` at **10 Hz**, which is the only fast feedback here and the
angle `ch4` commands, so a gimbal response is readable directly off it. The chassis yaw on that line is integrated across pushes with
the ±180° wrap corrected; `yaw_ground` itself wraps, and reading it straight is
how a 131 deg/s turn once got reported as 39.5 deg/s (`NOTES/14` §1.11). On the
bridge path it is battery / velocity / attitude / gimbal / TOF / ESC / mode.
The link log is on the top screen too: the bottom screen belongs to the aim pad,
and a finger must not have to cover the text to find it.

## Safety model

- the stick frame is the command and it expires, so it is refreshed at 50 Hz;
  `swlink_stick()` rate-limits to that
- centred offsets are always safe, so the failsafe is "keep streaming the
  centred frame" plus a fresh manage
- 3 s of RX silence ⇒ FAILSAFE: sticks zeroed, session re-opened
- disconnect sends one centred frame before closing the socket, rather than
  relying on the robot's expiry timer
- bridge path keeps the gateway's rules: 1 Hz `3f/d5` heartbeat, ~15 Hz
  velocity keepalives with explicit zeros, fresh `action_id` per gimbal task,
  `48/04` delete before `48/03` subscribe

## Status

Driven from a 3DS on real hardware: the 3DSX connects to a robot joined to the
LAN (the `STA` address preset) and drives it. The stock recipe — manage →
`3f/09` enable → `48/*` subscribe → 50 Hz sticks — runs unchanged from the
handheld, the same sequence the reference client verified on a cold-booted robot
with no app and no capture replay (`NOTES/14` §1.9, §1.12).

The stock codec is pinned by golden vectors generated from that
hardware-verified reference implementation, the mapping, aim and IP-keypad
maths by `tests/test_input.c`, the SN-advertisement parse and subnet maths by
`tests/test_discovery.c`, and the 3DSX builds clean.

Not yet confirmed on hardware: firing on the stock path from the 3DS (bit 85 is
verified from the reference client, not from this app), and the aim pad's feel —
the 70 px full travel and 8 px deadzone are chosen, not measured.

## Build

```sh
# host codec tests (byte-exact vs the hardware-verified Python references):
make -C tests test

# 3DS binary (needs devkitARM):
export DEVKITPRO=/opt/devkitpro DEVKITARM=/opt/devkitpro/devkitARM
export PATH=$DEVKITARM/bin:$PATH
make            # -> robomaster_3ds.3dsx
```

Regenerate the golden vectors after touching `src/duml/` or `src/swv2.c`:

```sh
make -C tests golden.h       # from dji_robomaster_re/tools/duml_codec.py
make -C tests golden_swv2.h  # from dji_robomaster_re/tools/sw_v2_client.py
```

## Layout

```
src/swv2.{h,c}  sw_v2 packet layer + DUML v2 frames + the 11-byte stick
                codec.  libctru-free, so tests/ compiles it directly
src/swlink.c    stock session on UDP 10607: manage, 50 Hz stick stream,
                flow-control acks, RX pump, failsafe
src/session.c   bridge session on UDP 20020/30030: 3f/d4 → 48/01 → 3f/d1 →
                3f/19 → subs → ACTIVE, heartbeat, failsafe
src/duml/       DUML v1 codec in C — byte-exact port of robomaster_web
                packages/core (crc, frame, addressing, commands, telemetry)
src/duml/connect_setup.h, src/duml/arm_setup.h
                generated tables of frames captured from the official app's
                session (gen_connect_setup.py, gen_arm_setup.py) — do not
                hand-edit; regenerate, and the tests pin the digest
src/net.c       UDP over the 3DS soc service; bind port + dst port per call
                (10608→10607 stock, 10100→20020 bridge)
src/discovery.c Finding the robot without a preset: SN listen on 40927, then a
                manage sweep of the /24 on 10607, then direct AP probes.
                ctru-free, so tests/ compiles it directly
src/input.{h,c} the control layer: 13 remappable actions x 2 slots saved as a
                plain-text file, the touch aim pad, the manual-IP keypad's hit
                tests and buffer validation, and the mapping screen's hit tests.
                ctru-free, so tests/ compiles it directly
src/main.c      session loop, transport switch, keymap load/save, manual IP
                load/save (robot_ip.txt), citro2d HUD,
                aim pad + mapping screen + IP keypad drawing
tests/          host harness; golden vectors from dji_robomaster_re/tools/,
                plus test_input.c (mapping, aim, IP keypad), test_discovery.c
                and test_h264sps.c
```

## References

- `dji_robomaster_re` — reverse-engineering notes. §1.4 sw_v2 packet layer,
  §1.7 the app's session, §1.9 the actuation frame, the mask gate and the
  channel map. Its `tools/sw_v2_client.py` is the reference this ports from.
- `robomaster_web` — the web driving station this ports from, and where the
  bus bridge lives
