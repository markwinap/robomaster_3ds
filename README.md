# robomaster_3ds

Drive a DJI RoboMaster S1 from a modded Nintendo 3DS. A libctru homebrew app
that speaks DJI's own wireless protocol over WiFi UDP — the 3DS counterpart of
[robomaster_web](https://github.com/markwinap/robomaster_web).

Two transports, switched live with **B**:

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
  that reaches it. `SELECT` cycles the address presets: `AP` / `STA` (robot on
  your LAN, edit `STA_IP`) / `bridge-host` (edit `LAN_IP`).
- Only for the bridge path: the bus bridge deployed on the robot

## Controls

| Input | Action |
|---|---|
| Circle pad | drive: forward + strafe |
| C stick (New 3DS) / D-pad | chassis yaw + gimbal pitch (stock); turret yaw/pitch (bridge) |
| A | emergency stop (centred sticks / zero velocity) |
| L | slow mode (40%) |
| B | switch transport: stock 10607 ↔ bridge 20020 |
| START | connect / disconnect |
| SELECT | cycle robot address preset |
| Y | stock: replay the app's full hdvt setup burst (opt-in extras) · bridge: recenter gimbal |
| X / R | bridge only: fire gel / IR |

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
Bottom screen: legend + link log.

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

The stock codec is pinned by golden vectors generated from the reference
implementation that was verified on a real robot, and the 3DSX builds clean.
The reference client drives a cold-booted robot with no app and no capture
replay (`NOTES/14` §1.9), and this port now follows that same recipe — manage,
`3f/09` enable, `48/*` subscribe, sticks — so the arming is not a manual step
here either. **Live drive from the 3DS itself has still not been run** — the
robot was powered off. Expect the reference client's behaviour, but confirm
with small travel first (`L` for slow mode).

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
src/main.c      input mapping, transport switch, citro2d HUD
tests/          host harness; golden vectors from dji_robomaster_re/tools/
```

## References

- `dji_robomaster_re` — reverse-engineering notes. §1.4 sw_v2 packet layer,
  §1.7 the app's session, §1.9 the actuation frame, the mask gate and the
  channel map. Its `tools/sw_v2_client.py` is the reference this ports from.
- `robomaster_web` — the web driving station this ports from, and where the
  bus bridge lives
