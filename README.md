# robomaster_3ds

Drive a DJI RoboMaster S1 from a modded Nintendo 3DS. A libctru homebrew
app that speaks DJI's DUML protocol over WiFi UDP — the 3DS counterpart of
[robomaster_web](https://github.com/markwinap/robomaster_web).

```
 3DS (WiFi UDP) ──► duml_bus_bridge.py (on the S1, UDP 20020/30030)
                        └──► abstract unix bus \0/duss/mb/0x906 ──► router 0x900 ──► FCs
```

## Why this transport

The S1's network SDK ports are not bound on current firmware, and the 3DS has
no USB host (the verified USB-CDC path is out). The only network route into
the robot's internal DUML bus is the bridge deployed on the robot —
`robomaster_web/tools/duml_bus_bridge.py` — which this app talks to directly.
Because the bridge is a raw-bus carrier, commands are addressed to the real
device hosts (chassis `0xc3`, gimbal `0x04`, blaster `0x17`) and the chassis
is put into SDK work mode (`3f/19`) before any drive frame, exactly as the
gateway does. See `dji_robomaster_re/NOTES/13_wire_driver_guide.md`.

## Prerequisites

- Modded 3DS (Luma3DS) + Homebrew Launcher (`.3dsx`) or FBI (`.cia`)
- The bus bridge running on the robot (see robomaster_web: `tools/deploy_bus_bridge.sh`)
- **Save the WiFi network in System Settings first** — homebrew cannot join
  networks itself. Either join the robot's AP (robot = `192.168.2.1`) or a
  LAN where the bridge host lives (edit `LAN_IP` in `src/main.c`)

## Controls

| Input | Action |
|---|---|
| Circle pad | drive (fwd/strafe + yaw); full stick = 1.5 m/s |
| C stick (New 3DS) / D-pad | turret yaw/pitch velocity |
| X | fire gel blaster |
| R | fire IR blaster |
| Y | recenter gimbal (`3f/b2`; blocked while the FC's center-latch is set) |
| A | emergency stop (instant zero velocity) |
| L | slow mode (40% speed) |
| START | connect / disconnect |
| SELECT | toggle robot AP ↔ LAN address |

Top screen: telemetry HUD (battery, velocity, attitude, gimbal, TOF, ESCs,
chassis mode, state-machine log). Bottom: legend + session log.
No camera video — the 3DS has no H.264 decode; telemetry HUD instead.

## Safety model (mirrors the gateway)

- 1 Hz heartbeat `3f/d5`; the robot kills the session after 3 s of silence
- velocity keepalives at ~15 Hz with explicit zeros when inputs are idle
- RX silence > 3 s ⇒ FAILSAFE: explicit zero velocity + zero gimbal speed,
  then automatic reconnect
- fresh `action_id` per gimbal task command; `48/04` delete before `48/03`
  subscribe (subscriptions outlive the link on the raw bus)

## Build

```sh
# host codec tests (byte-exact vs the hardware-verified Python reference):
make -C tests test

# 3DS binary (needs devkitARM):
export DEVKITPRO=/opt/devkitpro DEVKITARM=/opt/devkitpro/devkitARM
make            # -> robomaster_3ds.3dsx
```

Regenerate golden frames after touching `src/duml/commands.c`:

```sh
make -C tests golden.h   # requires dji_robomaster_re next to this repo
```

## Layout

```
src/duml/    DUML v1 codec in C — byte-exact port of robomaster_web packages/core
             (crc, frame, addressing, commands, telemetry), pinned by tests/
src/net.c    UDP over the 3DS soc service (20020 cmd / 30030 proxy handshake)
src/session.c session state machine — port of gateway RobotLink:
             3f/d4 → 48/01 → 3f/d1 → 3f/19 → subs → ACTIVE, heartbeat, failsafe
src/main.c   input mapping + citro2d HUD
tests/       host harness + golden frames from dji_robomaster_re/tools/duml_codec.py
```

## References

- `dji_robomaster_re` — reverse-engineering notes (NOTES/13, NOTES/14) and the
  reference codec the tests are pinned against
- `robomaster_web` — the web driving station this ports from
