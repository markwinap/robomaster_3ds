# MVD H.264 acceptance test

Answers two questions that cannot be answered from a PC, and that decide how
video reaches a 3DS at all (NOTES/14 §1.4.6):

1. **Does the New 3DS MVD accept more than one slice per picture?** The S1
   camera sends three (steady state) or five (during its intra refresh), at
   `first_mb_in_slice` 0/1200/2400.
2. **Can it start with no IDR?** The S1 never sends one — its 45-frame GOP is a
   rolling intra refresh (§1.4.2). Every MVD example in the wild starts with an
   IDR, so nothing here is evidence either way.

3. **How much of 720p does it actually hold?** Settled by run 9: **none — 720p
   is unsupported in this MVD state.** The frame store is fixed at init at the
   pristine 720×576 geometry (622,080 B/frame); `SetConfig` changes the geometry
   MVD stores but not the store, so any frame larger than 622,080 B faults on
   the first decoded frame. `H` (720p, refs=1) faulted identically to `M`
   (refs=5) — the limit is per-frame, not ref-count-driven — and run 9's Luma
   dump proves the signature directly (zero-fill of a 1,382,400 B frame through
   NULL, `far=0`, `pc=0x0010f530`). Streams ≤ 720×576 decode fine (run 3's `L`
   at 864×480, run 6's 24 frames at 320×240). See "Run 9: 720p is unsupported".

4. **What configuration will MVD accept?** Settled by runs 5–8:
   `MVDSTD:SetConfig` accepts a config iff `out <= in` per dimension **and**
   `out0 != 0` — an output dimension larger than its input is refused
   (`0xD961710d`), a zero output-buffer address is refused (`0xD961710e`).
   Runs 5/6 read this as "out == in"; runs 7/8 showed that was overfit (every
   out≠in variant there had an output dimension *larger* than its input —
   `ours` at 720p, out 240×400 ≤ in 1280×720, is accepted). Run 3's
   `0xD9617109` everywhere was the harness's duplicate `0x00180000`, gone with
   `cmd18.txt=0`. See "Run 5: the geometric rule" and the Run 7/8 sections.

All four are settled by feeding MVD synthetic streams with the S1's shape and
reading its status codes. No robot, no network, no risk of actuating anything.

## What is here

| file | what it does |
|---|---|
| `make_fixtures.sh` | builds the thirteen `.264` fixtures with x264 |
| `gen_pattern.py` | the synthetic YUV420p they encode (`gen_pattern.py 320x240 25` to resize) |
| `cut_stream.py` | NAL-granular edits x264 cannot do: drop every IDR, start mid-picture, re-send SPS/PPS every N pictures |
| `source/main.c` | the on-console test |
| `source/h264sps.c` | Annex-B scan + SPS parser, host-tested by `tests/test_h264sps.c` |

## Build

```sh
make                 # -> mvd_h264.3dsx
./make_fixtures.sh   # -> fixtures/*.264  (needs x264; pattern.yuv is 138 MB, gitignored)
```

## Run

Copy the fixtures to the SD card first — the 3DS reads them from there, it does
not receive them over WiFi:

```sh
cp fixtures/*.264 /Volumes/SD/mvd/          # card in the Mac
# or, card already in the console:
python3 -m http.server -b 0.0.0.0 fixtures  # then curl from the browser on the 3DS
```

Then push the 3dsx over WiFi (hbmenu: press **Y** for the netloader first):

```sh
3dslink mvd_h264.3dsx            # or: 3dslink -a 192.168.1.x mvd_h264.3dsx
```

Or copy `mvd_h264.3dsx` to `sdmc:/3ds/` and launch it from hbmenu. FBI is not
needed — it only installs CIAs, and a 3dsx is enough: Luma's hbloader patches
the ExHeader to add the `mvd:STD` dependency (0x0004013020004102) on firmwares
2.50 and up, which is what makes the service reachable from a 3dsx.

Controls: **A** runs the next fixture, **X** skips the one A would run, **B**
aborts the one in progress, **START** exits. Everything is also written to
`sdmc:/mvd/log.txt` — copy that off the card afterwards, the per-NAL status
histogram is the actual result. The log is appended and flushed per line, so a
crash loses nothing and a restart keeps the fixtures already run; delete the file
to start a clean matrix.

The fixtures run in the order of the `FIXTURES` array — controls first (`G`,
`L`), then the 720p shape (`M`), then multi-slice and no-IDR (`B`..`F`), then the
720p reference sweep (`H`..`K`), and `A` last because its oversized NALs are the
one known crasher. A fault inside MVD kills the app — the faulting process is the
`mvd` service, not us — so after a restart **X** skips forward to the fixtures
that have no verdict yet instead of re-running the ones that do; `only.txt` is
the other way round, for when one fixture needs repeating under different switch
files.

### Switch files (no rebuild needed)

| file | effect |
|---|---|
| `sdmc:/mvd/only.txt` | one letter, `A`..`M`: run only that fixture |
| `sdmc:/mvd/wbfactor.txt` | percent of MVD's own work-buffer number to allocate, 25..800, default 200 |
| `sdmc:/mvd/cmd18.txt` | `0` skips the harness's own copy of MVD command `0x00180000`; default `1`. A control, not a fix: `mvdstdInit()` sends it too |

`only.txt` matters because a fault inside MVD kills the whole app — the faulting
process is the `mvd` service, not us — so re-running one fixture alone is the
only way to bisect a crash.

`cmd18.txt` is a control rather than a fix. 3dbrew's H.264 init procedure is
`CalculateWorkBufSize`, `Initialize`, then `0x00050100`, `0x00180000` and
`0x001B0040`, and disassembling libctru's `mvdstdInit()` line by line shows it
sends **all of them**: `Initialize` (`0x00010082`), then for video mode
`0x00050100` with the four zero parameters, then `0x00180000`, then `0x001B0040`
with the value **1** — which matters, because 3dbrew says that parameter must be
1, 6, 9 or 10 and that any other value "results in no data being written to the
output buffer ... without any errors being thrown". libctru passes 1 when the
system-pool argument is NULL, which is what both this harness and the devkitPro
example pass. `mvdstdInit()` then finishes with a `0x00090042` call whose first
parameter is 1, looped while the status is `0x17002`. So MVD is already rendering
with its own default config before the caller's first NAL, and the init sequence
is not what is wrong. The harness still sends `0x00180000` itself and logs the
Result, which is how that was confirmed. That send is therefore a *second* copy of
the in-order one `mvdstdInit()` already made, and `cmd18.txt=0` drops it — the next
experiment on the console. If `SetConfig` then succeeds, the duplicate was what broke
it; if it still fails, the duplicate is innocent and the next suspects are the flush
mechanism and the config buffer's addressing: the probe slots sit back to back at a
0x11C (284) byte stride, so each straddles 32-byte cache lines (MVD's own slot is at
block offset 3976 = 8 mod 32), and SetConfig is handed a vaddr only, where
ProcessVideoFrame passes a physaddr as well.

The same disassembly is how the command words were checked in general: scanning
each function's literal pool for command headers confirmed
`mvdstdProcessVideoFrame` = `0x00080142`, `mvdstdRenderVideoFrame` =
`0x00090042` (ControlFrameRendering), and that libctru keeps the `0..0x11` NAL
sequence number SKATER uses.

## Fixtures

| fixture | slices | IDR | refs | level | isolates |
|---|---|---|---|---|---|
| `A_s1_idr` | 1 | yes | 5 | 3.1 | 1500 kbit/s, so its IDRs are 72-88 KB: the per-call input-size probe |
| `B_s3_idr` | 3 | yes | 5 | 3.1 | multi-slice, all NALs under 27 KB |
| `C_s1_noidr` | 1 | no | 1 | 3.1 | no IDR at all |
| `D_s3_noidr` | 3 | no | 1 | 3.1 | both at once |
| `E_s3_noidr_l41` | 3 | no | 1 | 4.1 | the robot's declared level, SPS/PPS every 45 |
| `F_join_mid` | 3 | no | 1 | 4.1 | joining live: starts on a P slice, refs missing |
| `G_small` | 1 | yes | 5 | 3.0 | **control**: 320x240, MVD's sizing is trivially enough |
| `H_s1_idr_ref1` | 1 | yes | 1 | 3.1 | 720p frame-store sweep, 600 kbit/s so every NAL is under 64 KB |
| `I/J/K_s1_idr_refN` | 1 | yes | 2..4 | 3.1 | the rest of that sweep; with `M` at refs 5, `H`..`M` is the reference budget a 720p stream may use |
| `L_864x480_ref5` | 1 | yes | 5 | 3.2 | **control** at the size the browser decodes (854x480 rounded up to mod16, 1620 MB) |
| `M_s1_idr_lowbr` | 1 | yes | 5 | 3.1 | `A` at 600 kbit/s: same 720p shape, every NAL under 64 KB |

*Post-run-9 status:* `H`..`M` are moot — every 720p fixture faults on the first
decoded frame (per-frame ceiling, not refs), so there is no reference budget to
sweep. `B`..`F` (the multi-slice / no-IDR design questions) are resolution-
independent properties of MVD, so they stay answerable by re-encoding them at
≤ 720×576 — `gen_pattern.py <WxH>` and x264 `--input-res` take any size, and
`L`'s 864×480 already decodes (run 3). That is the natural follow-up once the
pivot resolution is chosen (robot `dji_camera -r` at ≤ 720×576, or a transcode
box): rebuild B..F at that size and ask MVD about slice count and missing IDR
on a stream it can actually store.

Reading the outcome:

*(Run 9 settled the 720p branch of this tree: every 720p fixture faults on the
first decoded frame regardless of refs, bitrate, or NAL size — the ceiling is
the pristine 720x576 frame store, per-frame, not ref-count-driven. See "Run 9:
720p is unsupported". The tree below is kept as the record of what each run
was designed to decide.)*

- no usable config accepted → the decoder's limits are still unmeasured: the
  histogram says what MVD does with no configuration, which is not a condition
  worth concluding from. The log names the live config via `cfg_last_ok`; if
  none is named, read the probe results against the run-5 geometric rule.
- `G` or `L` fails → the harness, not MVD: nothing else is evidence yet.
- `M` passes, `A` fails → not a size cap: run 3 killed that theory and run 7
  buried the re-feed experiment -- splitting A's 72 KB NAL into 64 KB pieces
  feeds MVD a truncated slice and faults it. Compare the NAL-level statuses
  instead: A's over-64 KB NALs are refused INCOMPLETEPROCESSING exactly like
  smaller ones. Then trust `B`..`F`.
- `A` passes, `B` fails → single slice is mandatory, so the `3f/09` id 1004
  probe (`tools/stream_res_probe.py` in the parent repo) is the whole game.
- `A` and `C` pass → the missing IDR is survivable.
- all 720p fixtures fail, at any bitrate → the resolution or the frame store is
  the ceiling, and the smallest passing ref count in `H`..`M` is the budget.
- only `A` passes → a transcoder on a companion box is unavoidable.

`L` is 864x480 rather than 854x480 because x264 r3222 mis-crops non-mod-16
widths: `--input-res 854x480` produces an SPS with coded 53x29 MB and a 5-row
crop, i.e. one that claims the picture is 848x459. A control whose SPS lies about
its own size proves nothing.

Two honest gaps versus the real link. x264's `--intra-refresh` works at
*macroblock* granularity and forces `ref=1`, while the S1 refreshes whole
*slices* (§1.4.2) with an unknown reference count; so C/D/E test "no IDR", not
"the S1's exact refresh pattern". And the S1's own `max_dec_frame_buffering` is
still unknown — no capture in the parent repo holds a video packet.

## What the log records

Per fixture: the SPS parse, MVD's three sizing answers plus the frame-store
arithmetic (`(num_ref_frames + 1) * w*h*3/2`), the `mvdstdInit` Result and the
linear/SYSTEM/BASE free memory before and after it, the `0x00180000` Result, then
the configuration probe (below), then the vaddr and physaddr of the NAL and output
buffers (so a crash dump's registers can be attributed), then one line per NAL
*before* the call, and a `!!` line whenever MVD reports it left part of a NAL
unconsumed. Free memory is sampled again after the first eight NALs.

The NAL loop no longer stops at the first error: run 3 stopped at NAL 5 of 28
because the *render* failed, and that threw away the rest of the histogram.
Render failures are counted separately (`render failures N` in the summary) and
only twelve refused NALs in a row end a fixture.

## The configuration probe

All three runs had `MVDSTD_SetConfig` and `mvdstdRenderVideoFrame` returning
`0xD9617109`, and disassembling `mvdstdRenderVideoFrame()` says what that cost:

```
001e0044   MVDSTD:SetConfig            <- sent first
00090042   MVDSTD:ControlFrameRendering <- only if SetConfig returned 0x17000
```

So every fixture in every run decoded with **no configuration set by us at all**:
MVD kept its own defaults (720x576 in and out, `out_type 0x00041001`, both output
physaddrs 0 — see "Run 4" below). Run 4 showed the decoder itself was never the
victim of that; the render and the frame-store geometry were.

Three commands are involved, and libctru only wraps one of them:

| command | what it does |
|---|---|
| `MVDSTD:GetConfig` `0x001D0042` | DMAs MVD's live 0x11C-byte state structure into our buffer. libctru has no wrapper and never calls it. |
| `MVDSTD:SetConfig` `0x001E0044` | writes one back. |
| `MVDSTD:ControlFrameRendering` `0x00090042` | the render itself, sent by `mvdstdRenderVideoFrame()` only after a SetConfig it accepted. |

Two titles' worth of evidence says what a working config looks like, and they
disagree with libctru in different ways:

* **SKATER** *gets* the config, writes a listed set of fields, then sets it. Its
  hard-coded values are `0x40 = 1` (cropping on), `0xA8 = 1`, `0x104 = 1` (output
  position on), and `0` at `0x54`, `0x68`, `0xAC`, `0xD8` and `0x118` — so its
  `physaddr_outdata1` is **0** for video processing.
* **the devkitPro example** builds one from nothing with
  `mvdstdGenerateDefaultConfig(&config, 240, 400, 240, 400, NULL, outaddr, outaddr)`
  and hands it to `mvdstdRenderVideoFrame()`, so its `physaddr_outdata1` equals
  `outdata0`.

libctru's generator memsets all 0x11C bytes and writes fourteen of the seventy-one
words, so fifty-seven arrive at MVD as zero — including all three of SKATER's 1s.
The probe logs MVD's own answer (`log_config`), the words we differ from it in
(`log_config_diff`), then hands MVD each variant in turn and prints its Result:

| variant | what it changes |
|---|---|
| `ours` | libctru's config, unchanged. The table's reference point: MVD accepts it whenever out <= in per dimension (runs 7/8, in 1280x720 / out 240x400) and refuses `0xD961710d` when an output dimension exceeds its input. |
| `ours+ex` | the example's shape: input = output = 240x400 and `outdata1 = outdata0`. Probe only — its input size is the example's stream, not ours. |
| `mvd-own` | MVD's own state, byte for byte. Probe only: its dimensions are not the stream's. Refused `0xD961710e` — the `out0 == 0` rule. |
| `mvd-own+out0` | MVD's own state with only `physaddr_outdata0` filled in. The discriminator for `0xD961710e`: accepted in run 6, so the trigger is `out0 == 0`, not `output_type 0x41001`. |
| `mvd-own+dims` | MVD's state with only the sizes and the output buffer replaced. |
| `mvd+skater` | MVD's state plus SKATER's whole field list: H.264 input type, the crop block, `0xA8 = 1`, `0x104 = 1`, the override block, and 0 at `0x54`/`0x68`/`0xAC`/`0xD8`/`0x118`. The closest reachable copy of what a shipping title sends. |
| `ours+out1` | `physaddr_outdata1 = physaddr_outdata0`, as the example passes. |
| `ours+crop` | word `0x40` = 1 plus a full-frame crop. |
| `ours+ovr` | word `0x104` = 1 plus the output position/override block. |
| `ours+all` | both of those together. |
| `ours+a8` | word `0xA8` = 1. SKATER hard-codes 1 there; 3dbrew's field table calls the word "Unknown, doesn't seem to have a visible affect on the output", which is about the picture rather than about acceptance. |
| `ours+range` | word `0x08` = 1, SKATER's "H264 range". Documented as only affecting brightness, so a cheap negative control. |
| `ours+skater` | SKATER's flags on top of *libctru's* zeroed config instead of MVD's state: separates "the flags are what is required" from "some other word of the fifty-seven is". |
| `ours+smallin` | input forced to 320x240. In runs 7/8 it became the geometric discriminator: out 240x400 has height 400 > input height 240, the only `0xD961710d` among those runs' accepted shapes. |
| `ours+bigout` | output = input. Usable whenever the stream's geometry fits the output buffer — since it grew to 1843200 B that covers 320x240 (run 6's live config) and 1280x720 (runs 7/8's live config); before the growth it was probe-only above 240x400. |

The first accepted *usable* variant is re-sent last, so the live config is the one
the NAL loop runs with; the others stay probe-only so their answers do not change
what gets decoded. If `GetConfig` itself fails, the three `mvd`-based variants are
skipped rather than sent as copies of libctru's. If nothing is accepted, the
harness says so, falls back to
libctru's, and additionally sends `ControlFrameRendering` on its own — that is
what the devkitPro example's video path reaches, since it never calls SetConfig
by hand.

**When the config is sent is a second variable, and it is the one the example
differs on.** Its loop feeds every NAL to `ProcessNALUnit` with no config set at
all, and only calls `mvdstdRenderVideoFrame()` — which is what sends SetConfig —
once a NAL comes back as something other than `PARAMSET`/`INCOMPLETEPROCESSING`,
i.e. once a frame is ready. So MVD is known to decode a whole stream with no
configuration from the caller and to take that configuration at the moment it
needs somewhere to put the picture. This harness has sent SetConfig *before* the
first NAL in all three runs and been refused every time, and `0xD9617109` is not
the documented field-validation error (`0xD961710F`) — "wrong state" is at least
as good a reading as "wrong fields". So the probe runs twice: once before the
loop, and once at the first frame-ready NAL if nothing was accepted.

What is *not* in question any more is the init sequence. Disassembling
`mvdstdInit()` shows libctru already sends everything 3dbrew's H.264 procedure
asks for — `Initialize`, `0x00050100`, `0x00180000`, and `0x001B0040` with the
value 1 that SKATER uses and that 3dbrew says is the only one which writes output
at all — and then a `0x00090042` loop until the status stops being `0x17002`. MVD
is therefore already rendering with its own default config before our first NAL.

The config slots are `linearAlloc`ed, not stack: `GetConfig`'s buffer is written
by MVD through DMA, and 3dbrew warns that "linear-memory vaddrs passed to this
service should be in the 0x30\* region". The harness also invalidates those cache
lines after the call — without that the log would print whatever the slot held
before and every diff against it would be wrong.

The same rule runs the other way for `SetConfig`, and missing it is what run 4
turned out to be about. SetConfig passes the config as a *static buffer*, i.e. an
address, so MVD's handler reads the 0x11C bytes straight out of RAM. Ordinary
stores leave them in the ARM11's D-cache, so MVD validates stale memory. libctru
does not flush it — `MVDSTD_SetConfig()` is a bare `svcSendSyncRequest` — and the
devkitPro example only flushes by accident, because it calls
`GSPGPU_FlushDataCache()` on its buffers before every command. So every config
this harness sent, including MVD's own bytes handed back to it, was written to a
cache line and never reached physical memory. `flush_config()` now runs before
every SetConfig and before `mvdstdRenderVideoFrame()`, and libctru's config for
the fixture lives in a linear slot (`OURS_SLOT`) rather than on the stack so it
can be flushed too.

One more thing the disassembly settled, and it changes how to read the memory
lines: `mvdstdInit()` does `linearAlloc(workbufsize)` **in this process** and
hands the result to MVD as a static buffer. That is why SYSTEM free never moved
by a single byte across a 19 MB `mvdstdInit()` in three runs, and why the log now
reports `linearSpaceFree()` as the number that can actually see it. MVD's own
frame store still lives in the `mvd` process and stays invisible from here.

## First two hardware runs: MVD itself crashed

Both dumps (`crash_dump/crash_dump_00000001.dmp` is the one that survived; read
it with `crash_dump/parse_dump.py`) are the same fault: exception type 3 (data
abort), **process `mvd` (0004013000004102)** — the service faulted, not this app.
`far = 0`, DFSR `0x805` (translation fault), and `pc` lands on
`stmia cs, r0!, {r2,r3,ip,lr}` inside a `memset`-style fill loop whose fill value
is `0x80808080` (YUV grey), with `r0 = 0`: MVD was clearing a frame buffer it had
been handed as NULL. `r1 = 0x001517e0` is that loop's remaining byte count, which
is `1280*720*3/2 - 32` — the buffer being cleared is exactly one 720p YUV420
frame.

The stack under it is the informative part:

| word | meaning |
|---|---|
| `0x00151800` | 1280*720*3/2 — exactly one 720p YUV420 frame |
| `0x00038400` | 1280*720/4 — one chroma plane |
| `0x00011b5c`, `0x000030dc` | 72540 and 12508: fixture A's IDR and first P slice as passed to MVD, 3-byte prefix included |
| `0x3012c000` / `0x2012c000` | a linear vaddr and its physaddr pair |

The second run's `log.txt` narrows it further. Sizing is not the problem: MVD's
own `CalculateWorkBufSize` for this SPS is 9680840 B at level 3.1 and 16132040 B
at 4.1, the harness allocated 19361680 B (200 %) and `mvdstdInit` still returned
`0x00000000`. SPS, PPS and the SEI were each consumed exactly once. Then the IDR
returned `0x00017004` (INCOMPLETEPROCESSING) with `remaining_size` equal to its
whole 72540 bytes — **zero bytes consumed** — and the log stops at the next NAL,
a 12508-byte P slice. So MVD refused the IDR and faulted while setting up the
picture behind it.

That kills the work-buffer hypothesis. What was left was the reference count, the
resolution, the missing `0x00180000`, and one more thing the log makes visible:
the NAL that was refused is **72540 bytes**, just over 64 KB, and every NAL that
was consumed exactly — SPS, PPS, SEI, and in the earlier run the P slices — is far
below it. So the harness does two things with an incomplete NAL:

- if MVD consumed *part* of it, the tail is fed back, which is what 3dbrew's
  `remaining_size` ("total remaining unprocessed input data ... `Buffer_end_pos =
  bufsize - this value`") reads like the caller is supposed to do;
- if MVD consumed *none* of it, it is logged and skipped. Re-sending it in
  pieces was run 7's crash: a truncated slice faults MVD, and the whole
  oversized NAL is refused exactly like a small one, so there is no per-call
  cap left to test.

## Run 3: the 64 KB cap is dead, and every IDR was refused

Run 3 reordered the matrix so the controls run before the known crasher
(`G, L, M, B, C, D, E, F, H, I, J, K, A`), which was the right call: the controls
got far enough to kill the size theory.

| fixture | IDR size | IDR result | next NAL |
|---|---|---|---|
| `G` 320x240 | 22182 B | `0x17004`, `remaining = 22182` — nothing consumed | P slice 4286 B → `0x17003` FRAMEREADY, `end_physaddr = 0x201316a6` = `0x2012c000 + 22182` |
| `L` 864x480 | 54218 B | `0x17004`, `remaining = 54218` | P slice 11088 B → `0x17003`, `end_physaddr = 0x201393ca` = `+54218` |
| `M` 720p at 600 kbit/s | 30413 B | `0x17004`, `remaining = 30413` | log ends at NAL 5, then the same `mvd` fault as before |

A 22 KB IDR behaves exactly like the 72 KB one, so there is no per-call input cap
and no size limit in play — `A`'s oversized NALs are a fixture artifact and the
robot's 12-15 KB slices were never the problem.

And the IDR is not simply refused. The *next* NAL comes back FRAMEREADY with
`end_physaddr` pointing just past the IDR's bytes, which is what a decoder that
buffers slice NALs and only completes a picture when the following NAL arrives
looks like. `INCOMPLETEPROCESSING` on a slice may therefore be normal rather than
a failure: 3dbrew's H.264 procedure says the parameter sets go through
`ProcessNALUnit` first with "the main video processing starting afterwards", and
never promises one call per picture.

What the three fixtures have in common, at 320x240 as much as at 720p, is
`0xD9617109` from SetConfig. That is also the one thing this harness does that the
devkitPro example does not: the example decodes 240x400 H.264 on real hardware
without ever calling `MVDSTD_SetConfig` by hand, and its config comes from the
same `mvdstdGenerateDefaultConfig()` ours does. So the next run is the config
probe above, not another resolution sweep. (Run 4 below shows the IDR behaviour
described here was *not* a refusal — `INCOMPLETEPROCESSING` is a success status —
but the SetConfig conclusion was right and is what the next run went after.)

`M`'s dump has the same signature as the earlier ones (`far = 0`, `dfsr = 0x805`,
`pc = 0x0010f530` in the `0x80808080` fill, `r1 = 1280*720*3/2 - 32`), consistent
with MVD clearing a 720p frame it was never given a buffer for.

That second path matters beyond the harness: the robot's own slices are 12-15 KB,
so if the cap is real, it is a fixture artifact and the S1 stream was never
affected — and `B`..`F`, the multi-slice and no-IDR fixtures that decide the
actual design question, finally get to run.

## Run 4: the decoder works, SetConfig does not, and the reason is a cache line

Three `A` presses: `G` (320x240) and `L` (864x480) ran to completion, `M` (720p)
faulted the service at its IDR. `crash_dump/crash_dump_00000001.dmp` and the full
narrative are in `crash_dump/log.txt`. This is the most informative run so far,
because it separates two things every earlier run had conflated.

**The decoder is fine.** Fixture `G`, 28 NALs:

```
nal  1..3  t7/t8/t6   27/7/690 B  -> 0x17001 PARAMSET
nal  4     t5        22182 B      -> 0x17004 INCOMPLETEPROCESSING remaining=22182
nal  5..28 t1         143..5656 B -> 0x17003 FRAMEREADY, remaining=1
NALs processed 28, frames rendered 0, render failures 24
status OK=0 PARAMSET=3 BUSY=0 FRAMEREADY=24 INCOMPLETE=1 FLAG=0
```

24 of 28 NALs came back `FRAMEREADY`. So the "IDR refusals" of runs 1-3 were
never refusals: `INCOMPLETEPROCESSING` is on libctru's own
`MVD_CHECKNALUPROC_SUCCESS` list, and the `remaining == full size` reading of it
was wrong. The `remaining = 1` on every slice from NAL 6 on is the trailing zero
byte of the next Annex-B start code. `L` behaved identically at 864x480. The
harness's `!!` line now only fires for `remaining >= 2`.

**Everything failed at SetConfig, and the config contents are irrelevant.** All
fourteen variants were refused with `0xD9617109` at *both* probe points, including
`mvd-own` — MVD's own state, read back with GetConfig and handed straight back to
it. No field theory survives that.

**What MVD's own defaults are**, since GetConfig finally answered:

```
in 720x576  out 720x576  in_type 00020001  out_type 00041001  out0 0  out1 0
```

so MVD decodes into a 720x576 frame store with *no output buffer at all* until a
config is accepted — which is also the crash: `M`'s dump has `r1 = 1280*720*3/2 -
32` and `r0 = 0`, a frame fill through NULL, and `r4 = ffff8001` (the
current-process pseudo-handle) with `r5 = 3025bf00`, a vaddr in our linear heap.

**The cause: the config was never flushed to physical memory.** SetConfig passes
the struct as a *static buffer* — an address — so MVD reads the 0x11C bytes out of
RAM. The harness wrote them with ordinary stores and left them in the D-cache.
libctru does not flush them (`MVDSTD_SetConfig()` is a bare `svcSendSyncRequest`);
the devkitPro example only flushes by accident, via the `GSPGPU_FlushDataCache()`
it makes on its buffers before every command. That is the only difference between
the two that survives every other comparison, and it explains the one fact no
content theory could: MVD rejecting its own bytes.

Fixed by `flush_config()` before every SetConfig and before
`mvdstdRenderVideoFrame()`, with libctru's config for the fixture moved from the
stack into a linear slot (`OURS_SLOT`) so it can be flushed too. Slots are now
`NSLOTS = NCFGVARS + 2`: the fourteen variants, `MVD_SLOT`, `OURS_SLOT`.

**`M`'s crash is now guarded, not just explained.** With no config accepted,
MVD's live geometry stays 720x576 and it decodes to *that* whatever the SPS says —
`G` proves it, decoding 320x240 into a 720x576 store. Its frame store is allocated
inside the `mvd` process, invisible to our memory counters, and a failure returns
NULL which the fill loop then writes through. A fixture whose frame store is
larger than the live config's therefore faults the service and yields no
histogram, so the harness now compares the stream's macroblock count against the
live config's and skips the fixture with an explanation instead.

## Run 5: the geometric rule

*(Runs 7/8 revised the rule below — see the Run 7 and Run 8 sections. Run 5's
"out == in" reading was an overfit: every out≠in variant there had an output
dimension larger than its input.)*

One fixture (`G` 320x240), one change from run 4: `cmd18.txt=0`, dropping the
harness's post-init copy of MVD command `0x00180000` — libctru's
`mvdstdInit()` already sends it in order (NOTES/14 §1.4.7, commit dfbf86f).
The duplicate was what left MVD in a state that refused SetConfig wholesale:
`0xD9617109` appeared 28 times in run 4 and **zero times** here. With it gone
the probe could finally be read, and what it reads is geometry (NOTES/14
§1.4.8):

- **SetConfig refuses out != in.** All eleven in!=out variants, at both probe
  points — twenty-two attempts, zero exceptions — came back `0xD961710d`.
- Every in==out variant was accepted except MVD's pristine default (probe 1),
  which came back `0xD961710e`: it is in==out (720x576) but carries
  `out0 == 0` and `output_type 0x00041001`, which matches none of libctru's
  documented output types. The new `mvd-own+out0` variant — MVD's pristine
  state with only `physaddr_outdata0` filled — discriminates the two at
  probe 1 of the next run.
- **SetConfig stores what you send.** Probe 2's GetConfig returns
  `ours+bigout` byte for byte: in 320x240, out 320x240, `out_type 0x00040002`,
  `out0 = 2022c000` = the output buffer's physaddr, `flag_x104 = 1`,
  overrides 320/240, `x0A8 = 1`. The old run's "MVD keeps its own 720x576
  default" was wrong: bigout was live from probe 1 on, and the timing
  question is settled — MVD takes a config when offered and keeps it.
- **The 24 render failures were the harness's fallback, not MVD's.** The old
  table marked `usable` at compile time, and both accepted variants
  (`ours+ex`, `ours+bigout`) were marked unusable, so nothing was chosen and
  every render re-sent `cfg_ours` (in != out) — `0xD961710d` x 24. A raw
  `ControlFrameRendering` against MVD's actual live config returned `0x17000`
  OK. Rendering was never the problem; the fallback was.
- The decoder was healthy: 28 NALs, PARAMSET x3, INCOMPLETE x1, FRAMEREADY
  x24, no crash.

The harness now decides usability at runtime (`cfg_unusable()`): the input
must be the stream's geometry, the output must equal the input (MVD's rule),
and the BGR565 output must fit `OUT_BYTES` — `ControlFrameRendering` DMAs to
`physaddr_outdata0` with no length check. The winner is re-sent last and
named via `cfg_last_ok`; renders are gated on the live output fitting the
buffer and are skipped-and-counted (`render_skip`) otherwise — the safe
verdict for 864x480 or 720p streams, whose in==out output (829440 B,
1843200 B) exceeds the 192000 B buffer. For `G` this flips the outcome:
`ours+bigout` (320x240 in and out, 153600 B) becomes usable and live, and the
renders should return `0x17000` and land the picture. The picture is sideways
— a 320x240 output blitted as 240x400 — which is cosmetic (see Caveats).

## Run 6: video delivered

Run 5's setup (`cmd18.txt=0`, `G` 320x240) with the runtime-usability harness.
Everything came out as predicted (NOTES/14 §1.4.9):

- Probe 1 found a usable config: `ours+bigout` "accepted and usable for a
  320x240 stream", re-sent OK, and the post-SetConfig GetConfig diff shows
  **0 words differ** — the live config is exactly what was sent. Probe 2
  never ran.
- The `0x710e` discriminator resolved: `mvd-own` (out0 == 0) refused
  `0xD961710e`; `mvd-own+out0` — identical except `physaddr_outdata0` filled
  — accepted. **MVD requires a non-zero output-buffer address**, and
  `output_type 0x41001` is fine. The rule completes to: accepted ⟺ out == in
  and out0 != 0. *(Runs 7/8 revised "out == in" to "out <= in per dimension" —
  see below; the out0 != 0 half stands.)*
- **24 frames rendered, 0 failures, 0 skipped — verdict "decoded".** The
  picture reaches the output buffer and the top screen, sideways (cosmetic).
- Next: multi-slice (`B`), no-IDR (`C`..`F`) and the 720p budget (`H`..`M`)
  are measurable now — but 864x480 and 720p need a bigger output buffer
  first (their in==out output, 829440 B / 1843200 B, exceeds the 192000 B
  buffer, so renders would be skipped). *(The buffer grew to 1843200 B before
  run 7 — commit `31d4533`.)*

## Run 7: the chunked re-feed kills the service (fixture A, 720p)

First 720p run since the buffer grew — and the first direct evidence that
revises the "out == in" rule (NOTES/14 §1.4.10):

- Probe table, 15 variants: **13 accepted**, including `ours` (in 1280x720,
  out 240x400) — out != in, and accepted. The two refusals: `mvd-own`
  (`0xD961710e`, the `out0 == 0` rule) and `ours+smallin` (input forced to
  320x240, out 240x400 — output height 400 > input height 240,
  `0xD961710d`). The rule is **out <= in per dimension**, not out == in;
  runs 5/6's reading was overfit (every out!=in variant there had an output
  dimension larger than its input). 3dbrew agrees: output width/height "must
  be >=16, and must be <somewidth_statefield" — MVD tracks a geometry state
  the output must stay under.
- `ours+bigout` (in = out = 1280x720) accepted and usable -> live, re-sent
  OK, post-SetConfig GetConfig diff **0 words**.
- NALs 1-3 PARAMSET OK. NAL 4, the 72,540 B IDR: `0x17004` with
  `remaining = 72540` — nothing consumed, buffered. The harness then re-fed it
  in 65,536 B pieces ("retrying in 65536 B pieces") — a truncated slice — and
  the log ends there: MVD faulted on the truncated input.
- Fix (commit `1eb2c88`): the chunked re-feed is removed entirely. There is
  no per-call input cap to find — the whole 72,540 B NAL came back
  INCOMPLETEPROCESSING without faulting, exactly like the 22 KB IDR at
  320x240 — so oversized NALs are refused exactly like small ones, and the
  robot's own 12-15 KB slices were never the problem.

## Run 8: the rule holds at 720p; the first P slice still faults (fixture A)

Same fixture, fixed build (NOTES/14 §1.4.11):

- Probe table identical to run 7: 13 of 15 accepted, the only refusals
  `mvd-own` (`0x710e`) and `ours+smallin` (`0x710d`) — zero exceptions to
  out <= in per dimension AND out0 != 0 across runs 5-8.
- `ours+bigout` live (in = out = 1280x720, 0-word diff); the IDR is buffered
  and skipped ("skipped, not split" — the run-7 fix held); the log ends line
  91 at "nal 5 t1 12508 B": the crash is inside `ProcessVideoFrame` on the
  first P slice, **with a live 720p config in place**.
- Crash signature identical to runs 3/4 (no new Luma dump exists — the SD's
  `crash_dump_00000000.dmp` is 668 B, dated Dec 3): data abort inside the
  `mvd` service, `far = 0`, `r1 = 1280*720*3/2 - 32` — a memset-style fill
  of one 720p YUV420 frame (1,382,400 B minus 32) through NULL.
- Two candidate mechanisms, both rooted in the `mvd` process:
  (a) the frame store is fixed at init at the pristine 720x576 geometry
  (622,080 B/frame) and SetConfig stores but never resizes it — 3dbrew: "the
  configuration doesn't seem to change at all while SKATER is running video
  processing"; a 720p frame (1,382,400 B) overruns it. (b) lazy DPB
  allocation failure: refs = 5 -> 6 x 1,382,400 B = 8.3 MB allocated at the
  first P slice that needs a reference; the allocation fails and the frame
  fill goes through NULL. The fill-through-NULL signature leans toward (b).
- Pixel-count correlation: `G` 320x240 (76,800 px) and `L` 864x480 (414,720
  px — exactly 720x576's pixel count) both survived the same IDR->P sequence
  in run 3 (`L`'s P slice returned FRAMEREADY); 720p (921,600 px) faulted in
  every state tried — pristine default (runs 3/4, incl. `M` at 600 kbit/s),
  accepted 720p config (run 8), chunked (run 7).
- Run 9: fixture `H` (720p, refs = 1, 314,020 B, 600 kbit/s) — the clean
  discriminator against `M` (720p, refs = 5, same geometry and bitrate): the
  DPB shrinks 6 x 1,382,400 -> 2 x 1,382,400 B. Survives -> the crash is
  DPB-size-driven (the ref budget matters; the robot's ref count is unknown,
  so a transcode is likely needed anyway). Same crash -> per-frame size vs
  the pristine 720x576 store is structural; declare 720p unsupported in this
  MVD state and pivot (robot `dji_camera -r` root shell, or a transcode
  box). Then `I`..`K` (refs 2..4) + `M` map the exact budget.
  *(Outcome: §"Run 9: 720p is unsupported" below — `H` faulted identically.)*

## Run 9: 720p is unsupported (fixture H) — and the dump proves it

Fixture `H` (720p, refs=1, 600 kbit/s), `cmd18.txt=0` (NOTES/14 §1.4.12).

- The log is runs 7/8's down to the failure point: probe table identical
  (13/15 accepted, refusals `mvd-own` `0x710e` + `ours+smallin` `0x710d`),
  `ours+bigout` live with 0-word diff, IDR (now 30,413 B) buffered and
  skipped ("skipped, not split" — the run-7 fix held), log ends line 91 at
  "nal 5 t1 5186 B": the first P slice, with a live accepted 720p config.
- **A Luma dump exists for the first time** (`crash_dump_00000001.dmp`,
  792 B) — the runs 3/7/8 signature is now dump-proven, not inferred: data
  abort in `mvd` (`0004013000004102`), `pc=0x0010f530`, `far=0`,
  `dfsr=0x805`, `r0=0`, `r1=0x001517e0` = 1280*720*3/2 - 32. The faulting
  instruction is a zero-fill loop storing to NULL (`subs r1, r1, #32` /
  `stmiacs r0!, {r2,r3,ip,lr}`, all-zero registers) — MVD clearing a frame
  buffer handed to it as NULL, counting down from exactly one 720p frame.
  The stack carries H's own NAL sizes (IDR 30,413 / P slice 5,186) plus the
  frame size 1,382,400 and chroma plane 230,400.
- **refs=1 did not save it.** H's DPB is ~2.8 MB vs M's ~8.3 MB — a third —
  and it faulted at the same instruction. The lazy-DPB-allocation theory
  (run 8's candidate b) is dead; the limit is per-frame, not ref-count-driven.
  `I`..`K` (refs 2..4) are not worth a run: there is no budget to map.
- **The mechanism that remains (run 8's candidate a), with its why:** the
  pristine store is 720x576 = 622,080 B/frame. `L` (864x480 = 414,720 px =
  622,080 B/frame) fits it *exactly* — that is why run 3's `L` survived;
  `G` fits trivially; 720p (1,382,400 B/frame = 2.22x) has nowhere to live.
  SetConfig changes the geometry MVD stores (0-word diff) but not the store
  (3dbrew: "the configuration doesn't seem to change at all while SKATER is
  running video processing"); the IDR is buffered and never decoded, so the
  first P slice is the first real frame fill — a 720p frame has no slot in a
  store built for 720x576, the frame pointer comes back NULL, and the fill
  faults at `far=0`.
- **Verdict: 720p is unsupported in this MVD state.** The ceiling is the
  pristine 720x576 frame store; no wire-level or harness lever resizes it
  (`mvdstdInit` takes no geometry, SetConfig does not resize, no MVD command
  does). Streams <= 720x576 decode fine (run 3's `L`, run 6's 24 frames).
  The pivot is source-side picture size: a root shell on the robot to relaunch
  `dji_camera -r width*height` at <= 720x576 (§1.4.5 — not reachable over the
  wire), or a transcode on a companion box.

## What each status means

`0x17000` OK, `0x17001` PARAMSET (SPS/PPS accepted), `0x17002` BUSY (retried),
`0x17003` FRAMEREADY, `0x17004` INCOMPLETEPROCESSING, `0x17007` NALUPROCFLAG.

On the SetConfig side, runs 5-8 established: `0xD961710D` = an output
dimension larger than its input (runs 5/6 saw every out!=in variant as out >
in, because at 320x240 the only output tried was 240x400; runs 7/8's `ours`
at 720p, out 240x400 <= in 1280x720, is accepted); `0xD961710E` =
`out0 == 0` (run 6 isolated it from `output_type 0x41001`: MVD's pristine
default with only `physaddr_outdata0` filled is accepted); `0xD9617109` = the
duplicate-`0x00180000` state, gone with `cmd18.txt=0`. All three are MVD's
module-92 codes under 3dbrew's layout (desc bits 0–9, module bits 10–17,
summary bits 21–26); only `0xD961710F` ("Invalid configuration") is documented.

The last one is a trap worth knowing: `mvdstdProcessVideoFrame`'s `flag`
argument must be **0**. When it is non-zero MVD returns `0x17007` for
`nal_unit_type 1` — "coded slice of a non-IDR picture" — and *skips the NAL*.
SKATER uses that as a decode speed-up; for us it would silently throw away every
P slice the robot sends.

## Caveats

- The picture is rendered into the **top** framebuffer as BGR565 while libctru
  set that framebuffer up as BGR8, and MVD does not rotate. So the image is
  cosmetic; the verdict is the histogram and the frame count.
- `mvdstdInit`/`mvdstdExit` run per fixture, so each fixture gets a clean MVD.
- The NAL staging buffer is 1 MB, linear, 64-byte aligned. Fixture A's IDR is
  72 KB, so nothing is truncated.
