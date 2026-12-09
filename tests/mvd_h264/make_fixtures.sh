#!/bin/sh
# Build the H.264 fixtures that answer the two open questions in NOTES/14
# §1.4.6 -- does the New 3DS MVD take multiple slices per picture, and can it
# start without an IDR -- without ever touching the robot.
#
# Everything is encoded at the S1's shape: 1280x720, 25 fps, **Main profile
# (CABAC)**, ~1500 kbit/s.  Only the variables below change.
#
#   fixture            slices  IDR?   refs  level   what it isolates
#   A_s1_idr           1       yes    5     3.1     sanity: must decode
#   B_s3_idr           3       yes    5     3.1     multi-slice
#   C_s1_noidr         1       no     1     3.1     no IDR at all
#   D_s3_noidr         3       no     1     3.1     both at once
#   E_s3_noidr_l41     3       no     1     4.1     the robot's declared level,
#                                                   SPS/PPS every 45 pictures
#   F_join_mid         3       no     1     4.1     joining live: starts on a P
#                                                   slice, references missing
#   G_small            1       yes    5     3.0     control: 320x240, so MVD's
#                                                   own sizing is trivially
#                                                   enough.  If this fails, the
#                                                   call sequence is at fault
#                                                   and no 720p result means
#                                                   anything
#   H_s1_idr_ref1      1       yes    1     3.1     720p at 600 kbit/s, so every
#                                                   NAL is under 64 KB: two frame
#                                                   buffers instead of six
#   I/J/K_s1_idr_refN  1       yes    2..4  3.1     the 720p frame-store sweep.
#                                                   With M at ref=5, H..M is the
#                                                   reference budget a 720p stream
#                                                   may use, measured on NAL
#                                                   sizes MVD accepts
#   L_864x480_ref5     1       yes    5     3.2     control at a size the New 3DS
#                                                   browser is known to decode
#                                                   (854x480 rounded up to mod16;
#                                                   MVD_DEFAULT_WORKBUF_SIZE is
#                                                   sized for it).  If this
#                                                   fails, the harness is wrong
#   M_s1_idr_lowbr     1       yes    5     3.1     A, at 600 kbit/s: the same
#                                                   720p/1-slice/refs=5 shape with
#                                                   every NAL under 64 KB.  If M
#                                                   decodes and A does not, MVD has
#                                                   a per-call input cap and the
#                                                   720p failures were a fixture
#                                                   artifact -- the S1's own slices
#                                                   are 12-15 KB
#
# A fails, M passes      -> per-call NAL size cap, not 720p: re-feed in chunks
#                           (sdmc:/mvd/chunk.txt) and trust B..F instead.
# A passes, M fails      -> not a size cap; the 1500 kbit/s picture content itself
#                           is what MVD objects to.
# A passes, B fails      -> single-slice is mandatory, so the 3f/09 id 1004
#                           probe (tools/stream_res_probe.py) is the whole game.
# A and C pass           -> the missing IDR is survivable.
# only A passes          -> a transcoder on a companion box is unavoidable.
# G or L fails           -> the harness, not MVD: nothing else is evidence yet.
# H passes, A fails      -> the frame store is the limit rather than 720p, and
#                           the smallest passing ref count in H..K is the budget.
#
# Two honest gaps versus the real link.  x264's --intra-refresh works at
# macroblock granularity and forces ref=1, while the S1 refreshes whole slices
# (§1.4.2) with an unknown reference count; so C/D/E test "no IDR", not "the
# S1's exact refresh pattern".  And the S1's own max_dec_frame_buffering is
# still unknown -- no capture in the parent repo holds a video packet.
#
# Needs x264 on PATH.  Output lands in fixtures/; copy those to the SD card.

set -e
cd "$(dirname "$0")"

OUT=fixtures
mkdir -p "$OUT"
YUV="$OUT/pattern.yuv"

if [ ! -f "$YUV" ]; then
	echo "generating pattern.yuv (138 MB)..."
	python3 gen_pattern.py > "$YUV"
fi

# --cabac is not optional: the ultrafast preset turns CABAC off and x264 then
# silently drops the requested profile to Baseline, which is not the S1's.
# The VBV pair is not optional either: plain ABR overshot to 2.8 Mbit/s on this
# pattern, and the S1 sits at 1-2 Mbit/s (NOTES/14 §1.4.1).
common="--input-res 1280x720 --fps 25 --profile main --cabac --ref 5 \
	--bitrate 1500 --vbv-maxrate 1500 --vbv-bufsize 1500 \
	--preset ultrafast --no-scenecut"

echo "== A: 1 slice, IDR every 25"
x264 $common --level 3.1 --slices 1 --keyint 25 -o "$OUT/A_s1_idr.264" "$YUV" 2>&1 | tail -1

echo "== B: 3 slices, IDR every 25"
x264 $common --level 3.1 --slices 3 --keyint 25 -o "$OUT/B_s3_idr.264" "$YUV" 2>&1 | tail -1

echo "== C: 1 slice, periodic intra refresh, IDR pictures removed"
x264 $common --level 3.1 --slices 1 -I infinite --intra-refresh --bframes 0 \
	-o "$OUT/C_raw.264" "$YUV" 2>&1 | tail -1
python3 cut_stream.py "$OUT/C_raw.264" "$OUT/C_s1_noidr.264" --drop-idr

echo "== D: 3 slices, same"
x264 $common --level 3.1 --slices 3 -I infinite --intra-refresh --bframes 0 \
	-o "$OUT/D_raw.264" "$YUV" 2>&1 | tail -1
python3 cut_stream.py "$OUT/D_raw.264" "$OUT/D_s3_noidr.264" --drop-idr

echo "== E: as D, declared level 4.1, SPS/PPS re-sent every 45 pictures"
x264 $common --level 4.1 --slices 3 -I infinite --intra-refresh --bframes 0 \
	-o "$OUT/E_raw.264" "$YUV" 2>&1 | tail -1
python3 cut_stream.py "$OUT/E_raw.264" "$OUT/E_s3_noidr_l41.264" --drop-idr --resend-sps 3 45

echo "== F: join in progress -- starts at picture 31, no intra frame in sight"
python3 cut_stream.py "$OUT/E_s3_noidr_l41.264" "$OUT/F_join_mid.264" --start-picture 31 --resend-sps 3 45

echo "== G: 320x240 control -- not the S1's shape on purpose: MVD's own sizing"
echo "   is trivially enough here, so a failure is a call-sequence bug"
python3 gen_pattern.py 320x240 25 > "$OUT/small.yuv"
x264 --input-res 320x240 --fps 25 --profile main --cabac --ref 5 --level 3.0 \
	--bitrate 500 --vbv-maxrate 500 --vbv-bufsize 500 \
	--preset ultrafast --no-scenecut --slices 1 --keyint 25 \
	-o "$OUT/G_small.264" "$OUT/small.yuv" 2>&1 | tail -1
rm -f "$OUT/small.yuv"

# The 720p reference sweep runs at 600 kbit/s rather than the S1's 1500, and
# that is not cosmetic.  At 1500 kbit/s every IDR in a single-slice 720p stream
# is 70-90 KB, and the first two on-console runs refused exactly those NALs --
# INCOMPLETEPROCESSING with remaining == the whole size -- while consuming every
# NAL under 64 KB exactly.  Keeping this sweep's NALs small is what makes it
# measure the frame store instead of whatever MVD's per-call input limit is.
small="--input-res 1280x720 --fps 25 --profile main --cabac \
	--bitrate 600 --vbv-maxrate 600 --vbv-bufsize 600 \
	--preset ultrafast --no-scenecut --level 3.1 --slices 1 --keyint 25"

echo "== M: 720p, 1 slice, IDR, ref=5, 600 kbit/s -- A with every NAL under 64 KB"
x264 $small --ref 5 -o "$OUT/M_s1_idr_lowbr.264" "$YUV" 2>&1 | tail -1

echo "== H/I/J/K: that same small-NAL stream at ref=1..4 -- a sweep of MVD's 720p"
echo "   frame store.  With M at ref=5, H..M is the reference budget a 720p stream"
echo "   may use, measured on NAL sizes MVD is known to accept."
for r in 1 2 3 4; do
	name=$(echo HIJK | cut -c$r)
	x264 $small --ref $r -o "$OUT/${name}_s1_idr_ref$r.264" "$YUV" 2>&1 | tail -1
done

echo "== L: 864x480, 1 slice, IDR, ref=5 -- at least as big as the size the New"
echo "   3DS browser decodes (854x480), and MVD_DEFAULT_WORKBUF_SIZE is its"
echo "   CalculateWorkBufSize answer, so MVD must take it.  A failure here is a"
echo "   harness bug, not a 720p limit.  864 rather than 854 on purpose: x264"
echo "   r3222 mis-crops non-mod-16 widths (--input-res 854x480 yields an SPS"
echo "   with coded 53x29 MB and a 5-row crop, i.e. 848x459), and a fixture"
echo "   whose SPS lies about its own size is not a useful control."
python3 gen_pattern.py 864x480 25 > "$OUT/mid.yuv"
x264 --input-res 864x480 --fps 25 --profile main --cabac --ref 5 --level 3.2 \
	--bitrate 1200 --vbv-maxrate 1200 --vbv-bufsize 1200 \
	--preset ultrafast --no-scenecut --slices 1 --keyint 25 \
	-o "$OUT/L_864x480_ref5.264" "$OUT/mid.yuv" 2>&1 | tail -1
rm -f "$OUT/mid.yuv"

rm -f "$OUT"/*_raw.264
echo
ls -l "$OUT"/*.264
