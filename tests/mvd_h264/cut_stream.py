#!/usr/bin/env python3
"""Cut an Annex-B stream into the shapes the S1 link actually has.

x264 will not produce these directly, and none of them can be tested against a
live robot, so they are built by editing a good encode at NAL granularity --
whole pictures only, never bit surgery inside a slice.

  --drop-idr         remove every nal_unit_type 5 picture.  What is left is a
                     stream with no IDR anywhere, which is NOTES/14 §1.4.2's
                     finding about the S1 camera.
  --start-picture N  keep the parameter sets, then begin at picture N.  This is
                     what joining a live stream looks like: the first frame is a
                     P slice whose references were never sent.
  --resend-sps K E   re-insert SPS+PPS in front of every E-th picture (K slices
                     per picture).  The S1 re-sends them every 45 frames.

Usage: cut_stream.py IN.264 OUT.264 [--drop-idr] [--start-picture N]
                                    [--resend-sps SLICES EVERY]
"""

import sys

START = b"\x00\x00\x01"
SLICE_TYPES_NAL = (1, 2, 5)


def split(blob):
    """Annex-B -> [(nal_type, whole_nal_including_start_code)]."""
    pos = [i for i in range(len(blob) - 2) if blob[i:i + 3] == START]
    return [(blob[p + 3] & 0x1F, blob[p:(pos[k + 1] if k + 1 < len(pos) else len(blob))])
            for k, p in enumerate(pos)]


def _rbsp(raw):
    """NAL including start code -> emulation-prevention-removed RBSP bytes."""
    body = raw[4:]
    out = bytearray()
    i = 0
    while i < len(body):
        if body[i] == 3 and i >= 2 and body[i - 1] == 0 and body[i - 2] == 0:
            i += 1
            continue
        out.append(body[i])
        i += 1
    return bytes(out)


def first_mb_of(raw):
    """first_mb_in_slice, ue(v), from the start of the slice header.

    Only the leading ue(v) is decoded, which is enough to tell "start of a
    picture" (0) from "another slice of the same picture" (>0).
    """
    bits = "".join(f"{b:08b}" for b in _rbsp(raw))
    i = n = 0
    while i < len(bits) and bits[i] == "0":
        i += 1
        n += 1
    if i + n > len(bits):
        return 0
    return (1 << n) - 1 + int(bits[i:i + n] or "0", 2)


def main():
    src, dst = sys.argv[1], sys.argv[2]
    args = sys.argv[3:]
    drop_idr = "--drop-idr" in args
    start_pic = int(args[args.index("--start-picture") + 1]) \
        if "--start-picture" in args else 1
    resend = None
    if "--resend-sps" in args:
        resend = (int(args[args.index("--resend-sps") + 1]),
                  int(args[args.index("--resend-sps") + 2]))

    nals = split(open(src, "rb").read())
    sps = next(n for t, n in nals if t == 7)
    pps = next(n for t, n in nals if t == 8)

    out, pic, seen, dropped = bytearray(), 0, 0, 0
    header_done = False
    for t, raw in nals:
        if t not in SLICE_TYPES_NAL:
            # SPS/PPS/SEI/AUD: keep the ones at the head, drop the rest -- the
            # --resend-sps pass re-inserts them where they belong.
            if not header_done and t in (7, 8, 6):
                out += raw
            continue
        header_done = True
        if t == 5 and drop_idr:
            dropped += 1
            continue
        if first_mb_of(raw) == 0:
            pic += 1
        if pic < start_pic:
            dropped += 1
            continue
        if resend and first_mb_of(raw) == 0 and (pic - start_pic) % resend[1] == 0:
            out += sps + pps
        out += raw
        seen += 1

    open(dst, "wb").write(bytes(out))
    print(f"{src} -> {dst}: {seen} slice NALs kept, {dropped} dropped"
          + (f", SPS+PPS re-inserted every {resend[1]} pictures" if resend else ""))


if __name__ == "__main__":
    main()
