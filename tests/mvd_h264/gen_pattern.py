#!/usr/bin/env python3
"""Synthetic YUV420p for the MVD fixtures -- no camera, no file, no ffmpeg.

The point is not pretty pictures.  It is to give x264 something with real
motion, hard edges and a realistic bit cost, so that (a) the fixtures live in
the same 1-2 Mbit/s range as the S1 link and (b) a frame the MVD drops or
conceals is visible on the 3DS screen instead of looking like a grey wash.

Writes I420 to stdout: 1280*720 luma, then two 640*360 chroma planes.
"""

import random
import sys

W, H = 1280, 720
FRAMES = 100
if len(sys.argv) > 1:                      # gen_pattern.py 320x240 25
    W, H = (int(v) for v in sys.argv[1].lower().split("x"))
if len(sys.argv) > 2:
    FRAMES = int(sys.argv[2])
NPX = W * H


def base_luma():
    """Diagonal gradient plus a static high-contrast checker block.

    The checker is the part that shows aliasing/scaling errors, and the
    gradient is the part that shows a wrong crop or a wrong stride.
    """
    plane = bytearray(NPX)
    for y in range(H):
        row = y * W
        base = (y * 3) & 0xFF
        for x in range(W):
            plane[row + x] = (base + x) & 0xFF
    for by in range(64, min(256, H), 32):
        for bx in range(64, min(256, W), 32):
            fill = 235 if ((by // 32) + (bx // 32)) % 2 else 16
            for y in range(by, min(by + 32, H)):
                plane[y * W + bx:y * W + bx + 32] = bytes([fill]) * 32
    return plane


def main():
    base = base_luma()
    # Flat mid-grey chroma: the test is geometry and slice handling, not colour.
    cb = bytes([128]) * ((W // 2) * (H // 2))
    cr = bytes([128]) * ((W // 2) * (H // 2))

    # A smooth gradient plus a box encodes for almost nothing -- x264 measured
    # 300 kbit/s at crf 18 -- so sparse random speckle, one byte in eight, is
    # mixed in to reach the S1's bit rate.  Everything here is at C speed: a
    # per-pixel Python loop over 921k samples per frame would take minutes.
    rnd = random.Random(0x51)
    mask_int = int.from_bytes(bytes([0, 0, 0, 0, 0, 0, 0, 0xFF]) * (NPX // 8), "big")
    side = min(200, W // 2, H // 2)      # the box has to fit the frame

    out = sys.stdout.buffer
    for f in range(FRAMES):
        # A box that walks the frame: forces real inter prediction, and its
        # position tells you which frame you are actually looking at.
        bx = (f * 11) % (W - side)
        by = (f * 5) % (H - side)
        lum = bytearray(base)          # fresh plane, so old boxes do not smear
        for y in range(by, by + side):
            row = y * W + bx
            lum[row:row + side] = bytes([235 if (y - by) < side // 2 else 16]) * side
        noise = (int.from_bytes(rnd.randbytes(NPX), "big") & mask_int).to_bytes(NPX, "big")
        out.write((int.from_bytes(bytes(lum), "big") ^ int.from_bytes(noise, "big"))
                  .to_bytes(NPX, "big"))
        out.write(cb)
        out.write(cr)


if __name__ == "__main__":
    main()
