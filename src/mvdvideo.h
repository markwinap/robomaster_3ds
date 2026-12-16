/*
 * mvdvideo — the station app's MVD H.264 decode path.
 *
 * The proven call sequence from tests/mvd_h264 (runs 6-9, NOTES/14 §1.4.12),
 * minus everything that was a probe: one config shape (the run-9 winner,
 * harness variant "ours+bigout"), no variant table, no duplicate 0x00180000,
 * and an SPS pixel-budget gate *before* mvdstdInit() — run 9 proved the MVD
 * frame store is fixed at init at pristine 720x576 (622,080 B/frame), so a
 * stream over 414,720 px/frame has no slot and faults the service, which
 * takes the whole app with it.  864x480 = 414,720 px fits exactly.
 *
 * Input is whole NAL units with their 3-byte 00 00 01 prefix, exactly what
 * streambuf emits.  A fresh frame sets a flag; the caller blits to the top
 * framebuffer (mvdvideo_blit_top) *after* its own C2D HUD draw, so the video
 * covers the HUD only when frames are actually flowing.
 */
#ifndef RM3DS_MVDVIDEO_H
#define RM3DS_MVDVIDEO_H

#include <stdint.h>
#include <stddef.h>

/* Per-frame pixel ceiling of MVD's init-time frame store: the store is one
 * 720x576 YUV420 frame (622,080 B), so any picture bigger than that has no
 * slot and the fill faults at NULL (run 9, dump-proven). */
#define MVDVIDEO_PIXEL_BUDGET 414720u

/* Output buffer: BGR565 for the largest stream the gate admits. */
#define MVDVIDEO_OUT_BYTES (MVDVIDEO_PIXEL_BUDGET * 2u)

typedef enum {
    MV_VID_OFF = 0,        /* nothing initialised yet (waiting for first SPS) */
    MV_VID_LIVE,           /* mvdstdInit done, decoding */
    MV_VID_UNSUPPORTED,    /* SPS over the pixel budget: MVD stays untouched */
    MV_VID_FAILED          /* init or allocation failed; err says why */
} mvdvideo_state_t;

/* Allocate the linear buffers and check for MVD at all (New 3DS only).  Does
 * NOT call mvdstdInit -- that waits for the stream's first SPS so the work
 * buffer can be sized from the real geometry.  Returns 0 on success, -1 with
 * mvdvideo_err() set on failure. */
int mvdvideo_init(void);

/* Tear down: mvdstdExit + linearFree.  Safe to call when never inited. */
void mvdvideo_exit(void);

/* One complete NAL unit, 3-byte start-code prefix included (streambuf form).
 * On the first SPS this parses it, applies the pixel-budget gate, and if it
 * passes, initialises MVD and sets the winner config.  Never crashes: an
 * unsupported or oversize stream is counted and dropped. */
void mvdvideo_feed(const uint8_t *nal, size_t len);

/* 1 (and clear the flag) when a frame has been rendered since the last call. */
int mvdvideo_take_fresh(void);

/* Invalidate the output buffer's cache and copy the newest frame to the top
 * framebuffer, clamped to the framebuffer's own size.  Call after the C2D
 * draw.  No-op when no frame is ready. */
void mvdvideo_blit_top(void);

mvdvideo_state_t mvdvideo_state(void);
const char *mvdvideo_err(void);

/* One line for the bottom-screen status: state, geometry, frame/NAL counts,
 * config verdict.  Never longer than cap bytes. */
void mvdvideo_status(char *buf, size_t cap);

#endif /* RM3DS_MVDVIDEO_H */