/*
 * streambuf — Annex-B H.264 reassembler for live video.
 *
 * The robot's type-2 stream packets (and the proxy box's forwarded datagrams)
 * carry a contiguous Annex-B byte stream that is cut at arbitrary packet
 * boundaries: a single NAL unit is routinely split across several packets, and
 * one packet can hold the tail of one NAL and the head of the next.  MVD, on
 * the other hand, wants whole NAL units, each beginning with its 3-byte
 * 00 00 01 prefix (the form mvdstdProcessVideoFrame documents and the devkitPro
 * example builds).  This buffers the incoming chunks and emits each *complete*
 * NAL in exactly that form, via a callback.
 *
 * A NAL is only emitted once the NEXT start code has arrived — that next code
 * is what tells us where the current NAL ends (and the harness's nal_span()
 * ends each span where the next code's 3-byte prefix begins, so a complete NAL
 * is [this code's prefix, next code's prefix)).  The cost is one NAL of latency,
 * which is irrelevant at video rates.
 *
 * ctru-free on purpose, so the split-across-boundary logic is host-testable
 * (tests/test_streambuf.c) against the same fixtures the console decodes.
 */
#ifndef RM3DS_STREAMBUF_H
#define RM3DS_STREAMBUF_H

#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint8_t *buf;      /* caller-owned accumulation buffer, cap bytes */
    size_t cap;
    size_t len;        /* bytes currently held */

    /* Emitted once per complete NAL: nal points at the 3-byte 00 00 01 prefix,
     * len includes it.  Ready to hand to mvdvideo_feed(). */
    void (*on_nal)(const uint8_t *nal, size_t len, void *ctx);
    void *ctx;

    /* scan state */
    size_t scan_from;          /* where to resume looking for start codes */
    int have_sc;               /* a start code has been seen in the buffer */
    size_t last_prefix;        /* offset of the current (incomplete) NAL's code */
    int last_plen;             /* that code's length, 3 or 4 */

    /* counters, for the HUD and the log */
    size_t n_nals;             /* complete NALs emitted */
    size_t n_dropped;          /* chunks dropped when the buffer could not hold them */
    size_t max_len;            /* high-water mark of len, for sizing the buffer */
} streambuf_t;

void streambuf_init(streambuf_t *sb, uint8_t *buf, size_t cap,
                    void (*on_nal)(const uint8_t *, size_t, void *), void *ctx);

/* Append one chunk of the byte stream (a packet payload).  Emits any NALs that
 * became complete.  Never fails: a chunk that cannot fit after compacting is
 * dropped and counted, so a corrupt or oversized stream degrades, not crashes. */
void streambuf_feed(streambuf_t *sb, const uint8_t *data, size_t len);

/* Forget all buffered bytes (e.g. when the video mode changes or the link drops). */
void streambuf_reset(streambuf_t *sb);

#endif /* RM3DS_STREAMBUF_H */