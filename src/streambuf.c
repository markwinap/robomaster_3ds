/*
 * streambuf — Annex-B H.264 reassembler (see streambuf.h).
 *
 * The algorithm: hold the byte stream in a growing buffer; every time a start
 * code is found, the bytes between the previous start code and this one form a
 * complete NAL and are emitted.  The trailing (incomplete) NAL's bytes are kept
 * for the next chunk, and the scan resumes a few bytes before the end so a code
 * split across the chunk boundary is still found when its tail arrives.
 *
 * Details that make it match the MVD harness's proven span math:
 *
 *  - A 4-byte start code is 00 00 00 01; its leading zero_byte is not part of
 *    the code proper.  The harness's nal_span() ends each NAL where the next
 *    code's 3-byte 00 00 01 begins (off = sc + plen - 3 at both ends), so the
 *    emitted NAL is [this code's 00 00 01, next code's 00 00 01).  The extra
 *    leading zero stays with the *previous* NAL's tail -- which is exactly the
 *    "remaining == 1, the trailing zero of the next start code" case the
 *    harness documented as normal.
 *
 *  - The scan resumes from len-3 when no code is found: a 4-byte code can
 *    start as little as 3 bytes before the buffer end (00 00 00 held, the 01
 *    arrives with the next chunk), so anything earlier was already scanned.
 *
 *  - A chunk that cannot fit is compacted first (drop everything before the
 *    last un-emitted start code); if it still cannot fit, the chunk is dropped
 *    and counted.  A corrupt stream degrades instead of crashing.
 */
#include "streambuf.h"
#include <string.h>

void streambuf_init(streambuf_t *sb, uint8_t *buf, size_t cap,
                    void (*on_nal)(const uint8_t *, size_t, void *), void *ctx)
{
    memset(sb, 0, sizeof *sb);
    sb->buf = buf;
    sb->cap = cap;
    sb->on_nal = on_nal;
    sb->ctx = ctx;
}

void streambuf_reset(streambuf_t *sb)
{
    sb->len = 0;
    sb->scan_from = 0;
    sb->have_sc = 0;
    sb->last_prefix = 0;
    sb->last_plen = 3;
}

/* Find the next start code at or after `from`; returns its offset, or sb->len
 * when there is none.  *len is 3 or 4.  Same matching rule as h264_find_sc():
 * 00 00 01, or 00 00 00 01 (the extra leading zero belongs to the code). */
static size_t find_sc(const streambuf_t *sb, size_t from, int *len)
{
    const uint8_t *d = sb->buf;

    for (size_t p = from; p + 2 < sb->len; p++) {
        if (d[p] || d[p + 1]) continue;
        if (d[p + 2] == 1) { *len = 3; return p; }
        if (d[p + 2] == 0 && p + 3 < sb->len && d[p + 3] == 1) {
            *len = 4;
            return p;
        }
    }
    *len = 0;
    return sb->len;
}

void streambuf_feed(streambuf_t *sb, const uint8_t *data, size_t len)
{
    if (!sb->buf || len == 0)
        return;

    /* Make room: drop everything before the last un-emitted start code. */
    if (sb->len + len > sb->cap) {
        if (sb->have_sc) {
            size_t keep = sb->last_prefix;
            memmove(sb->buf, sb->buf + keep, sb->len - keep);
            sb->len -= keep;
            sb->last_prefix = 0;
            sb->scan_from = 0;
        }
        if (sb->len + len > sb->cap) {
            /* Still cannot fit: drop the chunk.  Counted, never fatal. */
            sb->n_dropped++;
            return;
        }
    }

    size_t at = sb->len;
    memcpy(sb->buf + at, data, len);
    sb->len = at + len;
    if (sb->len > sb->max_len) sb->max_len = sb->len;

    /* Emit every complete NAL: [last code's 00 00 01, this code's 00 00 01). */
    size_t scan = sb->scan_from;
    for (;;) {
        int plen;
        size_t sc = find_sc(sb, scan, &plen);
        if (sc >= sb->len) {
            /* No more codes in the buffer.  Resume 3 bytes before the end:
             * that is the earliest a code can still start with only its tail
             * missing (4-byte form, 00 00 00 held). */
            sb->scan_from = sb->len > 3 ? sb->len - 3 : 0;
            return;
        }

        if (sb->have_sc) {
            /* Complete NAL: from the last code's 00 00 01 (skipping a
             * 4-byte code's leading zero) to this code's 00 00 01. */
            size_t start = sb->last_prefix + (sb->last_plen == 4 ? 1 : 0);
            size_t end = sc + (plen == 4 ? 1 : 0);
            if (end > start) {
                sb->n_nals++;
                if (sb->on_nal)
                    sb->on_nal(sb->buf + start, end - start, sb->ctx);
            }
        }
        sb->have_sc = 1;
        sb->last_prefix = sc;
        sb->last_plen = plen;
        scan = sc + (size_t)plen;
    }
}
