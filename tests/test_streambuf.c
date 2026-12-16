/*
 * Host-side test for the Annex-B reassembler (src/streambuf.c).
 *
 * The property that matters: whatever chunk boundaries the live stream happens
 * to have, the NALs streambuf emits must be byte-identical to what the MVD
 * harness's whole-buffer scan produces (h264_find_sc + the nal_span math:
 * [this code's 00 00 01, next code's 00 00 01), the leading zero_byte of a
 * 4-byte code attributed to the *previous* NAL's tail -- the harness's
 * "remaining == 1" case).  The reference below is that scan, transcribed from
 * tests/mvd_h264/source/main.c.
 *
 * Build & run:  make -C tests test
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "streambuf.h"

static int failures;

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (!(cond)) {                                      \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);     \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
            failures++;                                     \
        }                                                   \
    } while (0)

/* A set of collected NALs, stored contiguously with per-NAL lengths. */
typedef struct {
    uint8_t *data;   /* one big slab */
    size_t *lens;
    int n, cap;
    size_t cursor;   /* write position in data */
} nalset_t;

static void nalset_init(nalset_t *s, int cap)
{
    s->data = calloc(1, 1 << 16);
    s->lens = calloc((size_t)cap, sizeof(size_t));
    s->n = 0;
    s->cap = cap;
    s->cursor = 0;
}

static void nalset_free(nalset_t *s)
{
    free(s->data);
    free(s->lens);
}

static void nalset_add(nalset_t *s, const uint8_t *b, size_t len)
{
    if (s->n >= s->cap || s->cursor + len > (1 << 16)) return;
    memcpy(s->data + s->cursor, b, len);
    s->lens[s->n] = len;
    s->n++;
    s->cursor += len;
}

static void nalset_reset(nalset_t *s) { s->n = 0; s->cursor = 0; }

/* ---- reference: the harness's whole-buffer NAL scan ---- */

static size_t ref_find_sc(const uint8_t *d, size_t size, size_t from, int *len)
{
    for (size_t p = from; p + 2 < size; p++) {
        if (d[p] || d[p + 1]) continue;
        if (d[p + 2] == 1) { *len = 3; return p; }
        if (d[p + 2] == 0 && p + 3 < size && d[p + 3] == 1) {
            *len = 4;
            return p;
        }
    }
    *len = 0;
    return size;
}

/* Each NAL starts at its code's 00 00 01 (off = sc + plen - 3) and ends where
 * the next code's 00 00 01 begins (nx + nlen - 3), exactly as the harness's
 * nal_span() does. */
static void ref_scan(const uint8_t *data, size_t size, nalset_t *out)
{
    nalset_reset(out);
    for (size_t p = 0; p < size;) {
        int plen, nlen;
        size_t sc = ref_find_sc(data, size, p, &plen);
        if (sc >= size) break;
        size_t nx = ref_find_sc(data, size, sc + plen, &nlen);
        size_t off = sc + plen - 3;
        size_t end = (nx >= size ? size : nx + nlen - 3);
        if (end > off)
            nalset_add(out, data + off, end - off);
        p = nx;
    }
}

static int sets_equal(const nalset_t *got, const nalset_t *want, int n_want)
{
    if (got->n != n_want) {
        printf("  emitted %d NALs, reference has %d\n", got->n, n_want);
        return 0;
    }
    size_t off_g = 0, off_w = 0;
    for (int i = 0; i < n_want; i++) {
        if (got->lens[i] != want->lens[i]) {
            printf("  NAL %d: length %zu, want %zu\n", i, got->lens[i],
                   want->lens[i]);
            return 0;
        }
        if (memcmp(got->data + off_g, want->data + off_w, got->lens[i]) != 0) {
            printf("  NAL %d bytes differ\n", i);
            return 0;
        }
        off_g += got->lens[i];
        off_w += want->lens[i];
    }
    return 1;
}

/* ---- the test stream ----
 *
 * Mixed 3- and 4-byte start codes, payloads that contain 00 00 bytes (which
 * must not be mistaken for codes), and a payload ending in 00 so the next
 * 4-byte code's leading zero lands in this NAL's tail -- the harness's
 * "remaining == 1" case.
 */
static const uint8_t STREAM[] = {
    0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x00,          /* SPS-ish, 4B */
    0x00, 0x00, 0x01, 0x68, 0xce, 0x3c, 0x80,                /* PPS, 3B */
    0x00, 0x00, 0x01, 0x67, 0x00, 0x00, 0x00, 0x03, 0x00,    /* zeros inside */
    0x00, 0x00, 0x00, 0x01, 0x61, 0x88, 0x00, 0x00, 0x00,    /* ends in 00 */
    0x00, 0x00, 0x01, 0x41, 0x0a,                            /* 3B after */
    0x00, 0x00, 0x00, 0x01, 0x01, 0x02, 0x03, 0x04,
};

static void on_nal_collect(const uint8_t *nal, size_t len, void *ctx)
{
    nalset_add(ctx, nal, len);
}

static void test_differential(void)
{
    nalset_t ref, ref2, got;
    nalset_init(&ref, 64);
    nalset_init(&ref2, 64);
    nalset_init(&got, 64);
    ref_scan(STREAM, sizeof STREAM, &ref);
    CHECK(ref.n >= 5, "reference found %d NALs, want >= 5", ref.n);

    /* Feed the stream in one lump and in many chunk sizes; every chunking must
     * produce the same emissions as the reference minus its trailing NAL (the
     * trailing NAL is only emitted once a following code arrives). */
    static const int CHUNKS[] = { 1, 2, 3, 5, 8, 13, 64, (int)sizeof STREAM };
    static uint8_t ext[sizeof STREAM + 4];
    memcpy(ext, STREAM, sizeof STREAM);
    memcpy(ext + sizeof STREAM, "\x00\x00\x01\xaa", 4); /* sentinel + 1 byte */
    ref_scan(ext, sizeof ext, &ref2);

    uint8_t sbuf[1 << 16];
    for (unsigned ci = 0; ci < sizeof CHUNKS / sizeof CHUNKS[0]; ci++) {
        int k = CHUNKS[ci];
        streambuf_t sb;
        nalset_reset(&got);
        streambuf_init(&sb, sbuf, sizeof sbuf, on_nal_collect, &got);

        for (size_t p = 0; p < sizeof STREAM; p += (size_t)k) {
            size_t n = sizeof STREAM - p < (size_t)k ? sizeof STREAM - p
                                                    : (size_t)k;
            streambuf_feed(&sb, STREAM + p, n);
        }
        CHECK(sets_equal(&got, &ref, ref.n - 1),
              "chunk %d: emissions != reference minus trailing NAL", k);

        /* The sentinel code completes the trailing NAL; its one payload byte
         * is held.  Compare against the extended reference minus its last. */
        streambuf_feed(&sb, ext + sizeof STREAM, 4);
        CHECK(sets_equal(&got, &ref2, ref2.n - 1),
              "chunk %d: after sentinel != extended reference minus last", k);
    }
    nalset_free(&ref);
    nalset_free(&ref2);
    nalset_free(&got);
}

static void test_split_codes(void)
{
    /* Every possible single split point, fed as two chunks: this is the case
     * the robot's packet boundaries actually produce.  Each split must emit
     * the same total byte count as the one-lump feed (same NAL content). */
    nalset_t lump, split;
    nalset_init(&lump, 64);
    nalset_init(&split, 64);
    uint8_t sbuf[1 << 16];
    streambuf_t sb;

    nalset_reset(&lump);
    streambuf_init(&sb, sbuf, sizeof sbuf, on_nal_collect, &lump);
    streambuf_feed(&sb, STREAM, sizeof STREAM);

    for (size_t cut = 1; cut < sizeof STREAM; cut++) {
        nalset_reset(&split);
        /* Re-init so the emit callback points at `split` for this run (the
         * lump feed above left ctx pointing at `lump`). */
        streambuf_init(&sb, sbuf, sizeof sbuf, on_nal_collect, &split);
        streambuf_feed(&sb, STREAM, cut);
        streambuf_feed(&sb, STREAM + cut, sizeof STREAM - cut);
        CHECK(split.n == lump.n, "split %zu: %d NALs, lump has %d",
              cut, split.n, lump.n);
        if (split.n == lump.n) {
            size_t og = 0, ow = 0;
            int ok = 1;
            for (int i = 0; i < split.n && ok; i++) {
                ok = split.lens[i] == lump.lens[i] &&
                     memcmp(split.data + og, lump.data + ow, split.lens[i]) == 0;
                og += split.lens[i];
                ow += lump.lens[i];
            }
            CHECK(ok, "split %zu: bytes differ from lump", cut);
        }
    }
    nalset_free(&lump);
    nalset_free(&split);
}

static void test_overflow(void)
{
    /* A tiny buffer: chunks that cannot fit are dropped and counted, the
     * reassembler never overruns, and a stream that fits afterwards still
     * produces NALs. */
    uint8_t sbuf[64];
    nalset_t got;
    nalset_init(&got, 64);
    streambuf_t sb;
    streambuf_init(&sb, sbuf, sizeof sbuf, on_nal_collect, &got);

    uint8_t big[200];
    memset(big, 0x41, sizeof big);
    streambuf_feed(&sb, big, sizeof big);   /* can never fit: dropped */
    CHECK(got.n == 0 && sb.n_dropped == 1, "overflow: dropped=%zu nals=%d",
          sb.n_dropped, got.n);

    streambuf_reset(&sb);
    got.n = 0;
    const uint8_t ok[] = {
        0x00, 0x00, 0x01, 0x67, 0x01,
        0x00, 0x00, 0x01, 0x68, 0x02, 0x03,
        0x00, 0x00, 0x01, 0x61,
    };
    streambuf_feed(&sb, ok, sizeof ok);
    /* Three start codes -> two complete NALs (the trailing 0x61 NAL has no
     * following code yet, so it is held, not emitted). */
    CHECK(got.n == 2 && sb.n_dropped == 1,
          "overflow recovery: nals=%d dropped=%zu", got.n, sb.n_dropped);
    nalset_free(&got);
}

static void test_no_false_codes(void)
{
    /* Payloads full of 00 00 pairs must not invent NAL boundaries. */
    nalset_t got;
    nalset_init(&got, 64);
    uint8_t sbuf[256];
    streambuf_t sb;
    streambuf_init(&sb, sbuf, sizeof sbuf, on_nal_collect, &got);

    uint8_t stream[] = {
        0x00, 0x00, 0x01, 0x61,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,   /* zeros, no 01 after */
        0x00, 0x00, 0x02, 0x00, 0x00, 0x03,
        0x00, 0x00, 0x01, 0x62, 0x77,
        0x00, 0x00, 0x01, 0xAA,
    };
    streambuf_feed(&sb, stream, sizeof stream);
    /* Two complete NALs (the zero run holds no code), the third is held. */
    CHECK(got.n == 2, "zero-run: emitted %d, want 2", got.n);
    nalset_free(&got);
}

int main(void) {
    test_differential();
    test_split_codes();
    test_overflow();
    test_no_false_codes();
    if (failures) {
        printf("\n%d streambuf check(s) FAILED\n", failures);
        return 1;
    }
    printf("streambuf: all checks passed\n");
    return 0;
}
