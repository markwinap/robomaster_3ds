/*
 * Host tests for the H.264 SPS reader used by tests/mvd_h264.
 *
 * The console has to know a stream's size, level and reference count before
 * MVD can be initialised, so a wrong parse is not a cosmetic bug -- it sizes
 * the work buffer wrong and the decoder fails in a way that looks like
 * "MVD rejected the stream".  Two independent pins:
 *
 *   golden_sps.h  public conformance records, expected values from
 *                 dji_robomaster_re/tools/sw_v2_client.py (its --sps-golden).
 *                 Two of them are High profile, which is the case that must
 *                 read chroma_format_idc, the bit depths and the scaling
 *                 matrices -- and must not read them for Main.
 *   fixtures/     the streams make_fixtures.sh builds.  Their shape is the
 *                 MVD test's whole premise, so it is asserted here rather than
 *                 trusted: an x264 option that silently drops CABAC turns the
 *                 profile into Baseline, and that already happened once.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "golden_sps.h"
#include "mvd_h264/source/h264sps.h"

static int fails;
static int skipped;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
            fails++;                                                       \
        }                                                                  \
    } while (0)

/* ------------------------------------------------------------------ golden */

static int hexval(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void test_golden(void)
{
    for (unsigned i = 0; i < GOLDEN_SPS_COUNT; i++) {
        const GoldenSps *g = &GOLDEN_SPS[i];
        size_t n = strlen(g->rbsp_hex) / 2;
        uint8_t *rbsp = malloc(n);
        H264Sps s;

        for (size_t k = 0; k < n; k++) {
            int hi = hexval(g->rbsp_hex[2 * k]), lo = hexval(g->rbsp_hex[2 * k + 1]);
            CHECK(hi >= 0 && lo >= 0);
            rbsp[k] = (uint8_t)((hi << 4) | lo);
        }
        CHECK(h264_sps_parse(rbsp, n, &s) == 0);
        if (s.width != g->width || s.height != g->height || s.mbs != g->mbs ||
            s.profile != g->profile_idc || s.level != g->level_idc ||
            s.refs != g->max_num_ref_frames) {
            printf("FAIL %s: got %dx%d (%d MB) %s@%d refs=%d, want %dx%d "
                   "(%d MB) idc %d@%d refs=%d\n", g->name, s.width, s.height,
                   s.mbs, h264_profile_name(s.profile), s.level, s.refs,
                   g->width, g->height, g->mbs, g->profile_idc, g->level_idc,
                   g->max_num_ref_frames);
            fails++;
        } else {
            printf("ok   %s: %dx%d (%d MB), %s@%d, refs=%d\n", g->name,
                   s.width, s.height, s.mbs, h264_profile_name(s.profile),
                   s.level, s.refs);
        }
        free(rbsp);
    }
}

/* ------------------------------------------------------------- level table */

static void test_level_map(void)
{
    /* MVD's numbering is Table A-1's row order with 1.0b inserted at 0x01, so
     * it is *not* the array index of the idc list: 3.1 is 0x09, 4.1 is 0x0C,
     * 5.2 is 0x10.  Pinned against libctru's MVD_H264_LEVEL_* values, because
     * a level that is one row low sizes the work buffer short and the decoder
     * then fails in a way that looks like a rejected stream.  idc 12 is 1.3
     * and there is no idc 13; idc 9 covers both 1.0b and 1.1, and the mapping
     * picks 1.1 (0x02) as the larger of the two. */
    CHECK(h264_level_to_mvd(10) == 0x00);		/* 1.0 */
    CHECK(h264_level_to_mvd( 9) == 0x02);		/* 1.1 (idc 9 = 1b or 1.1) */
    CHECK(h264_level_to_mvd(11) == 0x03);		/* 1.2 */
    CHECK(h264_level_to_mvd(12) == 0x04);		/* 1.3 */
    CHECK(h264_level_to_mvd(13) == -1);			/* no such level_idc */
    CHECK(h264_level_to_mvd(20) == 0x05);		/* 2.0 */
    CHECK(h264_level_to_mvd(21) == 0x06);		/* 2.1 */
    CHECK(h264_level_to_mvd(22) == 0x07);		/* 2.2 */
    CHECK(h264_level_to_mvd(30) == 0x08);		/* 3.0 */
    CHECK(h264_level_to_mvd(31) == 0x09);		/* 3.1 -- what A..D size to */
    CHECK(h264_level_to_mvd(32) == 0x0A);		/* 3.2 */
    CHECK(h264_level_to_mvd(40) == 0x0B);		/* 4.0 */
    CHECK(h264_level_to_mvd(41) == 0x0C);		/* 4.1 -- the S1's SPS */
    CHECK(h264_level_to_mvd(42) == 0x0D);		/* 4.2 */
    CHECK(h264_level_to_mvd(50) == 0x0E);		/* 5.0 */
    CHECK(h264_level_to_mvd(51) == 0x0F);		/* 5.1 */
    CHECK(h264_level_to_mvd(52) == 0x10);		/* 5.2 */
    CHECK(h264_level_to_mvd(60) == -1);
}

/* ------------------------------------------------------------- start codes */

static void test_find_sc(void)
{
    static const uint8_t buf[] = {
        0, 0, 0, 1, 0x67, 0x11, 0x22, 0, 0, 1, 0x68, 0x00, 0, 0, 0, 0, 1, 0x41,
    };
    int len;

    CHECK(h264_find_sc(buf, sizeof buf, 0, &len) == 0 && len == 4);
    CHECK(h264_find_sc(buf, sizeof buf, 4, &len) == 7 && len == 3);
    CHECK(h264_find_sc(buf, sizeof buf, 8, &len) == 13 && len == 4);
    CHECK(h264_find_sc(buf, sizeof buf, 17, &len) == sizeof buf);
}

/* --------------------------------------------------------------- fixtures */

struct fixture {
    const char *path;
    int width, height, mbs, profile, level, refs, fn_bits;
};

/* What make_fixtures.sh intends to produce.  All but G and L are 720p Main; the
 * slice count, the IDR policy, the level, the reference count and the bitrate
 * vary.  G and L are the controls: 320x240 and 864x480, the latter being the
 * size the New 3DS browser feeds MVD, so a failure at 720p means something only
 * if both of these decode.  H..M are deliberately at 600 kbit/s so that every
 * NAL stays under 64 KB -- A is the only fixture whose IDRs exceed it, which is
 * what makes the next console run a bisect rather than another crash. */
static const struct fixture FIXTURES[] = {
    { "mvd_h264/fixtures/A_s1_idr.264",       1280, 720, 3600, 77, 31, 5, 4 },
    { "mvd_h264/fixtures/B_s3_idr.264",       1280, 720, 3600, 77, 31, 5, 4 },
    { "mvd_h264/fixtures/C_s1_noidr.264",     1280, 720, 3600, 77, 31, 1, 7 },
    { "mvd_h264/fixtures/D_s3_noidr.264",     1280, 720, 3600, 77, 31, 1, 7 },
    { "mvd_h264/fixtures/E_s3_noidr_l41.264", 1280, 720, 3600, 77, 41, 1, 7 },
    { "mvd_h264/fixtures/F_join_mid.264",     1280, 720, 3600, 77, 41, 1, 7 },
    { "mvd_h264/fixtures/G_small.264",         320, 240,  300, 77, 30, 5, 4 },
    { "mvd_h264/fixtures/H_s1_idr_ref1.264",  1280, 720, 3600, 77, 31, 1, 4 },
    { "mvd_h264/fixtures/I_s1_idr_ref2.264",  1280, 720, 3600, 77, 31, 2, 4 },
    { "mvd_h264/fixtures/J_s1_idr_ref3.264",  1280, 720, 3600, 77, 31, 3, 4 },
    { "mvd_h264/fixtures/K_s1_idr_ref4.264",  1280, 720, 3600, 77, 31, 4, 4 },
    { "mvd_h264/fixtures/L_864x480_ref5.264",  864, 480, 1620, 77, 32, 5, 4 },
    { "mvd_h264/fixtures/M_s1_idr_lowbr.264", 1280, 720, 3600, 77, 31, 5, 4 },
};

static void test_fixtures(void)
{
    for (unsigned i = 0; i < sizeof FIXTURES / sizeof FIXTURES[0]; i++) {
        const struct fixture *f = &FIXTURES[i];
        FILE *fp = fopen(f->path, "rb");
        H264Sps s;
        long size;
        uint8_t *data;

        if (!fp) {
            printf("skip %s (run mvd_h264/make_fixtures.sh first)\n", f->path);
            skipped++;
            continue;
        }
        fseek(fp, 0, SEEK_END);
        size = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        data = malloc((size_t)size);
        CHECK(data && fread(data, 1, (size_t)size, fp) == (size_t)size);
        fclose(fp);

        CHECK(h264_first_sps(data, (size_t)size, &s) == 0);
        if (s.width != f->width || s.height != f->height || s.mbs != f->mbs ||
            s.profile != f->profile || s.level != f->level ||
            s.refs != f->refs || s.fn_bits != f->fn_bits) {
            printf("FAIL %s: got %dx%d (%d MB) %s@%d refs=%d frame_num=%d bits\n",
                   f->path, s.width, s.height, s.mbs,
                   h264_profile_name(s.profile), s.level, s.refs, s.fn_bits);
            printf("     want %dx%d (%d MB) idc %d@%d refs=%d frame_num=%d bits\n",
                   f->width, f->height, f->mbs, f->profile, f->level, f->refs,
                   f->fn_bits);
            fails++;
        } else {
            printf("ok   %s: %dx%d (%d MB), %s@%d, refs=%d, frame_num=%d bits\n",
                   f->path, s.width, s.height, s.mbs,
                   h264_profile_name(s.profile), s.level, s.refs, s.fn_bits);
        }
        free(data);
    }
}

int main(void)
{
    test_golden();
    test_level_map();
    test_find_sc();
    test_fixtures();

    printf("h264sps: %d failure(s)", fails);
    if (skipped) printf(", %d fixture(s) skipped", skipped);
    printf("\n");
    return fails ? 1 : 0;
}
