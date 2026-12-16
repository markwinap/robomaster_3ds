/*
 * mvdvideo — MVD H.264 decode for the station app.
 *
 * Factored from tests/mvd_h264/source/main.c's proven path (runs 6-9):
 *
 *   - linear nalbuf (1 MB) + outbuf (BGR565, pixel-budget sized); the config
 *     lives in linearAlloc'd memory because SetConfig passes it as a static
 *     buffer and MVD reads it out of RAM -- which is why flush_config()
 *     exists (four runs of 0xD9617109 were MVD validating stale cache).
 *   - the run-9 winner config shape, harness variant "ours+bigout":
 *     in == out == stream geometry, physaddr_outdata0 = outbuf, flag_x104 = 1,
 *     output overrides = in dims.  MVD's acceptance rule is out <= in per
 *     dimension AND out0 != 0 (runs 7/8); this shape satisfies both by
 *     construction, so there is no variant table here -- just the one config,
 *     sent at init and re-sent at the first frame-ready NAL if refused
 *     (the two probe points the devkitPro example implies).
 *   - NO duplicate 0x00180000 after mvdstdInit(): mvdstdInit already sends
 *     it in order, and the second copy is what made SetConfig fail (0x7109).
 *   - the pixel-budget gate before any MVD call: the frame store is fixed at
 *     init at pristine 720x576 (622,080 B/frame); a stream over 414,720
 *     px/frame has no slot, the first P slice fills through NULL and faults
 *     the service (run 9, dump-proven).  The console cannot recover from a
 *     service fault, so this gate is the difference between a black screen
 *     and a dead 3DS.
 *   - NAL feeding: 3-byte prefix included, BUSY retry <=16, tail re-feed on
 *     INCOMPLETEPROCESSING with progress (<=64 loops), NO split (run 7 died
 *     on truncated slices), 0-consumed NALs skipped, ProcessNALUnit flag 0
 *     (non-zero skips type-1 slices = every P slice on this robot).
 *   - frame-store overrun guard: when no config was ever accepted, MVD's live
 *     config is its 720x576 default (1620 MB) and feeding a bigger stream
 *     overruns the store inside the service (run 4).  Skip and say why.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <3ds.h>
#include <3ds/services/mvd.h>
#include <3ds/services/gspgpu.h>
#include <3ds/svc.h>

#include "mvdvideo.h"
#include "h264sps.h"

#define NAL_BUF_MAX 0x100000	/* same cap the harness and the devkitPro example use */
#define WB_FACTOR   200		/* % of MVD's own CalculateWorkBufSize answer */

static u8  *nalbuf;		/* linear: MVD input staging */
static u8  *outbuf;		/* linear: where MVD DMAs its BGR565 */
static MVDSTD_Config *cfg;	/* linear: the winner config */

static mvdvideo_state_t state = MV_VID_OFF;
static char err[96];

static u32 stream_w, stream_h;	/* from the first SPS that passed the gate */
static int cfg_ok;		/* SetConfig accepted at least once */
static int inited;		/* mvdstdInit succeeded */
static volatile int fresh;	/* a frame was rendered, not yet blitted */

/* Counters, for the status line. */
static unsigned n_nals, n_frames, n_refused, n_render_err, n_skip_overrun,
	n_oversize, n_geom_change, tail_loops_max;

static void set_err(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(err, sizeof err, fmt, ap);
	va_end(ap);
	state = MV_VID_FAILED;
}

/* Push the config out to physical memory before MVD reads it.  SetConfig
 * passes the struct as an address, so ordinary stores leave it in the D-cache
 * and MVD validates stale bytes -- four runs of 0xD9617109 were exactly this. */
static void flush_config(const void *c)
{
	GSPGPU_FlushDataCache(c, (sizeof(MVDSTD_Config) + 63) & ~63);
}

static u32 calc_size_level(int level_idx, u32 w, u32 h)
{
	MVDSTD_CalculateWorkBufSizeConfig calc;
	u32 out = 0;

	memset(&calc, 0, sizeof calc);
	calc.level.enable = 1;
	calc.level.flag = MVD_CALC_WITH_LEVEL_FLAG_ENABLE_CALC |
	                  MVD_CALC_WITH_LEVEL_FLAG_ENABLE_EXTRA_OP;
	calc.level.level = (u8)level_idx;
	calc.width = w;
	calc.height = h;
	if (R_FAILED(mvdstdCalculateBufferSize(&calc, &out))) return 0;
	return out;
}

static u32 calc_size_refs(int refs, u32 w, u32 h)
{
	MVDSTD_CalculateWorkBufSizeConfig calc;
	u32 out = 0;

	memset(&calc, 0, sizeof calc);
	calc.ref_frames_a.enable = 1;
	calc.ref_frames_a.ref_frames = (u8)refs;
	calc.width = w;
	calc.height = h;
	if (R_FAILED(mvdstdCalculateBufferSize(&calc, &out))) return 0;
	return out;
}

/* Size the work buffer with MVD's own procedure and initialise.  Never
 * MVD_DEFAULT_WORKBUF_SIZE (that is the browser's 854x480 number).  Halve on
 * refusal down to 2 MB, as the harness does. */
static int init_mvd(const H264Sps *sps)
{
	int lvl = h264_level_to_mvd(sps->level);
	u32 want = calc_size_level(lvl < 0 ? MVD_H264_LEVEL_4_1 : lvl,
	                           sps->width, sps->height);
	u32 byrefs = calc_size_refs(sps->refs ? sps->refs : 1,
	                            sps->width, sps->height);

	if (!want) want = MVD_DEFAULT_WORKBUF_SIZE;
	if (byrefs > want) want = byrefs;
	want = (u32)(((u64)want * WB_FACTOR) / 100u);

	for (;;) {
		Result r = mvdstdInit(MVDMODE_VIDEOPROCESSING, MVD_INPUT_H264,
		                      MVD_OUTPUT_BGR565, want, NULL);
		if (R_SUCCEEDED(r)) {
			inited = 1;
			return 0;
		}
		if (want < 0x200000) {
			set_err("mvdstdInit refused even at 2 MB (0x%08x)",
				(unsigned)r);
			return -1;
		}
		want /= 2;
	}
}

/* Build the winner config and send it.  in == out == stream geometry, out0 =
 * outbuf, output-position block on with overrides = in dims (the run-9
 * winning shape).  Returns 1 when MVD accepted it. */
static int set_winner_config(void)
{
	mvdstdGenerateDefaultConfig(cfg, stream_w, stream_h, stream_w, stream_h,
	                            NULL, (u32 *)outbuf, NULL);
	cfg->flag_x104 = 1;
	cfg->output_x_pos = 0;
	cfg->output_y_pos = 0;
	cfg->output_width_override = stream_w;
	cfg->output_height_override = stream_h;
	cfg->physaddr_outdata0 = osConvertVirtToPhys(outbuf);
	flush_config(cfg);
	return MVDSTD_SetConfig(cfg) == MVD_STATUS_OK;
}

/* One ProcessNALUnit call, with the documented BUSY retry. */
static Result feed(u32 pos, u32 size, MVDSTD_ProcessNALUnitOut *out)
{
	Result r;
	int tries = 0;

	do
		r = mvdstdProcessVideoFrame(nalbuf + pos, size, 0, out);
	while (r == MVD_STATUS_BUSY && ++tries < 16);
	return r;
}

/* The first SPS: gate on the pixel budget, then init + config.  Returns 0 when
 * the stream is decodeable (and MVD is live), -1 otherwise. */
static int start_stream(const H264Sps *sps)
{
	if ((u64)sps->width * sps->height > (u64)MVDVIDEO_PIXEL_BUDGET) {
		state = MV_VID_UNSUPPORTED;
		n_oversize++;
		snprintf(err, sizeof err,
			 "%ux%u = %llu px > %u px budget: MVD frame store is 720x576",
			 sps->width, sps->height,
			 (u64)sps->width * sps->height,
			 (unsigned)MVDVIDEO_PIXEL_BUDGET);
		return -1;
	}
	stream_w = sps->width;
	stream_h = sps->height;
	if (init_mvd(sps) != 0)
		return -1;
	cfg_ok = set_winner_config();
	state = MV_VID_LIVE;
	return 0;
}

void mvdvideo_feed(const uint8_t *nal, size_t len)
{
	MVDSTD_ProcessNALUnitOut out;
	u32 consumed, streams_mb, live_mb;
	int type = (len >= 5) ? (nal[3] & 0x1f) : -1;
	int loops = 0;
	Result r;

	n_nals++;

	if (state == MV_VID_OFF || state == MV_VID_FAILED) {
		/* Only an SPS can start the stream; anything else is dropped. */
		if (type != 7 || len < 6)
			return;
		H264Sps sps;

		if (h264_sps_parse(nal + 4, len - 4, &sps) != 0)
			return;
		if (state == MV_VID_LIVE) {
			/* Already decoding: the store geometry is fixed, so a
			 * different geometry mid-stream cannot be fed. */
			if ((u32)sps.width != stream_w || (u32)sps.height != stream_h)
				n_geom_change++;
			return;
		}
		if (start_stream(&sps) != 0)
			return;
		/* fall through: feed the SPS itself like the harness does */
	} else if (state == MV_VID_UNSUPPORTED) {
		return;
	}

	if (len > NAL_BUF_MAX) {	/* refused like the harness refuses, not split */
		n_oversize++;
		return;
	}

	/* Frame-store overrun guard: with no accepted config, MVD's live geometry
	 * is its pristine 720x576 default (1620 MB); a bigger stream overruns the
	 * store inside the service and faults it (run 4). */
	streams_mb = (stream_w / 16u) * (stream_h / 16u);
	live_mb = cfg_ok ? streams_mb : (720u / 16u) * (576u / 16u);
	if (streams_mb > live_mb) {
		n_skip_overrun++;
		return;
	}

	memcpy(nalbuf, nal, len);
	GSPGPU_FlushDataCache(nalbuf, (u32)len);

	r = feed(0, (u32)len, &out);

	/* Tail re-feed, as 3dbrew documents remaining_size: hand the unconsumed
	 * tail back when MVD made progress.  Never split (run 7 died on
	 * truncated slices); 0-consumed NALs are skipped, not forced. */
	consumed = out.remaining_size <= (u32)len ? (u32)len - out.remaining_size : 0;
	if (r == MVD_STATUS_INCOMPLETEPROCESSING && out.remaining_size) {
		while (consumed < (u32)len && ++loops < 64) {
			r = feed(consumed, (u32)len - consumed, &out);
			if (!MVD_CHECKNALUPROC_SUCCESS(r) || !out.remaining_size)
				break;
			if ((u32)len - out.remaining_size <= consumed)
				break;	/* no progress */
			consumed = (u32)len - out.remaining_size;
		}
		if ((unsigned)loops > tail_loops_max) tail_loops_max = (unsigned)loops;
	}

	if (!MVD_CHECKNALUPROC_SUCCESS(r)) {
		n_refused++;
		return;
	}
	if (r == MVD_STATUS_PARAMSET || r == MVD_STATUS_INCOMPLETEPROCESSING)
		return;

	/* A frame is ready -- the second config probe point, where the devkitPro
	 * example sets its config. */
	if (!cfg_ok) {
		flush_config(cfg);
		cfg_ok = MVDSTD_SetConfig(cfg) == MVD_STATUS_OK;
	}
	if (!cfg_ok)
		return;

	/* Render only with the live config, gated like the harness: the output
	 * must fit the output buffer and point at it -- ControlFrameRendering
	 * DMAs with no length check. */
	{
		u64 ob = (u64)cfg->outwidth * cfg->outheight * 2u;

		if (ob > (u64)MVDVIDEO_OUT_BYTES ||
		    cfg->physaddr_outdata0 != osConvertVirtToPhys(outbuf))
			return;
	}
	if (mvdstdRenderVideoFrame(cfg, true) != MVD_STATUS_OK) {
		n_render_err++;
		return;
	}
	n_frames++;
	fresh = 1;
}

int mvdvideo_init(void)
{
	bool new3ds = false;

	if (R_FAILED(APT_CheckNew3DS(&new3ds)))
		new3ds = true;	/* let mvdstdInit report it, as the harness does */
	if (!new3ds) {
		snprintf(err, sizeof err, "Old 3DS: no MVD hardware decoder");
		return -1;
	}
	nalbuf = linearMemAlign(NAL_BUF_MAX, 0x40);
	outbuf = linearMemAlign(MVDVIDEO_OUT_BYTES, 0x40);
	cfg = linearAlloc(sizeof(MVDSTD_Config));
	if (!nalbuf || !outbuf || !cfg) {
		if (nalbuf) { linearFree(nalbuf); nalbuf = NULL; }
		if (outbuf) { linearFree(outbuf); outbuf = NULL; }
		if (cfg) { linearFree(cfg); cfg = NULL; }
		snprintf(err, sizeof err, "linear alloc failed (%u B nal + %u B out)",
			 (unsigned)NAL_BUF_MAX, (unsigned)MVDVIDEO_OUT_BYTES);
		return -1;
	}
	state = MV_VID_OFF;
	err[0] = '\0';
	return 0;
}

void mvdvideo_exit(void)
{
	if (inited) {
		mvdstdExit();
		inited = 0;
	}
	if (nalbuf) { linearFree(nalbuf); nalbuf = NULL; }
	if (outbuf) { linearFree(outbuf); outbuf = NULL; }
	if (cfg) { linearFree(cfg); cfg = NULL; }
	state = MV_VID_OFF;
	cfg_ok = 0;
	stream_w = stream_h = 0;
}

int mvdvideo_take_fresh(void)
{
	if (!fresh)
		return 0;
	fresh = 0;
	return 1;
}

void mvdvideo_blit_top(void)
{
	u16 fbw = 0, fbh = 0;
	u8 *fb;
	u32 nfb, n;

	if (!outbuf || !fresh)
		return;
	/* MVD wrote through DMA, so the CPU cache is stale.  No
	 * GSPGPU_InvDataCache in this libctru, hence the raw svc; the buffer is
	 * 64-byte aligned and the length is rounded up.  If the svc fails the
	 * copy still happens -- a wrong picture is worth less than a hung app. */
	svcInvalidateProcessDataCache(0, (u32)outbuf,
	                              (MVDVIDEO_OUT_BYTES + 63) & ~63);
	fb = gfxGetFramebuffer(GFX_TOP, GFX_LEFT, &fbw, &fbh);
	if (!fb)
		return;
	nfb = (u32)fbw * fbh * 3u;	/* the top panel is BGR8; MVD writes BGR565,
					 * a cosmetic mismatch until run 6's picture is seen */
	n = MVDVIDEO_OUT_BYTES < nfb ? MVDVIDEO_OUT_BYTES : nfb;
	memcpy(fb, outbuf, n);
}

mvdvideo_state_t mvdvideo_state(void)
{
	return state;
}

const char *mvdvideo_err(void)
{
	return err;
}

void mvdvideo_status(char *buf, size_t cap)
{
	switch (state) {
	case MV_VID_OFF:
		snprintf(buf, cap, "video: waiting for SPS");
		break;
	case MV_VID_LIVE:
		snprintf(buf, cap,
			 "video: %ux%u %s %u/%u fr nals=%u cfg=%s",
			 (unsigned)stream_w, (unsigned)stream_h,
			 cfg_ok ? "cfg-ok" : "cfg-refused",
			 n_frames, n_frames + n_render_err, n_nals,
			 cfg_ok ? "ok" : "retrying");
		break;
	case MV_VID_UNSUPPORTED:
		snprintf(buf, cap, "video: unsupported - %s", err);
		break;
	case MV_VID_FAILED:
	default:
		snprintf(buf, cap, "video: failed - %s", err);
		break;
	}
	if (n_skip_overrun) {
		size_t n = strlen(buf);

		snprintf(buf + n, cap - n, " skip%u", n_skip_overrun);
	}
	if (n_oversize && state != MV_VID_UNSUPPORTED) {
		size_t n = strlen(buf);

		snprintf(buf + n, cap - n, " big%u", n_oversize);
	}
}