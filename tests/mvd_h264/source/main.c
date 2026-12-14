/* MVD H.264 acceptance test: can the New 3DS hardware decoder take the S1's
 * stream shape?
 *
 * Two questions are open in NOTES/14 §1.4.6 and neither can be answered from a
 * PC.  MVD's own table says "Baseline/Main/High/High10, Yes through Level 3.2",
 * and the S1 stream is *substantively* 3.1 (3600 MB/frame, 90000 MB/s at
 * 25 fps) even though its SPS declares 4.1 (§1.4.6).  What is not documented
 * is (a) whether MVD accepts **multiple slices per picture** -- the S1 sends
 * three, at first_mb_in_slice 0/1200/2400 -- and (b) whether it can start with
 * **no IDR**, which the S1 never sends (§1.4.2).  This program settles both on
 * hardware, against the fixtures make_fixtures.sh builds, so it runs before the
 * robot is reachable and again against a live capture afterwards.
 *
 * The per-fixture output is the whole point: the SPS that was found, the work
 * buffer MVD's own CalculateWorkBufSize asks for, the Result of mvdstdInit, and
 * a histogram of the per-NAL status codes.  A decoder that silently produces
 * nothing looks exactly like one that errors, so both are reported.
 *
 * Run from the Homebrew Menu under Luma3DS.  Luma's homebrew loader patches the
 * 3dsx ExHeader to add "mvd:STD", the mvd module dependency and kernel release
 * 8.0 on New 3DS with FIRM >= 9.6 -- that is why this test needs no CIA and no
 * makerom.  On Old 3DS there is no MVD at all, and the program says so instead
 * of crashing.
 */

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <3ds.h>

#include "h264sps.h"

/* Run order is deliberate: a fault inside the mvd service kills the app and
 * everything after it is lost, so the cheap, safe fixtures come first, then the
 * two that decide the design (multi-slice, no IDR), then the frame-store sweep,
 * and A last because it is the one known crasher -- its IDRs are 72-88 KB, the
 * only NALs in the whole matrix above 64 KB, which is the size both on-console
 * runs stopped consuming at. */
static const char *FIXTURES[] = {
	"sdmc:/mvd/G_small.264",	/* 320x240, 1 slice, IDR, refs 5: the control.
					   If this one fails, the call sequence is
					   wrong and no 720p result means anything. */
	"sdmc:/mvd/L_864x480_ref5.264",	/* 864x480, 1 slice, IDR, refs 5: MVD's own
					   known-good size.  The New 3DS browser
					   decodes 854x480, which is what
					   MVD_DEFAULT_WORKBUF_SIZE (9438920 B) is
					   sized for.  If this fails, the harness
					   is wrong and no 720p result means
					   anything. */
	"sdmc:/mvd/M_s1_idr_lowbr.264",	/* 720p, 1 slice, IDR, refs 5 at 600 kbit/s:
					   A with every NAL under 64 KB -- the control for
					   A's oversized NALs.  Run 7 answered the cap
					   question: the whole 72 KB NAL is refused
					   exactly like a small one, and splitting it
					   faults MVD, so M and A should behave alike. */
	"sdmc:/mvd/B_s3_idr.264",	/* 3 slices, IDR, refs 5, Main@3.1: the
					   multi-slice question, and its NALs are all
					   under 27 KB, so a cap cannot excuse it. */
	"sdmc:/mvd/C_s1_noidr.264",	/* 1 slice,  no IDR                       */
	"sdmc:/mvd/D_s3_noidr.264",	/* 3 slices, no IDR                       */
	"sdmc:/mvd/E_s3_noidr_l41.264",	/* 3 slices, no IDR, @4.1, SPS+PPS/45 */
	"sdmc:/mvd/F_join_mid.264",	/* starts on a P slice, refs missing    */
	"sdmc:/mvd/H_s1_idr_ref1.264",	/* 720p ref sweep: two frame buffers. */
	"sdmc:/mvd/I_s1_idr_ref2.264",	/* 720p ref sweep: three frame buffers. */
	"sdmc:/mvd/J_s1_idr_ref3.264",	/* 720p ref sweep: four frame buffers. */
	"sdmc:/mvd/K_s1_idr_ref4.264",	/* 720p ref sweep: five frame buffers. */
	"sdmc:/mvd/A_s1_idr.264",	/* 1 slice, IDR, refs 5, @3.1, 1500 kbit/s:
					   two NALs over 64 KB.  Run 7 crashed here: the
					   harness's 64 KB split retry fed MVD a
					   truncated slice and faulted it.  The split
					   is gone; A now runs to completion. */
};
#define NFIXTURES ((int)(sizeof FIXTURES / sizeof FIXTURES[0]))

#define NAL_BUF_MAX 0x100000	/* same cap the devkitPro example uses */
#define FILE_MAX    0x800000
/* Top framebuffer geometry as MVD has to write it: the panel is 400x240, but
 * the framebuffer is stored rotated, 240 wide by 400 tall. */
#define OUT_W       240
#define OUT_H       400

/* The SPS reader lives in h264sps.c: the same code, but ctru-free so the host
 * tests in ../ can run it against the fixtures and against what
 * dji_robomaster_re/tools/sw_v2_client.py reports for the same bytes. */

/* ------------------------------------------------------------------- plumbing */

/* Everything the test learns goes to the bottom screen *and* to
 * sdmc:/mvd/log.txt.  Twelve fixtures produce far more than 30 lines, the
 * results scroll off, and the whole point of running this is to report the
 * numbers afterwards -- so they are kept. */
static FILE *logfp;

static void say(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	if (logfp) {
		va_start(ap, fmt);
		vfprintf(logfp, fmt, ap);
		va_end(ap);
		fflush(logfp);
	}
}

static u8 *nalbuf;				/* linear, MVD input staging */
static u8 *outbuf;				/* linear, where MVD writes its RGB */
static MVDSTD_Config *cfgslots;			/* linear: MVD's own config plus
						   the probe variants */
/* The output buffer has to hold the in==out BGR565 output MVD's rule forces
 * for the largest stream this harness meets: 1280x720 (fixtures A..F, H..M),
 * 1843200 B.  The old 240x400-sized 192000 B buffer fit only G_small's
 * 320x240 output, so every 720p fixture skipped its renders.  Linear had
 * ~31 MB free with the small buffer (run 6's log), so this costs 1.65 MB
 * and leaves the design fixtures renderable; the blit to the top framebuffer
 * is clamped to the framebuffer's own size, which is far smaller. */
#define OUT_BYTES	(1280 * 720 * 2)

/* Three optional one-line files make the crash-localising runs possible without
 * rebuilding:
 *
 *   sdmc:/mvd/only.txt      a fixture letter (G,L,M,H..K,A..F).  Only that
 *                           fixture runs.  A crash kills the whole app -- the
 *                           faulting process is the mvd service, so there is no
 *                           recovering from it in-process -- so being able to
 *                           re-run one fixture alone is how a crash is bisected.
 *   sdmc:/mvd/wbfactor.txt  percent of MVD's own CalculateWorkBufSize answer to
 *                           actually allocate, 25..800, default 200.  The first
 *                           on-console run died inside mvd with a NULL frame
 *                           pointer (see the sizing note in run_fixture()); the
 *                           factor is the knob that tests whether the answer was
 *                           simply too small.  The second run showed it was not
 *                           (200% still faulted), so this knob is now a control
 *                           rather than the leading hypothesis.
 *   sdmc:/mvd/cmd18.txt     0 or 1, default 1: whether to send a *second* copy of
 *                           MVD command 0x00180000 after mvdstdInit(), which
 *                           already sends it in order.  See mvd_cmd180000().
 */
static char only;
static int wbfactor = 200;
static int cmd18 = 1;

/* First decimal number in the file, or -1 if the file is absent or has none. */
static int read_num(const char *path)
{
	FILE *f = fopen(path, "rb");
	int c, v = 0, got = 0;

	if (!f) return -1;
	while ((c = fgetc(f)) != EOF) {
		if (isdigit(c)) { v = v * 10 + (c - '0'); got = 1; }
		else if (got) break;
	}
	fclose(f);
	return got ? v : -1;
}

static void load_switches(void)
{
	FILE *f = fopen("sdmc:/mvd/only.txt", "rb");
	int c, v;

	if (f) {
		while ((c = fgetc(f)) != EOF)
			if (!isspace(c)) { only = (char)c; break; }
		fclose(f);
	}
	v = read_num("sdmc:/mvd/wbfactor.txt");
	if (v >= 25 && v <= 800) wbfactor = v;
	v = read_num("sdmc:/mvd/cmd18.txt");
	if (v == 0) cmd18 = 0;
}

/* MVD command 0x00180000: header word only, no parameters.
 *
 * 3dbrew's MVD_Services command table lists it as "Unknown. Used during
 * initialization regardless of the operation mode", and that page's H.264 init
 * procedure is: CalculateWorkBufSize, Initialize, then 0x00050100, 0x00180000
 * and 0x001B0040.  libctru's mvdstdInit() sends all of them, 0x00180000
 * included: in video mode the order is Initialize (0x00010082), 0x00050100,
 * 0x00180000, 0x001B0040.  An earlier pass here said libctru omits 0x00180000,
 * on a literal-pool scan for command headers -- but that scan misses it, because
 * mvdstdInit() materialises the header as a decimal immediate (mov r3, #1572864
 * = 0x00180000, at +0x150, stored as the command word and sent) rather than as a
 * pool word.  Reading the function instruction by instruction is also how
 * mvdstdProcessVideoFrame = 0x00080142, mvdstdRenderVideoFrame = 0x00090042
 * (ControlFrameRendering) and libctru's 0..0x11 NAL sequence number were
 * confirmed.
 *
 * So the harness's post-init send is a *second* copy of a command mvdstdInit()
 * already sent in order, and cmd18.txt=0 drops it.  What 0x00180000 does is
 * undocumented -- 3dbrew: "Unknown. Used during initialization regardless of the
 * operation mode" -- so its Result is logged either way.  The open question the
 * duplicate raises is whether sending it a second time is what makes SetConfig
 * fail: every config variant has been refused with 0xd9617109 and no frame has
 * come out, and this is the one call the harness makes that libctru's own path
 * does not.  cmd18.txt=0 is the test.
 *
 * mvdstdHandle is a *global* .bss symbol in libctru's mvd.o (nm prints it with
 * an uppercase B), so this goes over the very same session libctru uses and no
 * second mvd:STD handle is opened.
 *
 * The header word is sent exactly as 3dbrew prints it, low bits included.  That
 * looks wrong against the usual svc header layout (bits 0..5 = service id),
 * because these words do not follow it: libctru's own literal pools hold
 * 0x00050100, 0x001B0040, 0x00090042 and 0x00080142, i.e. the same words
 * 3dbrew's table prints, with low halves of 0x0100, 0x0040, 0x0042 and 0x0142.
 * MVD's handler parses cmdbuf[0] itself, so the printed form is the wire form.
 */
extern Handle mvdstdHandle;

static Result mvd_cmd180000(u32 *status)
{
	u32 *cmdbuf = getThreadCommandBuffer();
	Result r;

	cmdbuf[0] = 0x00180000;
	cmdbuf[1] = 0;
	r = svcSendSyncRequest(mvdstdHandle);
	*status = cmdbuf[1];		/* MVD's own status, where libctru reads it */
	return r;
}

/* MVDSTD:GetConfig, header 0x001D0042.  libctru has no wrapper for it, and it
 * turns out to be the missing piece.
 *
 * 3dbrew's page says the command "DMAs 0x11C-bytes from a MVD state structure"
 * into the caller's buffer -- 0x11C being exactly sizeof(MVDSTD_Config).  So the
 * "configuration" is not a request the caller invents: it is MVD's live state
 * structure, which the caller reads, edits, and writes back.  That is what
 * SKATER does, and the MVD_Services page spells it out: "When processing video,
 * SKATER gets the config, updates all of the fields listed below, then uses
 * MVDSTD:SetConfig."  libctru instead builds one from scratch with
 * mvdstdGenerateDefaultConfig(), which memsets all 0x11C bytes and then writes
 * fourteen of the seventy-one words.
 *
 * `out` must be linear memory in the 0x30* region: MVD DMAs into it, and
 * "Linear-memory vaddrs passed to this service should be in the 0x30* region,
 * MVD-sysmodule doesn't support the 0x14* region."
 *
 * The words are sent exactly as 3dbrew prints them, including the
 * (size<<4)|12 static-buffer descriptor -- MVD's handler parses cmdbuf itself.
 */
static Result mvd_getconfig(MVDSTD_Config *out)
{
	u32 *cmdbuf = getThreadCommandBuffer();
	Result r;

	cmdbuf[0] = 0x001D0042;
	cmdbuf[1] = sizeof(MVDSTD_Config);
	cmdbuf[2] = (sizeof(MVDSTD_Config) << 4) | 12;
	cmdbuf[3] = (u32)out;
	r = svcSendSyncRequest(mvdstdHandle);
	if (R_FAILED(r)) return r;
	/* "MVD module DMAs 0x11C-bytes from a MVD state structure to the above
	 * output buffer", so the bytes arrived through the DMA engine and our
	 * cache still holds whatever was in this slot before.  Without this the
	 * log would print stale words and every diff against them would be wrong. */
	svcInvalidateProcessDataCache(0, (u32)out, (sizeof(MVDSTD_Config) + 63) & ~63);
	return cmdbuf[1];
}

/* Which fields MVD's config holds that ours does not.  This is the whole point
 * of the GetConfig call: 0xD9617109 from SetConfig is not documented anywhere,
 * and the only way to find out which of the fifty-seven words we left at zero
 * MVD cares about is to print its own answer next to ours. */
static void log_config(const char *tag, const MVDSTD_Config *c)
{
	const u32 *w = (const u32 *)c;

	say("  config %s:\n", tag);
	for (unsigned i = 0; i < sizeof(MVDSTD_Config) / 4; i += 8) {
		char line[128], *p = line;
		int n;

		n = snprintf(p, sizeof line, "    x%03X:", i * 4);
		p += n;
		for (unsigned j = i; j < i + 8 && j < sizeof(MVDSTD_Config) / 4; j++)
			snprintf(p, sizeof line - (size_t)(p - line), " %08x",
				 (unsigned)w[j]),
				p += 9;
		say("%s\n", line);
	}
	say("    in %ux%u out %ux%u in_type %08x out_type %08x out0 %08x out1 %08x\n",
	    c->inwidth, c->inheight, c->outwidth, c->outheight,
	    (unsigned)c->input_type, (unsigned)c->output_type,
	    c->physaddr_outdata0, c->physaddr_outdata1);
}

static void log_config_diff(const char *taga, const char *tagb,
                            const MVDSTD_Config *a, const MVDSTD_Config *b)
{
	const u32 *x = (const u32 *)a, *y = (const u32 *)b;
	int n = 0;

	say("  %s vs %s, differing words:\n", taga, tagb);
	for (unsigned i = 0; i < sizeof(MVDSTD_Config) / 4; i++)
		if (x[i] != y[i]) {
			say("    x%03X: %s=%10u %s=%10u\n", i * 4, taga, x[i], tagb, y[i]);
			n++;
		}
	say("    (%d word%s differ)\n", n, n == 1 ? "" : "s");
}

/* SetConfig is where this app has been failing, and the failure is not the
 * crash: it is the reason for the crash.
 *
 * Disassembling libctru's mvdstdRenderVideoFrame() shows it sends *two*
 * commands: MVDSTD:SetConfig (0x001E0044) with the config, and only if that
 * returns MVD_STATUS_OK does it send ControlFrameRendering (0x00090042).  So the
 * "RenderVideoFrame -> 0xd9617109" in the run-3 log is a rejected config, not a
 * failed render, and every fixture in every run has been running with MVD's own
 * default configuration -- 720x576 in, 720x576 out, output type 0x00041001, both
 * output physaddrs 0 -- rather than ours.
 *
 * What run 4 settled is that the config *contents* were never the problem.  All
 * fourteen variants were refused with 0xD9617109, including `mvd-own`: MVD's own
 * state, read back with GetConfig and handed straight back to it.  No theory
 * about fields can explain that, and the run-4 log has the answer in plain
 * sight -- the decoder itself was fine (24 NALs came back FRAMEREADY, the IDR's
 * INCOMPLETEPROCESSING with all bytes "unconsumed" is libctru's own
 * MVD_CHECKNALUPROC_SUCCESS case, not a refusal), and only SetConfig failed.
 *
 * SetConfig passes the config as a *static buffer*, i.e. an address, so MVD
 * reads the struct out of RAM.  Nothing in this harness flushed the D-cache for
 * it, so MVD was validating stale memory -- a linear slot that had never been
 * written to physical RAM reads as whatever the DMA left there, which is exactly
 * the shape of "every variant refused, even MVD's own bytes".  libctru does not
 * flush it (MVDSTD_SetConfig is a bare svcSendSyncRequest); the devkitPro
 * example happens to, because it calls GSPGPU_FlushDataCache on its buffers
 * before every command.  Hence flush_config(), and hence the config now lives in
 * linear memory rather than on the stack.
 *
 * The probe table stays for the same reason as before: 0xD9617109 is not 3dbrew's
 * documented "invalid configuration" (0xD961710F), so if any variant is still
 * refused after the flush, its neighbours say which field MVD objected to. */
/* MVD's own state, byte for byte.  If this is accepted and `ours` is not, the
 * difference is in the words libctru zeroes -- log_config_diff names them. */
static void tweak_mvd_own(MVDSTD_Config *c, const MVDSTD_Config *ours,
                          const MVDSTD_Config *mvd)
{
	(void)ours;
	*c = *mvd;
}

/* MVD's own state with only the output buffer filled in.  The pristine default
 * GetConfig returns after a fresh mvdstdInit() is the one refusal in the
 * cmd18.txt=0 run that was *not* an in!=out case: 720x576 in, 720x576 out,
 * refused 0xD961710e.  Two fields there differ from everything else in the
 * table -- physaddr_outdata0 == 0 and output_type == 0x00041001 instead of
 * BGR565's 0x00040002 -- and one run cannot say which one MVD objected to.
 * This fills in only outdata0.  Run 6 settled it: accepted, so the trigger
 * was the missing output buffer (out0 == 0), not the output type.  Probe-only
 * anyway -- its input geometry (720x576) is not the stream's -- and the
 * 720x576 output (829440 B) fits the output buffer since OUT_BYTES grew to
 * 1843200 B. */
static void tweak_mvd_out0(MVDSTD_Config *c, const MVDSTD_Config *ours,
                           const MVDSTD_Config *mvd)
{
	*c = *mvd;
	c->physaddr_outdata0 = ours->physaddr_outdata0;
}

/* MVD's own state with only the sizes and the output buffer moved to ours: the
 * SKATER recipe, as far as it can be reconstructed. */
static void tweak_mvd_dims(MVDSTD_Config *c, const MVDSTD_Config *ours,
                           const MVDSTD_Config *mvd)
{
	*c = *mvd;
	c->inwidth = ours->inwidth;
	c->inheight = ours->inheight;
	c->outwidth = ours->outwidth;
	c->outheight = ours->outheight;
	c->physaddr_outdata0 = ours->physaddr_outdata0;
	c->physaddr_outdata1 = ours->physaddr_outdata1;
}

/* The strongest candidate, and the reason the other variants are here: 3dbrew's
 * "SKATER video processing config" table lists every field a shipping title
 * writes, and it *gets* the config first rather than building one from nothing,
 * so the fields it does not list keep MVD's own values.  The hard-coded words it
 * writes are 0x40 = 1 (cropping on), 0xA8 = 1, 0x104 = 1 (output position on),
 * and 0 at 0x54, 0x68, 0xAC, 0xD8 and 0x118.
 *
 * Note 0x68: SKATER leaves physaddr_outdata1 at 0 for video processing, so a
 * non-zero outdata1 is not a requirement -- ours+out1 reproduces the devkitPro
 * example, which is a different working config, and having both in the table is
 * what separates "one of these is required" from "either is fine". */
static void tweak_mvd_skater(MVDSTD_Config *c, const MVDSTD_Config *ours,
                             const MVDSTD_Config *mvd)
{
	*c = *mvd;
	c->input_type = MVD_INPUT_H264;		/* 0x00, hard-coded by SKATER */
	c->unk_x08 = 0;				/* 0x08, the "H264 range" field */
	c->inwidth = ours->inwidth;		/* 0x0C */
	c->inheight = ours->inheight;		/* 0x10 */
	c->enable_cropping = 1;			/* 0x40, hard-coded 1 */
	c->input_crop_x_pos = 0;			/* 0x44 */
	c->input_crop_y_pos = 0;			/* 0x48 */
	c->input_crop_height = ours->inheight & ~7u;	/* 0x4C */
	c->input_crop_width = ours->inwidth & ~7u;	/* 0x50 */
	c->unk_x54 = 0;				/* 0x54, hard-coded 0 */
	c->output_type = ours->output_type;	/* 0x58 */
	c->outwidth = ours->outwidth;		/* 0x5C */
	c->outheight = ours->outheight;		/* 0x60 */
	c->physaddr_outdata0 = ours->physaddr_outdata0;	/* 0x64 */
	c->physaddr_outdata1 = 0;		/* 0x68, hard-coded 0 */
	((u32 *)c)[0xA8 / 4] = 1;			/* hard-coded 1 */
	((u32 *)c)[0xAC / 4] = 0;			/* hard-coded 0 */
	((u32 *)c)[0xD8 / 4] = 0;			/* hard-coded 0 */
	c->flag_x104 = 1;				/* 0x104, hard-coded 1 */
	c->output_x_pos = 0;
	c->output_y_pos = 0;
	c->output_width_override = ours->outwidth;
	c->output_height_override = ours->outheight;
	c->unk_x118 = 0;
}

/* ours, but with outdata1 pointed at the same buffer as outdata0, which is what
 * the devkitPro example passes and what libctru's own generator drops for an
 * output type that is not 0x00020001. */
static void tweak_ours_out1(MVDSTD_Config *c, const MVDSTD_Config *ours,
                            const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->physaddr_outdata1 = ours->physaddr_outdata0;
}

/* ours with the crop block switched on.  SKATER writes 0x1 here for video
 * processing; the documented limits are x/y low 4 bits clear, height >=16 and
 * low 3 bits clear, width >=48 and low 3 bits clear, all of which a full-frame
 * crop at these sizes satisfies. */
static void tweak_ours_crop(MVDSTD_Config *c, const MVDSTD_Config *ours,
                            const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->enable_cropping = 1;
	c->input_crop_x_pos = 0;
	c->input_crop_y_pos = 0;
	c->input_crop_height = ours->inheight & ~7u;
	c->input_crop_width = ours->inwidth & ~7u;
}

/* ours with the output-position block switched on, which is the other 0x1
 * SKATER writes.  The overrides must clear the low 2 bits: 240 and 400 do. */
static void tweak_ours_ovr(MVDSTD_Config *c, const MVDSTD_Config *ours,
                           const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->flag_x104 = 1;
	c->output_x_pos = 0;
	c->output_y_pos = 0;
	c->output_width_override = ours->outwidth;
	c->output_height_override = ours->outheight;
}

/* everything above at once: the closest reachable match to the field list
 * 3dbrew prints for SKATER's video-processing config. */
static void tweak_ours_all(MVDSTD_Config *c, const MVDSTD_Config *ours,
                           const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->enable_cropping = 1;
	c->input_crop_height = ours->inheight & ~7u;
	c->input_crop_width = ours->inwidth & ~7u;
	c->flag_x104 = 1;
	c->output_width_override = ours->outwidth;
	c->output_height_override = ours->outheight;
}

/* word 0xA8.  SKATER hard-codes 0x1 there for video processing while 3dbrew's
 * field table calls the same word "Unknown, doesn't seem to have a visible
 * affect on the output" -- a statement about how the picture looks, not about
 * whether SetConfig accepts it, so the two are not in conflict the way this
 * first read suggested.  It is still one of the three words a working title
 * hard-codes to 1 and libctru leaves at 0 (the others are 0x40 and 0x104, both
 * covered by the crop and override variants), so it gets its own entry to find
 * out whether acceptance depends on it. */
static void tweak_ours_a8(MVDSTD_Config *c, const MVDSTD_Config *ours,
                          const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	((u32 *)c)[0xA8 / 4] = 1;
}

/* the same word plus the two flags SKATER is known to switch on and the crop
 * block it fills in -- the closest reachable copy of the config 3dbrew prints
 * for SKATER's video processing. */
static void tweak_ours_skater(MVDSTD_Config *c, const MVDSTD_Config *ours,
                              const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	((u32 *)c)[0xA8 / 4] = 1;
	c->enable_cropping = 1;
	c->input_crop_height = ours->inheight & ~7u;
	c->input_crop_width = ours->inwidth & ~7u;
	c->flag_x104 = 1;
	c->output_width_override = ours->outwidth;
	c->output_height_override = ours->outheight;
}

/* word 0x08, SKATER's "H264 range".  Documented as <=1 and only affecting
 * output brightness, so it is very unlikely to be the reason for a rejection --
 * but it is one of the words SKATER loads from state and libctru leaves at 0,
 * and the probe costs one IPC call each. */
static void tweak_ours_range(MVDSTD_Config *c, const MVDSTD_Config *ours,
                             const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	((u32 *)c)[0x08 / 4] = 1;
}

/* Probe only: does the *input* size matter?  Same output, input forced to
 * 320x240.  If this is accepted while `ours` at 1280x720 is not, the rejection
 * is about the input geometry, not about a field we left at zero. */
static void tweak_ours_smallin(MVDSTD_Config *c, const MVDSTD_Config *ours,
                               const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->inwidth = 320;
	c->inheight = 240;
}

/* Does the *scale factor* matter?  Output equal to input, which is what the
 * devkitPro example does (its video is 240x400 and its output is 240x400)
 * and what the harness keeps as its usability policy.  Runs 5/6 read every
 * accepted variant as out == in and every 0xD961710d refusal as out != in --
 * an overfit: every out!=in variant in those runs had an output dimension
 * *larger* than its input.  Runs 7/8 proved it at 720p: `ours` (in
 * 1280x720, out 240x400, out <= in) was accepted, and the only geometric
 * refusal in either run was `ours+smallin` (out height 400 > in height 240,
 * 0xD961710d; `mvd-own`'s 0xD961710e is the out0 == 0 rule).  MVD's rule is
 * out <= in per dimension.  Usable whenever the stream's own geometry fits
 * the output buffer (cfg_unusable decides, per
 * stream): since the buffer grew to 1843200 B it holds both a 320x240
 * stream's 153600 B output and a 1280x720 stream's 1843200 B; before the
 * growth only the former fit. */
static void tweak_ours_bigout(MVDSTD_Config *c, const MVDSTD_Config *ours,
                              const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->outwidth = ours->inwidth;
	c->outheight = ours->inheight;
	c->output_width_override = ours->inwidth;
	c->output_height_override = ours->inheight;
	c->flag_x104 = 1;
}

/* Positive control: the config the devkitPro example actually sends, which is
 * mvdstdGenerateDefaultConfig(&config, 240, 400, 240, 400, NULL, outaddr,
 * outaddr) -- input == output == 240x400, and physaddr_outdata1 set to the same
 * buffer as outdata0 rather than left at 0.  That exact shape is accepted by MVD
 * on real hardware, so it is the reference point for everything else here: if
 * this variant is refused as well, the words in the config are not what MVD is
 * objecting to and the *state MVD is in* when SetConfig arrives is.  Probe only,
 * because 240x400 is not the geometry of the stream being fed. */
static void tweak_ours_example(MVDSTD_Config *c, const MVDSTD_Config *ours,
                               const MVDSTD_Config *mvd)
{
	(void)mvd;
	*c = *ours;
	c->inwidth = OUT_W;
	c->inheight = OUT_H;
	c->outwidth = OUT_W;
	c->outheight = OUT_H;
	c->physaddr_outdata1 = ours->physaddr_outdata0;
}

/* Push a config struct out to physical memory before MVD reads it.
 *
 * This is the part the harness was missing for four runs.  MVDSTD:SetConfig
 * passes the config as a *static buffer* -- an address, not the bytes -- so
 * MVD's handler reads the struct straight out of RAM.  Writing it with ordinary
 * stores leaves it in the ARM11's D-cache, and MVD then validates whatever the
 * line last happened to be flushed from, which for a freshly written linear
 * slot is stale or zero.  libctru does not flush it for us: MVDSTD_SetConfig()
 * is a bare svcSendSyncRequest, and the devkitPro example gets its flush
 * indirectly, from the GSPGPU_FlushDataCache() it makes on the same buffers
 * before every command.
 *
 * That explains the one thing no content theory could explain: sending MVD its
 * own config back, byte for byte from GetConfig, was refused with 0xD9617109
 * like every other variant.  MVD never saw the bytes.
 */
static void flush_config(const void *c)
{
	GSPGPU_FlushDataCache(c, (sizeof(MVDSTD_Config) + 63) & ~63);
}

/* Whether a variant may become the live config is decided per stream, at
 * runtime, by cfg_unusable() -- not by a flag in this table.  MVD's
 * acceptance rule, as revised by runs 7/8: out <= in per dimension AND
 * out0 != 0.  (Runs 5/6 read it as "out == in" -- overfit: every out!=in
 * variant there had an output dimension *larger* than its input, and `ours`
 * at 720p, out 240x400 <= in 1280x720, is accepted.)  On top of MVD's rule
 * the harness needs two things of its own: the input must be the stream's
 * real size (a config with the wrong input geometry decodes into a frame
 * store sized for different dimensions -- run 4's crash), and the output has
 * to fit the linear buffer MVD DMAs it into, or the render writes past the
 * end of it.  The harness keeps out == in as its usability policy for
 * comparability with runs 5/6; see cfg_unusable().
 *
 * `mvd_based` marks the variants that start from MVD's own state: if
 * GetConfig failed there is no such state, and trying them would just send
 * libctru's config again under another name. */
static const struct cfgvar {
	const char *tag;
	int mvd_based;
	void (*tweak)(MVDSTD_Config *c, const MVDSTD_Config *ours,
	              const MVDSTD_Config *mvd);
} CFGVARS[] = {
	/* the baseline: exactly what libctru builds -- in = the stream, out = the
	 * framebuffer's 240x400.  MVD accepts it whenever out <= in per dimension
	 * (runs 7/8: in 1280x720, out 240x400, accepted) and refuses 0xD961710d
	 * when an output dimension exceeds its input (a stream smaller than
	 * 240x400 in either axis).  Never usable for a stream that is not
	 * 240x400 -- the harness keeps out == in -- but kept so the table has a
	 * reference point in the same run. */
	{ "ours", 0, NULL },
	/* the shape the devkitPro example sends and MVD accepts on hardware */
	{ "ours+ex", 0, tweak_ours_example },
	{ "mvd-own", 1, tweak_mvd_own },
	{ "mvd-own+out0", 1, tweak_mvd_out0 },
	{ "mvd-own+dims", 1, tweak_mvd_dims },
	/* SKATER's exact field list on top of MVD's own state: what a shipping
	 * title actually sends, as closely as a homebrew can reconstruct it. */
	{ "mvd+skater", 1, tweak_mvd_skater },
	{ "ours+out1", 0, tweak_ours_out1 },
	{ "ours+crop", 0, tweak_ours_crop },
	{ "ours+ovr", 0, tweak_ours_ovr },
	{ "ours+all", 0, tweak_ours_all },
	{ "ours+a8", 0, tweak_ours_a8 },
	{ "ours+range", 0, tweak_ours_range },
	{ "ours+skater", 0, tweak_ours_skater },
	{ "ours+smallin", 0, tweak_ours_smallin },
	{ "ours+bigout", 0, tweak_ours_bigout },
};
#define NCFGVARS ((int)(sizeof CFGVARS / sizeof CFGVARS[0]))
/* Two more slots in the same linear allocation: MVD's own state, read back
 * with GetConfig, and libctru's config for this fixture.  Both need to be
 * linear because MVD reads and writes them by physaddr, not by value. */
#define MVD_SLOT	(NCFGVARS)
#define OURS_SLOT	(NCFGVARS + 1)
#define NSLOTS		(NCFGVARS + 2)

/* The stream being fed, from its SPS.  run_fixture() sets these before the
 * first probe; the usability rule below is a statement about *this* stream,
 * so it has to know it. */
static u32 stream_w, stream_h;

/* Why config `c` cannot be the live one for this stream, or NULL if it can.
 *
 * MVD's own acceptance rule, as revised by runs 7/8: out <= in per dimension
 * AND out0 != 0.  Runs 5/6 read it as "out == in"; that was overfit -- every
 * out!=in variant in those runs had an output dimension *larger* than its
 * input (at 320x240, out 240x400: 400 > 240), and runs 7/8's `ours` (in
 * 1280x720, out 240x400, out <= in) was accepted.  0xD961710d fires when an
 * output dimension exceeds its input, 0xD961710e when out0 == 0.
 *
 * The harness adds two requirements of its own on top: the input must be the
 * stream's geometry (otherwise MVD decodes into a frame store sized for
 * different dimensions -- run 4's crash was exactly that), and the BGR565
 * output must fit the linear buffer it is DMA'd into, which holds OUT_BYTES.
 * Keeping out == in as the usability policy is the harness's choice, not
 * MVD's rule, and stays for comparability with runs 5/6 -- do not relax it
 * mid-experiment. */
static const char *cfg_unusable(const MVDSTD_Config *c)
{
	if (c->inwidth != stream_w || c->inheight != stream_h)
		return "input geometry is not the stream's";
	if (c->outwidth != c->inwidth || c->outheight != c->inheight)
		return "output geometry != input geometry (harness policy, not an MVD refusal)";
	if ((u64)c->outwidth * c->outheight * 2u > (u64)OUT_BYTES)
		return "output does not fit the output buffer";
	return NULL;
}

/* Returns the index of the config that became the live one, or -1 if none of
 * them could be.  A variant becomes the live one when MVD accepts it *and*
 * cfg_unusable() says nothing.  The winner is re-sent last, so the live config
 * in MVD is the one the NAL loop and the render path will use, whatever the
 * probe tried in between.
 *
 * cfg_last_ok records the last variant MVD accepted at all, usable or not --
 * that is MVD's live config afterwards, and it is not the same thing as "no
 * config was accepted".  The cmd18.txt=0 run's log conflated the two and told
 * the reader MVD kept its pristine 720x576 default, when in fact a
 * geometrically valid variant (ours+bigout) had been live all along; the raw
 * ControlFrameRendering with it came back 0x17000 OK. */
static int cfg_last_ok = -1;

static int setconfig_probe(MVDSTD_Config *slot, const MVDSTD_Config *ours,
                           const MVDSTD_Config *mvd, int mvd_ok)
{
	int chosen = -1;

	cfg_last_ok = -1;
	for (int i = 0; i < NCFGVARS; i++) {
		MVDSTD_Config *c = slot + i;
		const char *why;
		Result r;

		if (CFGVARS[i].mvd_based && !mvd_ok) {
			say("  SetConfig %-13s: skipped, GetConfig gave no state\n",
			    CFGVARS[i].tag);
			continue;
		}
		*c = *ours;
		if (CFGVARS[i].tweak) CFGVARS[i].tweak(c, ours, mvd);
		flush_config(c);
		say("  SetConfig %-13s: ", CFGVARS[i].tag);
		r = MVDSTD_SetConfig(c);
		say("0x%08x\n", (unsigned)r);
		if (r == MVD_STATUS_OK) {
			cfg_last_ok = i;
			why = cfg_unusable(c);
			if (!why) {
				/* First usable variant wins, so the choice is the
				 * same whatever the table order and whatever else
				 * happened to be accepted; every answer is still in
				 * the log above. */
				if (chosen < 0) {
					chosen = i;
					say("  ^^ accepted and usable for a %ux%u stream, "
					       "will be used\n", (unsigned)stream_w,
					       (unsigned)stream_h);
				} else
					say("  ^^ accepted, but %s is already the "
					       "choice\n", CFGVARS[chosen].tag);
			} else
				say("  ^^ accepted, probe only: %s\n", why);
		}
	}
	if (chosen >= 0) {
		flush_config(slot + chosen);
		/* The winner is re-sent last so the live config in MVD is the one the
		 * NAL loop and render path use.  Log the Result: if the re-send is
		 * refused while the first send was accepted, the log has to say so, or
		 * the render gets blamed on the wrong thing. */
		Result rr = MVDSTD_SetConfig(slot + chosen);
		say("  re-send %s: 0x%08x\n", CFGVARS[chosen].tag, (unsigned)rr);
	}
	return chosen;
}

/* MVDSTD:ControlFrameRendering on its own, header 0x00090042.
 *
 * This is the *other* half of mvdstdRenderVideoFrame(), and the half that
 * actually renders: libctru sends SetConfig first and only sends this one if
 * SetConfig came back MVD_STATUS_OK.  So when the probe finds no acceptable
 * config, this call is still worth making once: it says what MVD does with its
 * own live configuration, which is the state the devkitPro example's video path
 * reaches without ever calling SetConfig by hand.
 *
 * The words are copied straight out of libctru's encoding of the command, which
 * the disassembly shows as four writes to the command buffer -- the header, then
 * 0, 0, and the current-process pseudo-handle 0xffff8001 -- with the same BUSY
 * loop libctru uses when wait is true.  The header declares nine raw input words
 * and libctru only writes three; whatever follows is whatever the last IPC left
 * in the buffer, and since the example's video path works on hardware, MVD
 * ignores the rest.  Copying libctru exactly is deliberate: a hand-rolled
 * command that faults the service would look like a decoder limit.
 */
static Result mvd_render_raw(void)
{
	u32 *cmdbuf = getThreadCommandBuffer();
	Result r;
	u32 st;
	int tries = 0;

	do {
		cmdbuf[0] = 0x00090042;
		cmdbuf[1] = 0;
		cmdbuf[2] = 0;
		cmdbuf[3] = 0xffff8001;
		r = svcSendSyncRequest(mvdstdHandle);
		if (R_FAILED(r)) {
			say("  ControlFrameRendering: ipc 0x%08x\n", (unsigned)r);
			return r;
		}
		st = cmdbuf[1];
	} while (st == MVD_STATUS_BUSY && ++tries < 32);
	say("  ControlFrameRendering (raw): status 0x%08x%s\n", (unsigned)st,
	       tries ? " (BUSY loop)" : "");
	return (Result)st;
}

/* The probe, run at a named point in the sequence.
 *
 * Two points get tried, and the second one exists because of how the devkitPro
 * example actually works: it never calls MVDSTD_SetConfig before its NAL loop.
 * It feeds every NAL to ProcessNALUnit with no config set at all, and only when
 * a NAL comes back as something other than PARAMSET / INCOMPLETEPROCESSING -- a
 * frame is ready -- does it call mvdstdRenderVideoFrame(&config, true), which is
 * what sends SetConfig.  So on hardware MVD will decode a whole stream with no
 * configuration from the caller and take that configuration at the moment it
 * needs somewhere to put the picture.
 *
 * This harness has sent SetConfig *before* the first NAL in all three runs and
 * been refused with 0xD9617109 every time.  That is the one structural
 * difference left between it and the only known-working sequence, and the error
 * code itself points the same way: 3dbrew's MVD result-code table documents
 * 0xD961710F as "Invalid configuration, mainly when setting the config" and
 * 0xD961710A as the wrong-input-type-for-the-mode case, but 0x109 is in neither
 * list.  So MVD is not reporting that a field failed validation -- it is
 * reporting something else, and "asked at the wrong moment" is at least as good
 * a reading as "wrong fields".  So the probe runs twice: once before the loop
 * and, if nothing was accepted, once more at the first frame-ready NAL, which is
 * where the example puts it.
 */
static MVDSTD_Config *cfg_ours;		/* libctru's config for this fixture */
static MVDSTD_Config *cfg_live;		/* the accepted one, NULL if none was */
static int cfg_stage;			/* probe points already tried */

static void probe_config(const char *when, const MVDSTD_Config *ours)
{
	MVDSTD_Config *mvd = cfgslots + MVD_SLOT;
	int chosen;
	Result r;

	say("  ---- config probe %s ----\n", when);
	say("  MVDSTD:GetConfig: calling\n");
	r = mvd_getconfig(mvd);
	say("  MVDSTD:GetConfig -> 0x%08x\n", (unsigned)r);
	if (r == MVD_STATUS_OK) {
		log_config("mvd's own", mvd);
		log_config_diff("mvd", "ours", mvd, ours);
		chosen = setconfig_probe(cfgslots, ours, mvd, 1);
	} else {
		/* Without MVD's answer the mvd-derived variants mean nothing; still
		 * try the ours variants so the table stays comparable across runs and
		 * across the two probe points. */
		say("  no live config from MVD: probing the ours variants only\n");
		chosen = setconfig_probe(cfgslots, ours, ours, 0);
	}
	cfg_live = chosen >= 0 ? cfgslots + chosen : NULL;
	if (chosen >= 0) {
		say("  config in use: %s\n", CFGVARS[chosen].tag);
		/* Did SetConfig store what we sent?  Reading MVD's state back is the
		 * only way to know: an accepted SetConfig that left the words we care
		 * about alone looks identical in the log to one MVD partly ignored,
		 * and the render outcome would then be blamed on the wrong thing. */
		if (mvd_getconfig(mvd) == MVD_STATUS_OK) {
			say("  config after SetConfig:\n");
			log_config_diff("sent", "mvd now", cfg_live, mvd);
		} else
			say("  GetConfig after SetConfig failed\n");
	} else if (cfg_last_ok >= 0) {
		const MVDSTD_Config *last = cfgslots + cfg_last_ok;
		u64 ob = (u64)last->outwidth * last->outheight * 2u;

		/* Variants were accepted, but none is usable for this stream.  MVD's
		 * live config is the last accepted one -- name it, because "MVD keeps
		 * its own default" is what the last run's log said and it was wrong:
		 * a geometrically valid config was live and rendering fine. */
		say("  !! no config usable for a %ux%u stream: MVD's live config is "
		       "now %s (%ux%u in, %ux%u out), not its pristine default -- "
		       "the render will be skipped\n", (unsigned)stream_w,
		       (unsigned)stream_h, CFGVARS[cfg_last_ok].tag,
		       (unsigned)last->inwidth, (unsigned)last->inheight,
		       (unsigned)last->outwidth, (unsigned)last->outheight);
		/* The other half of mvdstdRenderVideoFrame(): what MVD does with its
		 * own live config, which is the state the example's video path
		 * reaches without ever calling SetConfig by hand.  Only asked at the
		 * second probe point: ControlFrameRendering before the first NAL
		 * would move MVD's state and make the NAL loop uncomparable with the
		 * runs already logged.  And only safe when the live config's output
		 * fits the output buffer and points at it: the command DMAs the
		 * picture to physaddr_outdata0 with no length check. */
		if (cfg_stage >= 2) {
			if (ob <= (u64)OUT_BYTES &&
			    last->physaddr_outdata0 == osConvertVirtToPhys(outbuf))
				mvd_render_raw();
			else if (ob > (u64)OUT_BYTES)
				say("  ControlFrameRendering skipped: live output is "
				       "%ux%u (%llu B), the output buffer holds %u B\n",
				       (unsigned)last->outwidth,
				       (unsigned)last->outheight, ob,
				       (unsigned)OUT_BYTES);
			else
				say("  ControlFrameRendering skipped: live config's "
				       "output buffer is not the harness's\n");
		}
	} else {
		say("  !! no config accepted at all: MVD keeps its pristine default "
		       "(720x576, no output buffer), so the render will not work\n");
	}
}

static int wanted(const char *path)
{
	const char *base;

	if (!only) return 1;
	base = strrchr(path, '/');
	return base && toupper((unsigned char)base[1]) ==
	               toupper((unsigned char)only);
}

/* Where the memory actually went, which the first three runs got wrong.
 *
 * SYSTEM and BASE come from svcGetSystemInfo(class 0), i.e. the kernel's view of
 * the *system* pools.  They were logged in the hope of watching MVD allocate its
 * work buffer and frame store, and never moved by a single byte across
 * mvdstdInit() -- because libctru does not give MVD a system pool at all.
 * Disassembling mvdstdInit() shows the sequence: srvGetServiceHandle, then
 * linearAlloc(mvdstd_workbufsize), then memset, then
 * osConvertOldLINEARMemToNew, and only then the Initialize IPC with that buffer.
 * So the work buffer is *our own* linear heap, handed to MVD as a static buffer,
 * and the only counter that can see it is libctru's linear-heap watermark.
 *
 * linearSpaceFree() is therefore the number to read: it steps down by the work
 * buffer at mvdstdInit() and by whatever else this process allocates.  It says
 * nothing about MVD's internal DPB, which lives in the mvd process -- that part
 * stays invisible, and the crash dump is still the only evidence for it.
 *
 * SYSTEM and BASE are kept because they are cheap and because "it never moves" is
 * itself the finding that killed the "MVD ran out of system memory" reading.
 */
static void memline(const char *when)
{
	say("  memory %s: linear %8u B free, system %8u B free of %8u B, "
	       "base %8u B free\n", when,
	       (unsigned)linearSpaceFree(),
	       (unsigned)osGetMemRegionFree(MEMREGION_SYSTEM),
	       (unsigned)osGetMemRegionSize(MEMREGION_SYSTEM),
	       (unsigned)osGetMemRegionFree(MEMREGION_BASE));
}

/* NAL span to hand to MVD, from the start code found at `sc`.
 *
 * mvdstdProcessVideoFrame() wants the unit to *begin with a 3-byte 00 00 01
 * prefix* (libctru's own doc, and what the devkitPro example builds by copying
 * from prev+1 of a 4-byte code).  So a 4-byte code loses its leading zero_byte
 * and a 3-byte code is kept whole; the span ends where the next code's 3-byte
 * prefix begins.  Getting this wrong is not subtle: MVD reads the NAL header
 * from the wrong byte and every slice looks like garbage.
 */
static u32 nal_span(u32 size, u32 sc, int plen, u32 nx, int nlen, u32 *off)
{
	*off = sc + plen - 3;
	return (nx >= size ? size : nx + nlen - 3) - *off;
}

/* One ProcessNALUnit call, with the documented BUSY retry.  Every call is
 * logged: what MVD reports about the bytes it was handed *is* the measurement
 * this program exists to make. */
static Result feed(u32 pos, u32 size, MVDSTD_ProcessNALUnitOut *out)
{
	Result r;
	int tries = 0;

	do
		r = mvdstdProcessVideoFrame(nalbuf + pos, size, 0, out);
	while (r == MVD_STATUS_BUSY && ++tries < 16);
	say("       [%5u..%5u) -> 0x%08x end_vaddr=%08x end_physaddr=%08x "
	       "remaining=%u\n", (unsigned)pos, (unsigned)(pos + size), (unsigned)r,
	       (unsigned)out->end_vaddr, (unsigned)out->end_physaddr,
	       (unsigned)out->remaining_size);
	if (tries) say("       (%d BUSY retries)\n", tries);
	return r;
}

/* Hands one NAL to MVD and renders if MVD says a picture is finished.  Returns
 * 1 when the NAL itself was refused (the caller counts those to decide when a
 * fixture is hopeless), 0 otherwise.
 *
 * A *render* failure is deliberately not a return value: run 3 stopped after
 * NAL 5 of 28 because the rejected config made the render fail, first_err was
 * set, and the caller broke out.  That threw away the whole per-NAL histogram,
 * which is the measurement this program exists to produce.  Render failures are
 * counted separately and the NAL loop keeps going. */
static int process_nal(const u8 *data, u32 off, u32 len,
                       int *frames, int *nals, unsigned *hist, Result *first_err,
                       unsigned *render_err, unsigned *render_skip)
{
	MVDSTD_ProcessNALUnitOut out;
	MVDSTD_Config *config;
	int type = data[off + 3] & 0x1f;	/* the byte after the 3-byte prefix */
	Result r, rr;
	u32 consumed;
	int loops = 0;

	if (len > NAL_BUF_MAX) {
		say("  NAL at %u (type %d) too large: %u B\n",
		       (unsigned)off, type, (unsigned)len);
		if (!*first_err) *first_err = (Result)0xfffffffe;
		return 1;
	}
	memcpy(nalbuf, data + off, len);
	GSPGPU_FlushDataCache(nalbuf, len);

	/* Logged *before* the call, deliberately.  A fault inside the mvd service
	 * takes the whole app with it and the only trace is what the log had
	 * written last, so the log has to say which NAL was in flight, not just
	 * which ones finished. */
	(*nals)++;
	say("  nal %3d  t%-2d %7u B\n", *nals, type, (unsigned)len);

	/* flag must stay 0 here.  3dbrew's ProcessNALUnit page: when that flag is
	 * non-zero MVD returns MVD_STATUS_NALUPROCFLAG (0x17007) for
	 * nal_unit_type 1, "coded slice of a non-IDR picture", and skips the NAL --
	 * SKATER uses it as a decode speed-up.  Type 1 is exactly what the robot
	 * sends for every P slice (§1.4), so a non-zero flag would throw away the
	 * picture.  With flag 0, a 0x17007 is real information and gets counted. */
	r = feed(0, len, &out);
	if (r >= MVD_STATUS_OK && r <= MVD_STATUS_NALUPROCFLAG)
		hist[r - MVD_STATUS_OK]++;	/* first call only, so the histogram
					  * stays comparable across variants */
	/* Sampled per NAL for the first few units.  Neither counter can see MVD's
	 * own frame store -- that lives in the mvd process, and SYSTEM never moved
	 * in three runs (see memline) -- but linear free is the one place a libctru
	 * side allocation would show up, and a fault's last line is worth having. */
	if (*nals <= 8)
		say("     after NAL %d: linear %u B free, system %u B free\n", *nals,
		       (unsigned)linearSpaceFree(),
		       (unsigned)osGetMemRegionFree(MEMREGION_SYSTEM));
	/* remaining_size is "total remaining unprocessed input data", measured
	 * against the buffer just passed: end_physaddr - physaddr(nalbuf) is how
	 * much MVD consumed.  A NAL that comes back with all of it remaining was
	 * not decoded at all, which is what the first two runs died on: the IDR
	 * returned INCOMPLETEPROCESSING with remaining == its full size, and the
	 * next NAL, a P slice, faulted inside the service.  Worth shouting about
	 * rather than burying in the hex.
	 *
	 * Note what this is *not*: INCOMPLETEPROCESSING is on libctru's own
	 * MVD_CHECKNALUPROC_SUCCESS list, and the run-4 log shows it is normal --
	 * every slice from NAL 6 on returned it with remaining == 1, which is the
	 * trailing zero byte of the Annex-B start code that precedes the next NAL,
	 * and the decoder carried on producing frames.  So the shouty line is
	 * reserved for a NAL that was genuinely not consumed. */
	if (out.remaining_size >= 2)
		say("  !! MVD left %u of %u B of NAL %d unconsumed\n",
		       (unsigned)out.remaining_size, (unsigned)len, *nals);
	else if (out.remaining_size == 1 && *nals <= 6)
		say("     NAL %d left 1 B: the trailing zero of the next start "
		       "code, not an error\n", *nals);
	/* Two ways a NAL comes back incomplete, and they need opposite answers.
	 *
	 * 3dbrew documents remaining_size as "total remaining unprocessed input
	 * data, if any.  Buffer_end_pos = bufsize - this value", which reads as
	 * the caller being expected to hand over the tail again.  So when MVD made
	 * progress, do exactly that and see whether the NAL finishes.
	 *
	 * When it consumed *nothing* -- which is what the 72 KB IDR of the 720p
	 * fixtures did -- there is nothing to hand back, and the experiment that
	 * tried to force progress is what run 7 crashed on: re-sending the NAL in
	 * 64 KB pieces feeds MVD a truncated slice, and MVD faults on one.  The
	 * whole 72540 B NAL came back INCOMPLETEPROCESSING without faulting, the
	 * same as the 22 KB IDR of the 320x240 fixture, so there is no per-call
	 * input cap to find -- oversized NALs are refused exactly like small ones
	 * -- and the robot's own slices, at 12-15 KB and whole, were never the
	 * problem.  Log and move on; the split path is gone, not gated. */
	consumed = out.remaining_size <= len ? len - out.remaining_size : 0;
	if (r == MVD_STATUS_INCOMPLETEPROCESSING && out.remaining_size) {
		if (!consumed)
			say("  !! 0 of %u B consumed: skipped, not split -- MVD "
			   "faults on truncated slices (run 7 died there)\n",
			   (unsigned)len);
		else if (consumed < len) {
			say("  feeding the %u B tail back, as documented\n",
			       (unsigned)(len - consumed));
			while (consumed < len && ++loops < 64) {
				r = feed(consumed, len - consumed, &out);
				if (!MVD_CHECKNALUPROC_SUCCESS(r) || !out.remaining_size)
					break;
				if (len - out.remaining_size <= consumed) {
					say("  !! tail made no progress: stop\n");
					break;
				}
				consumed = len - out.remaining_size;
			}
		}
	}

	if (!MVD_CHECKNALUPROC_SUCCESS(r)) {
		say("  ProcessVideoFrame NAL %d (type %d, %u B) -> 0x%08x "
		       "remaining=%u\n", *nals, type, (unsigned)len, (unsigned)r,
		       (unsigned)out.remaining_size);
		if (!*first_err) *first_err = r;
		return 1;
	}
	if (r == MVD_STATUS_PARAMSET || r == MVD_STATUS_INCOMPLETEPROCESSING)
		return 0;

	/* A frame is ready, which is the point the devkitPro example sets its
	 * config.  If the init probe found nothing MVD would accept, try again
	 * here: this is the only other state MVD is known to take a config in on
	 * real hardware, and 0xD9617109 is not the documented field-validation
	 * error, so "asked at the wrong moment" is still a live theory. */
	if (!cfg_live && cfg_stage < 2) {
		cfg_stage = 2;
		probe_config("at the first frame-ready NAL, as the example does",
		             cfg_ours);
	}

	/* Render with the config the probe left live, and only with that one.
	 * The old fallback -- cfg_ours whenever nothing usable was accepted -- is
	 * precisely the config MVD refuses: mvdstdRenderVideoFrame() sends
	 * SetConfig before it renders, so the fallback re-sent a config MVD had
	 * already turned down (out 240x400 > in 320x240 -> 0xD961710d, 24 times
	 * in the cmd18.txt=0 run) while MVD's own live config -- the last accepted
	 * probe variant -- sat there rendering fine.  When no variant is usable for
	 * this stream the render is skipped and counted: MVD's live config may
	 * still decode, but its output either does not fit the output buffer or
	 * is not the stream's geometry, and either way there is no picture worth
	 * DMA'ing. */
	if (!cfg_live) {
		say("  RenderVideoFrame skipped after NAL %d: no usable config "
		       "for a %ux%u stream\n", *nals, (unsigned)stream_w,
		       (unsigned)stream_h);
		(*render_skip)++;
		return 0;
	}
	config = cfg_live;	/* the probe may have just won */

	/* Render into our own linear buffer, then copy it to the top screen.
	 *
	 * Not straight into the framebuffer, even though that is what the
	 * devkitPro example does: MVD's scaler plus its YUV->RGB means 720p -> the
	 * top screen costs the ARM11 nothing, but the first run on hardware died
	 * inside mvd with a NULL frame pointer and the framebuffer as the only
	 * output buffer we had given it, so the output buffer is now one more
	 * thing that is worth being unambiguous about.  A dedicated linearAlloc'd
	 * buffer has an unambiguous physaddr and cannot be reclaimed by GSP.
	 *
	 * The top framebuffer is stored rotated -- 240 wide by 400 tall in memory,
	 * which GSP turns into the panel's 400x240 -- so the config's output size
	 * is 240x400, exactly like the example (whose video is pre-rotated with
	 * `transpose=1`).  MVD does not rotate, so the picture comes out sideways
	 * and aspect-distorted, and libctru set the top framebuffer up as BGR8
	 * while MVD writes BGR565.  Both cosmetic: the verdict this program exists
	 * to produce is the status histogram, not the picture.
	 *
	 * The copy is clamped to the framebuffer's own size (240x400 BGR8,
	 * 288000 B), which is smaller than the output buffer: a 1280x720 output
	 * is 1843200 B, so only its first 288000 B reach the screen -- the rest
	 * of the picture is off the bottom of the panel.  For a smaller output
	 * (a 320x240 stream writes 153600 B) the tail of the screen keeps
	 * whatever outbuf and the framebuffer already held.  In-bounds either
	 * way -- outbuf is OUT_BYTES-sized -- and the geometry mapping is its
	 * own job. */
	config->physaddr_outdata0 = osConvertVirtToPhys(outbuf);
	flush_config(config);	/* the physaddr above is a fresh store */
	rr = mvdstdRenderVideoFrame(config, true);
	if (rr != MVD_STATUS_OK) {
		say("  RenderVideoFrame after NAL %d -> 0x%08x\n", *nals, (unsigned)rr);
		/* Recorded, not fatal, and deliberately *not* first_err: this is a
		 * render failure, which all three runs showed is the config being
		 * refused, and letting it set the verdict would hide what MVD did with
		 * the NALs.  Counting it separately is what lets the histogram cover
		 * the rest of the fixture. */
		(*render_err)++;
		return 0;
	}
	(*frames)++;

	/* MVD wrote this through DMA, so the CPU's cache for it is stale.  There
	 * is no GSPGPU_InvDataCache in this libctru, hence the raw svc; the
	 * buffer is 64-byte aligned and the length is rounded up.  If the svc
	 * fails the copy still happens -- a wrong picture on screen is worth less
	 * than a missing status code in the log. */
	svcInvalidateProcessDataCache(0, (u32)outbuf, (OUT_BYTES + 63) & ~63);
	{
		u16 fbw = 0, fbh = 0;
		u8 *fb = gfxGetFramebuffer(GFX_TOP, GFX_LEFT, &fbw, &fbh);
		u32 nfb = (u32)fbw * fbh * 3u;	/* the top panel is BGR8 */
		u32 n = OUT_BYTES < nfb ? OUT_BYTES : nfb;

		memcpy(fb, outbuf, n);
	}
	return 0;
}

/* MVD's own sizing answers.  Two of its three methods are worth asking: the
 * level-based one is what NOTES/14 §1.4.6 works through, and the reference-
 * frame-based one is what the decoder's DPB actually implies, so the pair says
 * whether a stream's frame count or its level is what drives the buffer up.
 * Both are pure service-side arithmetic -- no allocation, no risk. */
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

static void run_fixture(const char *path)
{
	u32 size = 0, want = 0;
	H264Sps sps;
	MVDSTD_Config config;
	Result ret;
	unsigned hist[8], render_err = 0, render_skip = 0;
	int frames = 0, nals = 0, plen, nlen, consec = 0;
	Result first_err = 0;
	FILE *f;
	u8 *data;

	say("\n--- %s\n", path);
	f = fopen(path, "rb");
	if (!f) {
		say("  not present on the SD card, skipped\n");
		return;
	}
	fseek(f, 0, SEEK_END);
	size = (u32)ftell(f);
	fseek(f, 0, SEEK_SET);
	if (!size || size > FILE_MAX) {
		say("  bad size %u B, skipped\n", (unsigned)size);
		fclose(f);
		return;
	}
	data = malloc(size);
	if (!data) {
		say("  out of memory for %u B\n", (unsigned)size);
		fclose(f);
		return;
	}
	if (fread(data, 1, size, f) != size) say("  short read\n");
	fclose(f);

	if (h264_first_sps(data, size, &sps) != 0) {
		say("  no SPS found\n");
		free(data);
		return;
	}
	say("  SPS %dx%d (%d MB/frame), %s@%d.%d, refs=%d, frame_num=%d bits\n",
	       sps.width, sps.height, sps.mbs, h264_profile_name(sps.profile),
	       sps.level / 10, sps.level % 10, sps.refs, sps.fn_bits);
	/* The probe's usability rule is a statement about *this* stream (see
	 * cfg_unusable), so it has to know the stream before the first probe. */
	stream_w = sps.width;
	stream_h = sps.height;

	/* Size the work buffer with MVD's own procedure.  Never
	 * MVD_DEFAULT_WORKBUF_SIZE: that is the browser's 854x480@3.2 number
	 * (9438920 B) and 720p needs more than it (§1.4.6).
	 *
	 * The first two runs on hardware showed that the work buffer is not what
	 * was wrong, though: both died with a data abort *inside the mvd service*
	 * (far=0, translation fault) in the store loop of a fill -- mov r2,#0 /
	 * mov r3,r2 / mov ip,r2 / mov lr,r2 / subs r1,r1,#32 /
	 * stmia cs,r0!,{r2,r3,ip,lr} -- with r0 = 0 and r1 = 1280*720*3/2 - 32, so
	 * MVD was clearing a 720p YUV420 frame it had been handed as NULL.  The
	 * log from the second run says mvdstdInit succeeded with 19361680 B, twice
	 * the level-3.1 figure, and that the IDR came back INCOMPLETEPROCESSING
	 * with remaining == its full size: MVD consumed none of it.  So the NULL
	 * frame is most likely a failed DPB frame allocation (5 refs + 1 output =
	 * 6 x 1382400 B = 8.3 MB), not a short work buffer.  The level and ref
	 * numbers below are still logged because they are the only view of MVD's
	 * internal arithmetic we get, and I..K sweep the reference count to find
	 * where 720p stops working. */
	int lvl = h264_level_to_mvd(sps.level);
	u32 at_sps = 0, at41 = 0, byrefs = 0;

	if (lvl < 0) say("  level_idc %d has no MVD enum; sizing at 4.1 instead\n",
	                 sps.level);
	at_sps = calc_size_level(lvl < 0 ? MVD_H264_LEVEL_4_1 : lvl,
	                          sps.width, sps.height);
	at41 = calc_size_level(MVD_H264_LEVEL_4_1, sps.width, sps.height);
	byrefs = calc_size_refs(sps.refs ? sps.refs : 1, sps.width, sps.height);
	say("  MVD sizing %dx%d: SPS level %u B, level 4.1 %u B, %d refs %u B,"
	       " default %u B\n", sps.width, sps.height, at_sps, at41,
	       sps.refs ? sps.refs : 1, byrefs, (unsigned)MVD_DEFAULT_WORKBUF_SIZE);

	/* What has to be held regardless of any formula: a decoded picture buffer
	 * of num_ref_frames + 1 frames.  At 720p that is 1382400 B per frame, and
	 * the crash dump's fill loop was clearing exactly that many bytes through
	 * a NULL pointer, so this is the number to read against the SYSTEM-free
	 * figures logged per NAL. */
	{
		u32 fb = sps.width * sps.height * 3u / 2u;
		int n = (sps.refs ? sps.refs : 1) + 1;

		say("  frame store: %d frames x %u B = %u B\n", n,
		    (unsigned)fb, (unsigned)((u64)fb * (u64)n));
	}

	want = at_sps;
	if (!want) want = at41;
	if (!want) want = MVD_DEFAULT_WORKBUF_SIZE;
	if (byrefs > want) want = byrefs;
	want = (u32)(((u64)want * (u64)wbfactor) / 100u);
	say("  work buffer to allocate: %u B (%d%% of MVD's number)\n",
	       (unsigned)want, wbfactor);
	memline("before mvdstdInit");

	/* NULL for the MVDSTD_InitStruct: libctru then uses its own default, which
	 * is all-zero except cmd1b_inval = 1 -- the same thing the explicit struct
	 * held, minus one more thing that can be passed wrong. */
	for (;;) {
		ret = mvdstdInit(MVDMODE_VIDEOPROCESSING, MVD_INPUT_H264,
		                 MVD_OUTPUT_BGR565, want, NULL);
		if (R_SUCCEEDED(ret)) break;
		say("  mvdstdInit(%u B) -> 0x%08x\n", (unsigned)want, (unsigned)ret);
		if (want < 0x200000) {
			say("  no work buffer, fixture skipped\n");
			free(data);
			return;
		}
		want /= 2;
		say("  retrying at %u B\n", (unsigned)want);
	}
	say("  mvdstdInit: 0x%08x with %u B\n", (unsigned)ret, (unsigned)want);
	memline("after mvdstdInit");

	/* A *second* copy of 0x00180000: mvdstdInit() already sent it in order
	 * (see mvd_cmd180000), so cmd18.txt=0 drops this duplicate to test
	 * whether sending it twice is what makes SetConfig fail.  Sent before
	 * any NAL.  Logged before the call as well as after: if the command
	 * itself faults inside mvd, say() has already flushed, so the log says so. */
	if (cmd18) {
		u32 st = 0xdeadbeef;
		Result r;

		say("  mvd cmd 0x00180000: calling\n");
		r = mvd_cmd180000(&st);
		say("  mvd cmd 0x00180000: ipc 0x%08x status 0x%08x\n",
		    (unsigned)r, (unsigned)st);
	} else
		say("  cmd18.txt=0: skipping mvd cmd 0x00180000\n");

	/* Input size is the picture's real size; output size is the framebuffer's
	 * stored geometry (see OUT_W/OUT_H).  The output buffer is our own linear
	 * allocation, not the GSP framebuffer -- see the note in process_nal(). */
	mvdstdGenerateDefaultConfig(&config, sps.width, sps.height, OUT_W, OUT_H,
	                            NULL, (u32 *)outbuf, NULL);

	/* ---- what MVD's configuration actually is, and what it will accept ----
	 *
	 * Three runs in a row: MVDSTD_SetConfig and mvdstdRenderVideoFrame both
	 * returned 0xD9617109, and disassembling mvdstdRenderVideoFrame() shows why
	 * that is the whole story rather than one symptom of it -- the function
	 * sends SetConfig (0x001e0044) and only sends ControlFrameRendering
	 * (0x00090042) if SetConfig returned MVD_STATUS_OK.  Every fixture in every
	 * run has therefore been decoding with no configuration set by us at all.
	 *
	 * GetConfig first, because it is the only way to see MVD's own defaults: the
	 * command DMAs MVD's live 0x11C-byte state structure into our buffer, and
	 * SKATER's recipe is get-config / edit / set-config.  libctru never calls it;
	 * mvdstdGenerateDefaultConfig() memsets the whole structure and writes
	 * fourteen of its seventy-one words, so fifty-seven come from us as zero.
	 * log_config_diff then names exactly which words we changed from MVD's
	 * answer, which is the shortest path to the one that matters. */
	/* cfg_ours goes in linear memory, not on the stack: it is handed to
	 * SetConfig as a static buffer, so MVD reads it out of RAM and it has to
	 * be both in the 0x30* region MVD supports and flushable. */
	cfg_ours = cfgslots + OURS_SLOT;
	*cfg_ours = config;
	flush_config(cfg_ours);
	cfg_live = NULL;
	cfg_stage = 1;
	probe_config("at init, before any NAL", cfg_ours);
	say("  nalbuf %08x / phys %08x   outbuf %08x / phys %08x\n",
	    (unsigned)(u32)nalbuf, (unsigned)osConvertVirtToPhys(nalbuf),
	    (unsigned)(u32)outbuf, (unsigned)osConvertVirtToPhys(outbuf));
	memset(hist, 0, sizeof hist);

	/* A guard against a fault that is this harness's own fault, not a decoder
	 * limit.  MVD's live config is still its default 720x576 whenever nothing
	 * was accepted, and it decodes to *that* geometry whatever the SPS says --
	 * run 4 proved it, decoding a 320x240 stream into a 720x576 frame store.
	 * So feeding a stream bigger than the live geometry overruns the frame
	 * store inside the mvd process: run 4's crash came from exactly that, a
	 * fill of 1280*720*3/2 - 32 bytes through r0 = 0 after the 864x480
	 * fixture's 18.9 MB work buffer was still in place.  That kills the app and
	 * the service, and tells us nothing about MVD's ceiling, so skip it and say
	 * why. */
	if (!cfg_live) {
		/* MVD's live config is the last variant the probe got accepted --
		 * not the pristine default GetConfig returned, unless nothing at
		 * all was accepted.  The frame store follows *that* geometry, so
		 * this is the geometry to compare the stream against. */
		const MVDSTD_Config *live = cfg_last_ok >= 0
			? cfgslots + cfg_last_ok : cfgslots + MVD_SLOT;
		u32 livemb = (live->inwidth / 16u) * (live->inheight / 16u);
		u32 strmmb = (sps.width / 16u) * (sps.height / 16u);

		if (strmmb > livemb) {
			say("  !! stream is %ux%u MB but MVD's live config is "
			       "%ux%u (%ux%u MB)%s: feeding it would overrun the "
			       "frame store and fault the service -- fixture skipped\n",
			       sps.width / 16, sps.height / 16,
			       live->inwidth, live->inheight,
			       live->inwidth / 16, live->inheight / 16,
			       cfg_last_ok >= 0 ? " (last accepted variant)" : "");
			free(data);
			return;
		}
	}

	/* The loop runs the whole fixture.  Breaking on the first error is what made
	 * run 3 stop at NAL 5 of 28 -- a rejected render, not a bad NAL -- and the
	 * per-NAL histogram is the answer we are here for.  What does stop the loop
	 * is a run of refused NALs, which means the stream is not decodable at all
	 * and the remaining calls would only fill the log. */
	for (u32 p = 0; p < size;) {
		u32 sc = (u32)h264_find_sc(data, size, p, &plen);
		if (sc >= size) break;
		u32 nx = (u32)h264_find_sc(data, size, sc + plen, &nlen);
		u32 off, len = nal_span(size, sc, plen, nx, nlen, &off);
		if (len > 4) {
			if (process_nal(data, off, len, &frames, &nals, hist,
			               &first_err, &render_err, &render_skip))
				consec++;
			else
				consec = 0;
			if (consec >= 12) {
				say("  12 NALs refused in a row: stopping this fixture\n");
				break;
			}
		}
		p = nx;
		hidScanInput();
		if (hidKeysDown() & KEY_B) { say("  aborted by user\n"); break; }
	}

	say("  NALs processed %d, frames rendered %d, render failures %u, "
	       "renders skipped %u\n", nals, frames, render_err, render_skip);
	say("  status OK=%u PARAMSET=%u BUSY=%u FRAMEREADY=%u INCOMPLETE=%u FLAG=%u\n",
	       hist[0], hist[1], hist[2], hist[3], hist[4], hist[7]);
	/* The verdict is about the decoder, not the render: a refused config shows
	 * up as render failures, and reading that as "the stream failed to decode"
	 * is exactly the mistake the last three runs made. */
	say("  verdict: %s\n",
	       frames ? "decoded" : (first_err ? "NALs refused" : "no frame came out"));
	if ((render_err || render_skip) && !frames)
		say("  note: no render succeeded, so the picture was never asked for "
		       "-- read the config probe above before concluding anything "
		       "about the decoder\n");

	mvdstdExit();
	free(data);
}

/* Index of the next fixture after `from` that only.txt allows, wrapping.
 * -1 means none, which only happens if only.txt names a letter with no file. */
static int next_wanted(int from)
{
	for (int i = 1; i <= NFIXTURES; i++) {
		int j = (from + i) % NFIXTURES;
		if (wanted(FIXTURES[j])) return j;
	}
	return -1;
}

/* Name the fixture A will run.  Worth printing because the matrix is run one
 * fixture at a time and the 720p fixtures have faulted the mvd service, which
 * takes the process with it: after a restart, X skips forward to the fixtures
 * that do not have a verdict yet instead of re-running the ones that do. */
static void announce(int cur)
{
	int nx = next_wanted(cur);

	if (nx >= 0) say("  A runs: %s\n", FIXTURES[nx]);
	else say("  no fixtures left\n");
}

int main(void)
{
	bool new3ds = false;
	int cur = 0;

	gfxInit(GSP_RGB565_OES, GSP_BGR8_OES, false);
	consoleInit(GFX_BOTTOM, NULL);

	/* Log first: everything above this point is worth having on the card too.
	 * Append rather than truncate: a fault inside MVD kills the app in the
	 * middle of a fixture, and the fixtures that already have a verdict are
	 * exactly what a restart would otherwise throw away. */
	logfp = fopen("sdmc:/mvd/log.txt", "a");
	load_switches();

	say("\n===== new run =====\n");
	say("mvd h264 acceptance test\n");

	/* APT_CheckNew3DS() rather than a kernel-version guess: the kernel release
	 * is >= 8.0 on an Old 3DS running current firmware too, so version checks
	 * answer "is the firmware new enough", which is not the question.  MVD is
	 * New 3DS hardware.  If the check itself fails, fall through and let
	 * mvdstdInit() report it. */
	if (R_FAILED(APT_CheckNew3DS(&new3ds))) new3ds = true;

	if (!new3ds) {
		say("\nThis is an Old 3DS: there is no MVD hardware decoder, so the\n"
		       "S1 stream can only be decoded in software here.  Nothing more\n"
		       "to test; press START to exit.\n");
	} else {
		nalbuf = linearMemAlign(NAL_BUF_MAX, 0x40);
		outbuf = linearMemAlign(OUT_BYTES, 0x40);
		cfgslots = linearAlloc(NSLOTS * sizeof(MVDSTD_Config));
		if (!nalbuf) say("\nlinearMemAlign(%d) failed\n", NAL_BUF_MAX);
		else if (!outbuf) say("\nlinearMemAlign(%d) failed\n", OUT_BYTES);
		else if (!cfgslots)
			say("\nlinearAlloc(%d) for the config slots failed\n",
			    (int)(NSLOTS * sizeof(MVDSTD_Config)));
		else {
			say("\nNew 3DS.  A = run the next fixture, X = skip it, B = stop "
			       "a fixture,\nSTART = exit.  Fixtures must be in sdmc:/mvd/.\n");
			if (logfp) say("  logging to sdmc:/mvd/log.txt\n");
			else say("  could not open sdmc:/mvd/log.txt; screen only\n");
			if (only) say("  only.txt: fixture %c only\n", only);
			if (wbfactor != 200)
				say("  wbfactor.txt: %d%% of MVD's work-buffer number\n",
				    wbfactor);
			memline("after the 1 MB NAL buffer and the output buffer");
			cur = next_wanted(NFIXTURES - 1);
			if (cur < 0) say("  only.txt names no fixture that exists\n");
			else {
				run_fixture(FIXTURES[cur]);
				announce(cur);
			}
		}
	}

	while (aptMainLoop()) {
		gspWaitForVBlank();
		hidScanInput();
		u32 k = hidKeysDown();
		if (k & KEY_START) break;
		if (nalbuf && cfgslots && (k & KEY_X)) {
			cur = next_wanted(cur);
			if (cur >= 0) say("\n  skipped %s\n", FIXTURES[cur]);
			announce(cur);
		}
		if (nalbuf && cfgslots && (k & KEY_A)) {
			cur = next_wanted(cur);
			if (cur >= 0) {
				run_fixture(FIXTURES[cur]);
				announce(cur);
			}
		}
	}

	if (nalbuf) linearFree(nalbuf);
	if (cfgslots) linearFree(cfgslots);
	if (logfp) fclose(logfp);
	gfxExit();
	return 0;
}
