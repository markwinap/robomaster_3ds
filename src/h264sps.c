#include "h264sps.h"

#include <string.h>

typedef struct { const uint8_t *p; size_t n, bit; int err; } Bits;

static int b1(Bits *b)
{
	size_t byte = b->bit >> 3;
	int v;
	if (byte >= b->n) { b->err = 1; return 0; }
	v = (b->p[byte] >> (7 - (b->bit & 7))) & 1;
	b->bit++;
	return v;
}

static int bu(Bits *b, int n)
{
	int v = 0;
	while (n--) v = (v << 1) | b1(b);
	return v;
}

static int bue(Bits *b)
{
	int lz = 0;
	while (!b1(b)) {
		if (++lz > 31) { b->err = 1; return 0; }
	}
	return lz ? (1 << lz) - 1 + bu(b, lz) : 0;
}

/* se(v), 9.1: the sign comes from the parity of the ue(v) codeNum itself.
 * bue() already consumed the codeNum's trailing bits, so there is nothing left
 * to read here -- reading "k more bits" after it is the mistake, and it only
 * bites on streams that use se(v) at all, i.e. scaling lists and
 * pic_order_cnt_type 1.  That is why the golden scaling-list record is the one
 * that catches it. */
static int bse(Bits *b)
{
	int code = bue(b);
	return (code & 1) ? ((code + 1) >> 1) : -(code >> 1);
}

/* Skip seq_scaling_list().  The skip has to be bit-exact, and nextScale == 0
 * repeats the previous coefficient without updating lastScale. */
static void skip_scaling_list(Bits *b, int size)
{
	int last = 8, next = 8;
	for (int j = 0; j < size && !b->err; j++) {
		if (next != 0) next = (last + bse(b) + 256) % 256;
		last = next == 0 ? last : next;
	}
}

/* 7.4.2.1.1, in the order the fields appear. */
int h264_sps_parse(const uint8_t *rbsp, size_t n, H264Sps *sps)
{
	Bits b = { rbsp, n, 0, 0 };
	int chroma = 1, w_mbs, h_mbs, mbs_only = 1;

	memset(sps, 0, sizeof *sps);
	sps->profile = bu(&b, 8);
	bu(&b, 8);					/* constraint_set0..5_flag +
						 * reserved_zero_2bits.  The SPS header is
						 * three bytes: profile, constraints, level.
						 * Skipping 16 here instead of 8 puts level_idc in
						 * the wrong place and every ue(v) after it
						 * reads from the wrong bit. */
	sps->level = bu(&b, 8);
	bue(&b);						/* seq_parameter_set_id */

	/* High family only.  Everything in this block is absent for Baseline,
	 * Main and Extended, and reading it anyway is the classic way to make a
	 * good SPS parse into nonsense. */
	if (sps->profile == 100 || sps->profile == 110 || sps->profile == 122 ||
	    sps->profile == 244 || sps->profile == 44  || sps->profile == 83  ||
	    sps->profile == 86  || sps->profile == 118 || sps->profile == 128 ||
	    sps->profile == 138 || sps->profile == 139 || sps->profile == 134) {
		int nmat;
		chroma = bue(&b);
		if (chroma == 3) bu(&b, 1);		/* separate_colour_plane_flag */
		bue(&b); bue(&b);				/* bit_depth_luma/chroma_minus8 */
		bu(&b, 1);					/* qpprime_y_zero_transform_bypass */
		nmat = chroma == 3 ? 12 : 8;
		if (bu(&b, 1)) {				/* seq_scaling_matrix_present_flag */
			for (int i = 0; i < nmat && !b.err; i++)
				if (bu(&b, 1)) skip_scaling_list(&b, i < 6 ? 16 : 64);
		}
	}

	sps->fn_bits = bue(&b) + 4;			/* log2_max_frame_num_minus4 */
	switch (bue(&b)) {					/* pic_order_cnt_type */
	case 0: bue(&b); break;			/* log2_max_pic_order_cnt_lsb_minus4 */
	case 1:
		bu(&b, 1); bse(&b); bse(&b);
		for (int i = bue(&b); i > 0 && !b.err; i--) bse(&b);
		break;
	}
	sps->refs = bue(&b);				/* max_num_ref_frames */
	bu(&b, 1);							/* gaps_in_frame_num_value_allowed */
	w_mbs = bue(&b) + 1;
	h_mbs = bue(&b) + 1;
	mbs_only = bu(&b, 1);				/* frame_mbs_only_flag */
	if (!mbs_only) bu(&b, 1);			/* mb_adaptive_frame_field_flag */
	bu(&b, 1);							/* direct_8x8_inference_flag */

	sps->width = w_mbs * 16;
	sps->height = h_mbs * 16;
	if (bu(&b, 1)) {							/* frame_cropping_flag */
		int l = bue(&b), r = bue(&b), t = bue(&b), bm = bue(&b);
		/* CropUnitX/CropUnitY, 7.4.2.1.1: X is 1 for 4:2:0 chroma and 2
		 * otherwise; Y is 2 when the SPS is not frame_mbs_only. */
		int ux = chroma == 1 ? 1 : 2;
		int uy = mbs_only ? 1 : 2;
		sps->width = w_mbs * 16 - ux * (l + r);
		sps->height = h_mbs * 16 - uy * (t + bm);
	}
	sps->mbs = w_mbs * h_mbs * (mbs_only ? 1 : 2);
	return b.err ? -1 : 0;
}

/* Index of the next Annex-B start code at or after `from`; *len is set to 3 or
 * 4 (the 4-byte form is a zero_byte plus the 3-byte code).  Returns `size` when
 * there is none, so callers can compare against it. */
size_t h264_find_sc(const uint8_t *d, size_t size, size_t from, int *len)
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

/* First SPS in an Annex-B buffer, parsed.  Returns 0 on success. */
int h264_first_sps(const uint8_t *data, size_t size, H264Sps *sps)
{
	int plen, nlen;
	for (size_t p = 0; p < size;) {
		size_t sc = h264_find_sc(data, size, p, &plen);
		if (sc >= size) break;
		size_t ns = sc + (size_t)plen;
		size_t nx = h264_find_sc(data, size, ns, &nlen);
		if (ns < size && (data[ns] & 0x1f) == 7)
			return h264_sps_parse(data + ns + 1,
			                        (nx > ns ? nx : size) - ns - 1, sps);
		p = nx;
	}
	return -1;
}

/* level_idc -> MVD's MVD_H264_LEVEL_* number.  Not the array index: MVD's
 * order is H.264 Table A-1's row order *with 1.0b slotted in at 0x01*, which
 * shifts everything above it by one -- 3.1 is 0x09, 4.1 is 0x0C, 5.2 is 0x10.
 * Getting this wrong is not cosmetic: it sizes the work buffer for a lower
 * level than the stream declares.  idc 9 means 1.0b *or* 1.1 (they share the
 * idc and differ only in the constraint flags), and 1.1 is the larger of the
 * two, so that is what is used. */
int h264_level_to_mvd(int level_idc)
{
	static const struct { short idc, mvd; } LVL[] = {
		{ 10,  0x00 },		/* 1.0  MVD_H264_LEVEL_1_0 */
		{  9,  0x02 },		/* 1.1  MVD_H264_LEVEL_1_1 (idc 9 = 1b or 1.1) */
		{ 11,  0x03 },		/* 1.2 */
		{ 12,  0x04 },		/* 1.3 */
		{ 20,  0x05 },		/* 2.0 */
		{ 21,  0x06 },		/* 2.1 */
		{ 22,  0x07 },		/* 2.2 */
		{ 30,  0x08 },		/* 3.0 */
		{ 31,  0x09 },		/* 3.1 -- what the S1's stream sizes to */
		{ 32,  0x0A },		/* 3.2 */
		{ 40,  0x0B },		/* 4.0 */
		{ 41,  0x0C },		/* 4.1 -- what the S1's SPS declares */
		{ 42,  0x0D },		/* 4.2 */
		{ 50,  0x0E },		/* 5.0 */
		{ 51,  0x0F },		/* 5.1 */
		{ 52,  0x10 },		/* 5.2 */
	};

	for (unsigned i = 0; i < sizeof LVL / sizeof LVL[0]; i++)
		if (LVL[i].idc == level_idc) return LVL[i].mvd;
	return -1;
}

const char *h264_profile_name(int profile_idc)
{
	switch (profile_idc) {
	case 66: return "Baseline";
	case 77: return "Main";
	case 88: return "Extended";
	case 100: return "High";
	case 110: return "High10";
	case 122: return "High422";
	case 244: return "High444";
	default: return "unknown";
	}
}
