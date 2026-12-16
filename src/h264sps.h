/* H.264 SPS reader, ctru-free on purpose.

 * The New 3DS MVD needs three things from the SPS before it can be initialised:
 * the picture size (to size its work buffer and set up the scaler), the frame
 * count, and the level.  So this gets parsed on the console, but it is also the
 * parser that decides what a captured stream really is, which makes it worth
 * testing off-target -- tests/test_h264sps.c runs it against the fixtures and
 * against the values dji_robomaster_re/tools/sw_v2_client.py reports.
 *
 * That Python tool is the reference: its sps_parse() is pinned 6/6 against
 * public conformance streams by --sps-golden.  This file is its twin, and the
 * traps are the ones that exercise caught:
 *
 *   - the extra SPS fields (chroma_format_idc, bit depths, scaling matrices)
 *     exist only for the High family.  Reading them for Main/Baseline walks the
 *     cursor off the end and garbles every field after it -- which is how a
 *     720p stream starts looking like 0x0x0.
 *   - in seq_scaling_list(), nextScale == 0 repeats the previous coefficient
 *     and must NOT update lastScale.
 */

#ifndef H264SPS_H
#define H264SPS_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
	int profile;		/* profile_idc, e.g. 77 = Main */
	int level;		/* level_idc, e.g. 41 = 4.1 */
	int width, height;	/* after cropping */
	int mbs;			/* PicWidthInMbs * FrameHeightInMbs */
	int refs;			/* max_num_ref_frames */
	int fn_bits;		/* log2_max_frame_num_minus4 + 4: the slice header's
				 * frame_num is this wide, so a fixed 4 bits there
				 * desynchronises every slice in the stream */
} H264Sps;

/* Parses one SPS *RBSP* (no NAL header, no start code).  Returns 0 on success,
 * -1 if the record ran out mid-parse. */
int h264_sps_parse(const uint8_t *rbsp, size_t n, H264Sps *sps);

/* Index of the next Annex-B start code at or after `from`; *len is 3 or 4 (the
 * 4-byte form is a zero_byte plus the 3-byte code).  Returns `size` when there
 * is none, so callers can compare against it. */
size_t h264_find_sc(const uint8_t *d, size_t size, size_t from, int *len);

/* First SPS in an Annex-B buffer, parsed.  Returns 0 on success. */
int h264_first_sps(const uint8_t *data, size_t size, H264Sps *sps);

/* level_idc -> MVD's MVD_H264_LEVEL_* value.  Kept here rather than in the MVD
 * caller so the mapping is testable: MVD's order is the row order of H.264
 * Table A-1 with 1.0b slotted in at 0x01, which shifts everything above it by
 * one -- idc 10 -> 0x00, idc 31 -> 0x09, idc 41 -> 0x0C.  Returns -1 for a
 * level MVD has no enum for. */
int h264_level_to_mvd(int level_idc);

const char *h264_profile_name(int profile_idc);

#endif
