// SPDX-License-Identifier: GPL-2.0
/*
 * H.264 FMO for the MT8173 decoder core, which decodes slices of raster
 * macroblocks only. A slice of a slice group is walked macroblock by
 * macroblock (Baseline CAVLC), cut into its runs of raster-consecutive
 * macroblocks, and each run is re-emitted as a slice of its own: the same
 * header with a new first_mb_in_slice and the run's starting QP, then the
 * run's macroblock bits copied unchanged. A P-slice skip run cut by a run
 * boundary is re-coded on each side.
 *
 * Sorted into raster order, the runs decode as an ordinary multi-slice
 * picture, deblocking across slice edges included. That is exact as long as
 * every neighbour of a macroblock in another run also lies in another slice,
 * so it is unavailable either way; a stream that breaks this is refused.
 */
#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#endif
#include "vdec_h264_fmo.h"

/* Coefficient-token, total_zeros and run_before codes (libavc's tables). */
static const u8 ct_code[3][4][16] = {
	{
		{ 5, 7, 7, 7, 7, 15, 11, 8, 15, 11, 15, 11, 15, 11, 7, 4 },
		{ 1, 4, 6, 6, 6, 6, 14, 10, 14, 10, 14, 10, 1, 14, 10, 6 },
		{ 0, 1, 5, 5, 5, 5, 5, 13, 9, 13, 9, 13, 9, 13, 9, 5 },
		{ 0, 0, 3, 3, 4, 4, 4, 4, 4, 12, 12, 8, 12, 8, 12, 8 },
	}, {
		{ 11, 7, 7, 7, 4, 7, 15, 11, 15, 11, 8, 15, 11, 7, 9, 7 },
		{ 2, 7, 10, 6, 6, 6, 6, 14, 10, 14, 10, 14, 10, 11, 8, 6 },
		{ 0, 3, 9, 5, 5, 5, 5, 13, 9, 13, 9, 13, 9, 6, 10, 5 },
		{ 0, 0, 5, 4, 6, 8, 4, 4, 4, 12, 8, 12, 12, 8, 1, 4 },
	}, {
		{ 15, 11, 8, 15, 11, 9, 8, 15, 11, 15, 11, 8, 13, 9, 5, 1 },
		{ 14, 15, 12, 10, 8, 14, 10, 14, 14, 10, 14, 10, 7, 12, 8, 4 },
		{ 0, 13, 14, 11, 9, 13, 9, 13, 10, 13, 9, 13, 9, 11, 7, 3 },
		{ 0, 0, 12, 11, 10, 9, 8, 13, 12, 12, 12, 8, 12, 10, 6, 2 },
	},
};

static const u8 ct_size[3][4][16] = {
	{
		{ 6, 8, 9, 10, 11, 13, 13, 13, 14, 14, 15, 15, 16, 16, 16, 16 },
		{ 2, 6, 8, 9, 10, 11, 13, 13, 14, 14, 15, 15, 15, 16, 16, 16 },
		{ 0, 3, 7, 8, 9, 10, 11, 13, 13, 14, 14, 15, 15, 16, 16, 16 },
		{ 0, 0, 5, 6, 7, 8, 9, 10, 11, 13, 14, 14, 15, 15, 16, 16 },
	}, {
		{ 6, 6, 7, 8, 8, 9, 11, 11, 12, 12, 12, 13, 13, 13, 14, 14 },
		{ 2, 5, 6, 6, 7, 8, 9, 11, 11, 12, 12, 13, 13, 14, 14, 14 },
		{ 0, 3, 6, 6, 7, 8, 9, 11, 11, 12, 12, 13, 13, 13, 14, 14 },
		{ 0, 0, 4, 4, 5, 6, 6, 7, 9, 11, 11, 12, 13, 13, 13, 14 },
	}, {
		{ 6, 6, 6, 7, 7, 7, 7, 8, 8, 9, 9, 9, 10, 10, 10, 10 },
		{ 4, 5, 5, 5, 5, 6, 6, 7, 8, 8, 9, 9, 9, 10, 10, 10 },
		{ 0, 4, 5, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 10 },
		{ 0, 0, 4, 4, 4, 4, 4, 5, 6, 7, 8, 8, 9, 10, 10, 10 },
	},
};

static const u8 ct_code_cdc[4][4] = {
	{ 7, 4, 3, 2 }, { 1, 6, 3, 3 }, { 0, 1, 2, 2 }, { 0, 0, 5, 0 },
};

static const u8 ct_size_cdc[4][4] = {
	{ 6, 6, 6, 6 }, { 1, 6, 7, 8 }, { 0, 3, 7, 8 }, { 0, 0, 6, 7 },
};

static const u8 tz_size[135] = {
	1, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 9,
	3, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 6, 6, 6, 6,
	4, 3, 3, 3, 4, 4, 3, 3, 4, 5, 5, 6, 5, 6,
	5, 3, 4, 4, 3, 3, 3, 4, 3, 4, 5, 5, 5,
	4, 4, 4, 3, 3, 3, 3, 3, 4, 5, 4, 5,
	6, 5, 3, 3, 3, 3, 3, 3, 4, 3, 6,
	6, 5, 3, 3, 3, 2, 3, 4, 3, 6,
	6, 4, 5, 3, 2, 2, 3, 3, 6,
	6, 6, 4, 2, 2, 3, 2, 5,
	5, 5, 3, 2, 2, 2, 4,
	4, 4, 3, 3, 1, 3,
	4, 4, 2, 1, 3,
	3, 3, 1, 2,
	2, 2, 1,
	1, 1,
};

static const u8 tz_code[135] = {
	1, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 1,
	7, 6, 5, 4, 3, 5, 4, 3, 2, 3, 2, 3, 2, 1, 0,
	5, 7, 6, 5, 4, 3, 4, 3, 2, 3, 2, 1, 1, 0,
	3, 7, 5, 4, 6, 5, 4, 3, 3, 2, 2, 1, 0,
	5, 4, 3, 7, 6, 5, 4, 3, 2, 1, 1, 0,
	1, 1, 7, 6, 5, 4, 3, 2, 1, 1, 0,
	1, 1, 5, 4, 3, 3, 2, 1, 1, 0,
	1, 1, 1, 3, 3, 2, 2, 1, 0,
	1, 0, 1, 3, 2, 1, 1, 1,
	1, 0, 1, 3, 2, 1, 1,
	0, 1, 1, 2, 1, 3,
	0, 1, 1, 1, 1,
	0, 1, 1, 1,
	0, 1, 1,
	0, 1,
};

static const u8 tz_base[15] = { 0, 16, 31, 45, 58, 70, 81, 91, 100, 108, 115, 121, 126, 130, 133 };
static const u8 tz_size_cdc[9] = { 1, 2, 3, 3, 1, 2, 2, 1, 1 };
static const u8 tz_code_cdc[9] = { 1, 1, 1, 0, 1, 1, 0, 1, 0 };
static const u8 tz_base_cdc[3] = { 0, 4, 7 };

static const u8 rb_size[42] = {
	1, 1,
	1, 2, 2,
	2, 2, 2, 2,
	2, 2, 2, 3, 3,
	2, 2, 3, 3, 3, 3,
	2, 3, 3, 3, 3, 3, 3,
	3, 3, 3, 3, 3, 3, 3, 4, 5, 6, 7, 8, 9, 10, 11,
};

static const u8 rb_code[42] = {
	1, 0,
	1, 1, 0,
	3, 2, 1, 0,
	3, 2, 1, 1, 0,
	3, 2, 3, 2, 1, 0,
	3, 0, 1, 3, 2, 5, 4,
	7, 6, 5, 4, 3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1,
};

static const u8 rb_base[7] = { 0, 2, 5, 9, 14, 20, 27 };

/* coded_block_pattern from its codeNum, Table 9-4 (4:2:0): intra, inter. */
static const u8 cbp_intra[48] = {
	47, 31, 15, 0, 23, 27, 29, 30, 7, 11, 13, 14, 39, 43, 45, 46,
	16, 3, 5, 10, 12, 19, 21, 26, 28, 35, 37, 42, 44, 1, 2, 4,
	8, 17, 18, 20, 24, 6, 9, 22, 25, 32, 33, 34, 36, 40, 38, 41,
};

static const u8 cbp_inter[48] = {
	0, 16, 1, 2, 4, 8, 32, 3, 5, 10, 12, 15, 47, 7, 11, 13,
	14, 6, 9, 31, 35, 37, 42, 44, 33, 34, 36, 40, 39, 43, 45, 46,
	17, 18, 20, 24, 19, 21, 26, 28, 23, 27, 29, 30, 22, 25, 38, 41,
};

struct fmo_br {
	const u8 *b;
	u32 bits;	/* up to the stop bit */
	u32 pos;
	bool err;
};

static u32 fmo_peek(struct fmo_br *r, u32 n)
{
	u32 v = 0, i, p;

	for (i = 0; i < n; i++) {
		p = r->pos + i;
		v <<= 1;
		if (p < r->bits)
			v |= (r->b[p >> 3] >> (7 - (p & 7))) & 1;
	}
	return v;
}

static u32 fmo_u(struct fmo_br *r, u32 n)
{
	u32 v = fmo_peek(r, n);

	if (r->pos + n > r->bits)
		r->err = true;
	r->pos += n;
	return v;
}

static u32 fmo_ue(struct fmo_br *r)
{
	u32 z = 0;

	while (!fmo_u(r, 1)) {
		if (++z > 31 || r->err) {
			r->err = true;
			return 0;
		}
	}
	return z ? (1U << z) - 1 + fmo_u(r, z) : 0;
}

static s32 fmo_se(struct fmo_br *r)
{
	u32 k = fmo_ue(r);

	return k & 1 ? (s32)((k + 1) >> 1) : -(s32)(k >> 1);
}

struct fmo_bw {
	u8 *b;
	u32 cap;	/* bytes */
	u32 pos;
	bool err;
};

static void fmo_put(struct fmo_bw *w, u32 v, u32 n)
{
	while (n--) {
		if (w->pos >= w->cap * 8) {
			w->err = true;
			return;
		}
		if ((v >> n) & 1)
			w->b[w->pos >> 3] |= 0x80 >> (w->pos & 7);
		w->pos++;
	}
}

static void fmo_put_ue(struct fmo_bw *w, u32 v)
{
	u32 len = 0;

	while ((v + 1) >> (len + 1))
		len++;
	fmo_put(w, 0, len);
	fmo_put(w, v + 1, len + 1);
}

static void fmo_put_se(struct fmo_bw *w, s32 v)
{
	fmo_put_ue(w, v > 0 ? 2 * v - 1 : -2 * v);
}

static void fmo_copy(struct fmo_bw *w, const struct fmo_br *r, u32 from, u32 to)
{
	struct fmo_br c = *r;

	c.pos = from;
	while (c.pos < to) {
		u32 n = min_t(u32, to - c.pos, 24);

		fmo_put(w, fmo_u(&c, n), n);
	}
}

/* mapUnitToSliceGroupMap for the static map types, frames only (8.2.2). */
static int fmo_make_map(const struct h264_fmo_params *fp, u8 *map)
{
	u32 w = fp->mb_w, size = fp->mb_w * fp->mb_h, i, j, g;

	switch (fp->map_type) {
	case 0:
		i = 0;
		do {
			for (g = 0; g < fp->num_groups && i < size; i += fp->run_length[g++])
				for (j = 0; j < fp->run_length[g] && i + j < size; j++)
					map[i + j] = g;
		} while (i < size);
		return 0;
	case 1:
		for (i = 0; i < size; i++)
			map[i] = ((i % w) + (((i / w) * fp->num_groups) / 2)) % fp->num_groups;
		return 0;
	case 2:
		memset(map, fp->num_groups - 1, size);
		for (g = fp->num_groups - 1; g-- > 0;) {
			u32 yt = fp->top_left[g] / w, xt = fp->top_left[g] % w;
			u32 yb = fp->bottom_right[g] / w, xb = fp->bottom_right[g] % w, x, y;

			for (y = yt; y <= yb && y < fp->mb_h; y++)
				for (x = xt; x <= xb && x < w; x++)
					map[y * w + x] = g;
		}
		return 0;
	}
	return -EOPNOTSUPP;
}

int h264_fmo_parse_groups(struct h264_fmo_params *fp, u32 num_groups,
			  u32 (*ue)(void *r), void *r)
{
	u32 g;

	if (num_groups > H264_FMO_MAX_GROUPS)
		return -EOPNOTSUPP;
	fp->num_groups = num_groups;
	fp->map_type = ue(r);
	switch (fp->map_type) {
	case 0:
		for (g = 0; g < num_groups; g++)
			fp->run_length[g] = ue(r) + 1;
		return 0;
	case 1:
		return 0;
	case 2:
		for (g = 0; g + 1 < num_groups; g++) {
			fp->top_left[g] = ue(r);
			fp->bottom_right[g] = ue(r);
		}
		return 0;
	}
	/* evolving (3-5) and explicit (6) maps are not cut into runs */
	return -EOPNOTSUPP;
}

/* Per macroblock, in slice decoding order. */
struct fmo_mb {
	u32 addr;
	u32 start, end;		/* macroblock_layer bits; skipped: unused */
	s32 qp_prev;		/* QP_Y,PRED */
	bool skipped;
};

struct fmo_ctx {
	const struct h264_fmo_params *fp;
	struct fmo_br r;
	u32 size;		/* macroblocks in the picture */
	u8 *map;
	u32 *order;		/* addr -> decoding index + 1 in this slice, 0 if not in it */
	u8 *tc;			/* addr * 24: luma 4x4 (raster), Cb 2x2, Cr 2x2 */
	struct fmo_mb *mb;
	u32 nmb;
	bool p_slice;
	u32 num_ref;
};

static bool fmo_avail(struct fmo_ctx *c, u32 cur, s32 nb)
{
	return nb >= 0 && (u32)nb < c->size && c->order[nb] && c->order[nb] < c->order[cur];
}

/* nC of a luma 4x4 block at (x, y) in 4x4 units, or chroma (comp 1/2) at (x, y) in 2x2. */
static int fmo_nc(struct fmo_ctx *c, u32 addr, int comp, int x, int y)
{
	u32 w = c->fp->mb_w, dim = comp ? 2 : 4;
	int na = -1, nb = -1;
	u8 *t = c->tc + addr * 24;
	u32 off = comp ? 16 + (comp - 1) * 4 : 0;

	if (x > 0)
		na = t[off + y * dim + x - 1];
	else if (addr % w && fmo_avail(c, addr, addr - 1))
		na = c->tc[(addr - 1) * 24 + off + y * dim + dim - 1];
	if (y > 0)
		nb = t[off + (y - 1) * dim + x];
	else if (addr >= w && fmo_avail(c, addr, addr - w))
		nb = c->tc[(addr - w) * 24 + off + (dim - 1) * dim + x];
	if (na >= 0 && nb >= 0)
		return (na + nb + 1) >> 1;
	if (na >= 0)
		return na;
	if (nb >= 0)
		return nb;
	return 0;
}

/* coeff_token(): TotalCoeff and TrailingOnes, false if no code matches. */
static bool fmo_coeff_token(struct fmo_br *r, int nc, u32 *tc, u32 *t1)
{
	u32 a, b, n, vlc;

	*tc = *t1 = 0;
	if (nc >= 8) {
		u32 v = fmo_u(r, 6);

		if (v == 3)
			return true;
		*tc = (v >> 2) + 1;
		*t1 = v & 3;
		return *t1 <= *tc;
	}
	if (nc == -1) {
		if (fmo_peek(r, 2) == 1) {
			r->pos += 2;
			return true;
		}
		for (a = 0; a < 4; a++)
			for (b = max(a, 1U); b <= 4; b++) {
				n = ct_size_cdc[a][b - 1];
				if (n && fmo_peek(r, n) == ct_code_cdc[a][b - 1]) {
					r->pos += n;
					*t1 = a;
					*tc = b;
					return true;
				}
			}
		return false;
	}
	vlc = nc < 2 ? 0 : nc < 4 ? 1 : 2;
	n = vlc == 0 ? 1 : vlc == 1 ? 2 : 4;
	if (fmo_peek(r, n) == (1U << n) - 1) {
		r->pos += n;
		return true;
	}
	for (a = 0; a < 4; a++)
		for (b = max(a, 1U); b <= 16; b++) {
			n = ct_size[vlc][a][b - 1];
			if (n && fmo_peek(r, n) == ct_code[vlc][a][b - 1]) {
				r->pos += n;
				*t1 = a;
				*tc = b;
				return true;
			}
		}
	return false;
}

/* residual_block_cavlc(): consumes the block, returns TotalCoeff or -1. */
static int fmo_residual(struct fmo_br *r, int nc, u32 max_coeff)
{
	u32 tc, t1, i, suffix, zl;
	bool found = fmo_coeff_token(r, nc, &tc, &t1);

	if (!found || tc > max_coeff || r->pos > r->bits)
		return -1;
	if (!tc)
		return 0;

	suffix = tc > 10 && t1 < 3;
	for (i = 0; i < tc; i++) {
		u32 prefix = 0, ssize, code;
		s32 level;

		if (i < t1) {
			fmo_u(r, 1);
			continue;
		}
		while (!fmo_u(r, 1)) {
			if (++prefix > 31 || r->err)
				return -1;
		}
		ssize = prefix == 14 && !suffix ? 4 : prefix >= 15 ? prefix - 3 : suffix;
		code = (min(15U, prefix) << suffix) + (ssize ? fmo_u(r, ssize) : 0);
		if (prefix >= 15 && !suffix)
			code += 15;
		if (prefix >= 16)
			code += (1U << (prefix - 3)) - 4096;
		if (i == t1 && t1 < 3)
			code += 2;
		level = code & 1 ? -(s32)((code + 1) >> 1) : (s32)((code + 2) >> 1);
		if (!suffix)
			suffix = 1;
		if (abs(level) > (3 << (suffix - 1)) && suffix < 6)
			suffix++;
	}

	if (tc < max_coeff) {
		bool done = false;
		u32 tz;

		zl = 0;
		if (max_coeff == 4) {
			for (tz = 0; tz <= 4 - tc && !done; tz++) {
				u32 k = tz_base_cdc[tc - 1] + tz;

				if (fmo_peek(r, tz_size_cdc[k]) == tz_code_cdc[k]) {
					r->pos += tz_size_cdc[k];
					zl = tz;
					done = true;
				}
			}
		} else {
			for (tz = 0; tz <= 16 - tc && !done; tz++) {
				u32 k = tz_base[tc - 1] + tz;

				if (fmo_peek(r, tz_size[k]) == tz_code[k]) {
					r->pos += tz_size[k];
					zl = tz;
					done = true;
				}
			}
		}
		if (!done)
			return -1;
	} else {
		zl = 0;
	}
	for (i = 0; i + 1 < tc && zl; i++) {
		u32 row = min(zl, 7U) - 1, nruns = zl > 6 ? 15 : zl + 1, run;
		bool done = false;

		for (run = 0; run < nruns && !done; run++) {
			u32 k = rb_base[row] + run;

			if (fmo_peek(r, rb_size[k]) == rb_code[k]) {
				r->pos += rb_size[k];
				done = true;
				if (run > zl)
					return -1;
				zl -= run;
			}
		}
		if (!done)
			return -1;
	}
	return r->err || r->pos > r->bits ? -1 : (int)tc;
}

static u32 fmo_te(struct fmo_br *r, u32 range)
{
	return range == 1 ? !fmo_u(r, 1) : fmo_ue(r);
}

/* macroblock_layer() of a Baseline CAVLC slice; fills the block counts. */
static int fmo_macroblock(struct fmo_ctx *c, u32 addr, s32 *qp)
{
	struct fmo_br *r = &c->r;
	u8 *t = c->tc + addr * 24;
	u32 mb_type = fmo_ue(r), cbp, i, j, luma, chroma;
	bool intra = !c->p_slice || mb_type >= 5, i16 = false;
	int nc, tcnt;

	if (c->p_slice && mb_type >= 5)
		mb_type -= 5;
	memset(t, 0, 24);
	if (intra) {
		if (mb_type == 25)
			return -EOPNOTSUPP;	/* I_PCM would need its alignment re-done */
		if (mb_type > 25)
			return -EINVAL;
		if (mb_type == 0) {
			for (i = 0; i < 16; i++)
				if (!fmo_u(r, 1))
					fmo_u(r, 3);
		} else {
			i16 = true;
		}
		fmo_ue(r);	/* intra_chroma_pred_mode */
	} else {
		static const u8 nparts[4] = { 1, 2, 2, 4 };
		static const u8 nsub[4] = { 1, 2, 2, 4 };
		u32 sub[4] = { 0 };

		if (mb_type < 3) {
			if (c->num_ref > 1)
				for (i = 0; i < nparts[mb_type]; i++)
					fmo_te(r, c->num_ref - 1);
			for (i = 0; i < nparts[mb_type]; i++) {
				fmo_se(r);
				fmo_se(r);
			}
		} else {
			for (i = 0; i < 4; i++) {
				sub[i] = fmo_ue(r);
				if (sub[i] > 3)
					return -EINVAL;
			}
			if (c->num_ref > 1 && mb_type == 3)
				for (i = 0; i < 4; i++)
					fmo_te(r, c->num_ref - 1);
			for (i = 0; i < 4; i++)
				for (j = 0; j < nsub[sub[i]]; j++) {
					fmo_se(r);
					fmo_se(r);
				}
		}
	}
	if (i16) {
		luma = mb_type - 1 >= 12 ? 15 : 0;
		chroma = ((mb_type - 1) / 4) % 3;
	} else {
		u32 code = fmo_ue(r);

		if (code > 47)
			return -EINVAL;
		cbp = intra ? cbp_intra[code] : cbp_inter[code];
		luma = cbp & 15;
		chroma = cbp >> 4;
	}
	if (luma || chroma || i16) {
		s32 d = fmo_se(r);

		if (d < -26 || d > 25)
			return -EINVAL;
		*qp = (*qp + d + 52) % 52;
	}

	if (i16 && fmo_residual(r, fmo_nc(c, addr, 0, 0, 0), 16) < 0)
		return -EINVAL;
	for (i = 0; i < 16; i++) {
		/* blkIdx -> raster 4x4 position */
		int x = (i / 4 % 2) * 2 + i % 2, y = (i / 8) * 2 + (i / 2) % 2;

		if (!(luma & (1 << (i / 4))))
			continue;
		nc = fmo_nc(c, addr, 0, x, y);
		tcnt = fmo_residual(r, nc, i16 ? 15 : 16);
		if (tcnt < 0)
			return -EINVAL;
		t[y * 4 + x] = tcnt;
	}
	if (chroma)
		for (i = 0; i < 2; i++)
			if (fmo_residual(r, -1, 4) < 0)
				return -EINVAL;
	if (chroma == 2)
		for (i = 0; i < 2; i++)
			for (j = 0; j < 4; j++) {
				nc = fmo_nc(c, addr, i + 1, j % 2, j / 2);
				tcnt = fmo_residual(r, nc, 15);
				if (tcnt < 0)
					return -EINVAL;
				t[16 + i * 4 + j] = tcnt;
			}
	return r->err || r->pos > r->bits ? -EINVAL : 0;
}

static u32 fmo_next(struct fmo_ctx *c, u32 addr)
{
	u32 g = c->map[addr];

	while (++addr < c->size && c->map[addr] != g)
		;
	return addr;
}

/* Escapes an RBSP into a NAL unit after its header byte. */
static u32 fmo_escape(u8 *dst, const u8 *src, u32 n)
{
	u32 i, o = 0, z = 0;

	for (i = 0; i < n; i++) {
		if (z >= 2 && src[i] <= 3) {
			dst[o++] = 3;
			z = 0;
		}
		dst[o++] = src[i];
		z = src[i] ? 0 : z + 1;
	}
	return o;
}

int h264_fmo_split(const struct h264_fmo_params *fp, const u8 *nal, u32 n,
		   h264_fmo_emit_t emit, void *ctx)
{
	struct fmo_ctx c = { .fp = fp };
	struct fmo_br *r = &c.r;
	u8 *rbsp = NULL, *buf = NULL, *out;
	u32 i, j, k, rlen = 0, z = 0, first_mb, slice_type, nri, idr;
	u32 p_after_first, p_qp, p_after_qp, p_data, cap, nruns = 0;
	s32 qp, slice_qp_delta;
	int ret = -EINVAL;

	if (n < 2 || fp->cabac || fp->transform_8x8 || !fp->frame_mbs_only || fp->num_groups < 2)
		return -EOPNOTSUPP;
	nri = (nal[0] >> 5) & 3;
	idr = (nal[0] & 0x1f) == 5;
	c.size = fp->mb_w * fp->mb_h;
	cap = 2 * n + 64;

	/* one allocation: RBSP, map, order, block counts, records, output */
	{
		size_t o_map = ALIGN(n, 8), o_ord = ALIGN(o_map + c.size, 8);
		size_t o_tc = o_ord + c.size * sizeof(u32), o_mb = ALIGN(o_tc + c.size * 24, 8);
		size_t o_out = o_mb + c.size * sizeof(struct fmo_mb);

		/* the RBSP of one run, then its escaped NAL unit */
		buf = kvzalloc(o_out + cap + cap * 3 / 2 + 8, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
		rbsp = buf;
		c.map = buf + o_map;
		c.order = (u32 *)(buf + o_ord);
		c.tc = buf + o_tc;
		c.mb = (struct fmo_mb *)(buf + o_mb);
		out = buf + o_out;
	}

	for (i = 1; i < n; i++) {
		if (z >= 2 && nal[i] == 3) {
			z = 0;
			continue;
		}
		rbsp[rlen++] = nal[i];
		z = nal[i] ? 0 : z + 1;
	}
	while (rlen && !rbsp[rlen - 1])
		rlen--;
	if (!rlen)
		goto out;
	r->b = rbsp;
	r->bits = rlen * 8 - 1 - __builtin_ctz(rbsp[rlen - 1]);	/* the stop bit */

	ret = fmo_make_map(fp, c.map);
	if (ret)
		goto out;
	ret = -EINVAL;

	/* slice_header(), keeping the positions to rewrite */
	first_mb = fmo_ue(r);
	p_after_first = r->pos;
	slice_type = fmo_ue(r) % 5;
	if (slice_type != 0 && slice_type != 2) {
		ret = -EOPNOTSUPP;	/* B, SP and SI */
		goto out;
	}
	c.p_slice = slice_type == 0;
	fmo_ue(r);		/* pic_parameter_set_id */
	fmo_u(r, fp->log2_max_frame_num);
	if (idr)
		fmo_ue(r);
	if (fp->poc_type == 0) {
		fmo_u(r, fp->log2_max_poc_lsb);
		if (fp->bottom_field_pic_order)
			fmo_se(r);
	} else if (fp->poc_type == 1 && !fp->delta_pic_order_always_zero) {
		fmo_se(r);
		if (fp->bottom_field_pic_order)
			fmo_se(r);
	}
	if (fp->redundant_pic_cnt && fmo_ue(r)) {
		ret = -EOPNOTSUPP;	/* redundant pictures are dropped elsewhere */
		goto out;
	}
	c.num_ref = fp->num_ref_idx_def;
	if (c.p_slice) {
		if (fmo_u(r, 1))
			c.num_ref = fmo_ue(r) + 1;
		if (fmo_u(r, 1)) {
			u32 idc;

			for (i = 0; i < 64 && (idc = fmo_ue(r)) != 3; i++) {
				if (idc > 5)
					goto out;
				fmo_ue(r);
			}
		}
		if (fp->weighted_pred) {
			ret = -EOPNOTSUPP;
			goto out;
		}
	}
	if (nri) {
		if (idr) {
			fmo_u(r, 2);
		} else if (fmo_u(r, 1)) {
			u32 op;

			for (i = 0; i < 66 && (op = fmo_ue(r)) != 0; i++) {
				if (op > 6)
					goto out;
				if (op == 1 || op == 3)
					fmo_ue(r);
				if (op == 2 || op == 3 || op == 4 || op == 6)
					fmo_ue(r);
			}
		}
	}
	p_qp = r->pos;
	slice_qp_delta = fmo_se(r);
	p_after_qp = r->pos;
	if (fp->deblock_ctrl && fmo_ue(r) != 1) {
		fmo_se(r);
		fmo_se(r);
	}
	p_data = r->pos;
	if (r->err || first_mb >= c.size)
		goto out;

	/* slice_data(): every macroblock's bits and starting QP */
	qp = fp->pic_init_qp + slice_qp_delta;
	{
		u32 addr = first_mb;
		bool more = true;

		while (more) {
			if (c.p_slice) {
				u32 skip = fmo_ue(r);

				for (i = 0; i < skip; i++) {
					if (addr >= c.size || c.nmb >= c.size)
						goto out;
					c.mb[c.nmb] = (struct fmo_mb){ addr, 0, 0, qp, true };
					c.order[addr] = ++c.nmb;
					memset(c.tc + addr * 24, 0, 24);
					addr = fmo_next(&c, addr);
				}
				if (skip && r->pos >= r->bits)
					break;
			}
			if (addr >= c.size || c.nmb >= c.size || r->err)
				goto out;
			c.mb[c.nmb] = (struct fmo_mb){ addr, r->pos, 0, qp, false };
			c.order[addr] = ++c.nmb;
			ret = fmo_macroblock(&c, addr, &qp);
			if (ret)
				goto out;
			ret = -EINVAL;
			c.mb[c.nmb - 1].end = r->pos;
			addr = fmo_next(&c, addr);
			more = r->pos < r->bits;
		}
	}
	if (r->pos != r->bits)
		goto out;

	/* runs, and the exactness check: a same-slice neighbour must be in the same run */
	for (i = 0; i < c.nmb; i++) {
		u32 a = c.mb[i].addr, w = fp->mb_w, run_start = i;
		s32 nb[4] = { a % w ? (s32)a - 1 : -1, (s32)a - (s32)w,
			      (a + 1) % w ? (s32)a - (s32)w + 1 : -1, a % w ? (s32)a - (s32)w - 1 : -1 };

		while (run_start && c.mb[run_start - 1].addr + 1 == c.mb[run_start].addr)
			run_start--;
		for (k = 0; k < 4; k++) {
			u32 o;

			if (nb[k] < 0 || !(o = c.order[nb[k]]))
				continue;
			if (o - 1 < run_start) {
				ret = -EOPNOTSUPP;	/* would need a neighbour across a cut */
				goto out;
			}
		}
	}

	for (i = 0; i < c.nmb; i = j) {
		struct fmo_bw w = { .b = out, .cap = cap };
		u32 lead = 0, trail = 0, fc = 0, lc = 0, len;
		bool coded = false;

		for (j = i + 1; j < c.nmb && c.mb[j].addr == c.mb[j - 1].addr + 1; j++)
			;
		for (k = i; k < j; k++) {
			if (c.mb[k].skipped) {
				if (coded)
					trail++;
				else
					lead++;
				continue;
			}
			if (!coded)
				fc = k;
			coded = true;
			lc = k;
			trail = 0;
		}
		memset(out, 0, cap);
		fmo_put_ue(&w, c.mb[i].addr);
		fmo_copy(&w, r, p_after_first, p_qp);
		fmo_put_se(&w, (coded ? c.mb[fc].qp_prev : c.mb[i].qp_prev) - fp->pic_init_qp);
		fmo_copy(&w, r, p_after_qp, p_data);
		if (c.p_slice)
			fmo_put_ue(&w, lead);
		if (coded) {
			fmo_copy(&w, r, c.mb[fc].start, c.mb[lc].end);
			if (c.p_slice && trail)
				fmo_put_ue(&w, trail);
		}
		fmo_put(&w, 1, 1);
		if (w.err)
			goto out;
		len = (w.pos + 7) / 8;
		{
			u8 *dst = out + cap;

			dst[0] = nal[0];
			ret = emit(ctx, dst, 1 + fmo_escape(dst + 1, out, len), c.mb[i].addr);
			if (ret)
				goto out;
			ret = -EINVAL;
		}
		nruns++;
	}
	ret = nruns;
out:
	kvfree(buf);
	return ret;
}
