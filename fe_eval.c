// SPDX-License-Identifier: GPL-2.0
/*
 * fe_eval.c - sliding windows, quantiles and the health score.
 *
 * The measurement stage every frame-aware loop in the FEAS/GEAS
 * family runs before committing a control step: frame windows, gear
 * voting, quality scoring. Every frame time is pushed into three FIFO
 * rings (short/main/long). The main ring yields hit ratio, p50 and
 * p95; those combine into a 0..1000 health score. The long ring
 * drives the step-down trend and the short ring gates the ramp-up
 * entry. When no target frame rate is configured, the main window
 * majority vote resolves one.
 */
#include "fe.h"

/* calibrated target frame times in microseconds for common rates */
static const struct {
	u32 fps;
	u32 us;
} fe_frame_time_tbl[] = {
	{  30, 33367 },
	{  45, 22234 },
	{  60, 16680 },
	{  72, 13872 },
	{  90, 11110 },
	{ 120,  8340 },
	{ 144,  6927 },
	{ 165,  6044 },
};

/* auto mode candidates and the tolerance band used to bucket frames */
static const u32 fe_fps_steps[] = { 30, 45, 60, 72, 90, 120, 144, 165 };
#define FE_FPS_STEPS		ARRAY_SIZE(fe_fps_steps)
#define FE_AUTO_VOTE_NUM	3	/* bucket hit: fps within +-1/8 */
#define FE_AUTO_VOTE_DEN	8
#define FE_AUTO_MAJ_NUM		3	/* majority: >= 3/4 of window */
#define FE_AUTO_MAJ_DEN		4

u32 fe_target_frame_us(u32 fps)
{
	unsigned int i;

	if (!fps)
		return 0;

	for (i = 0; i < ARRAY_SIZE(fe_frame_time_tbl); i++) {
		if (fe_frame_time_tbl[i].fps == fps)
			return fe_frame_time_tbl[i].us;
	}
	return (u32)div_u64(1000000ULL, fps);
}

void fe_ring_push(struct fe_ring *r, u32 v)
{
	r->v[r->head] = v;
	if (++r->head >= r->cap)
		r->head = 0;
	if (r->n < r->cap)
		r->n++;
}

void fe_ring_clear(struct fe_ring *r)
{
	r->head = 0;
	r->n = 0;
}

/* drain the ring in FIFO order into out[], returning the sample count */
static u32 fe_ring_collect(const struct fe_ring *r, u32 *out)
{
	u32 start = ((u32)r->head + r->cap - r->n) % r->cap;
	u32 i;

	for (i = 0; i < r->n; i++)
		out[i] = r->v[(start + i) % r->cap];
	return r->n;
}

static u32 fe_ring_sorted(const struct fe_ring *r, u32 *tmp)
{
	u32 n = fe_ring_collect(r, tmp);
	u32 i, j;

	for (i = 1; i < n; i++) {
		u32 key = tmp[i];

		j = i;
		while (j && tmp[j - 1] > key) {
			tmp[j] = tmp[j - 1];
			j--;
		}
		tmp[j] = key;
	}
	return n;
}

static u32 fe_sorted_pick(u32 n, u32 permille)
{
	u32 idx = (u32)div_u64((u64)n * permille + 999, 1000);

	if (idx < 1)
		idx = 1;
	if (idx > n)
		idx = n;
	return idx - 1;
}

u32 fe_ring_quantile(const struct fe_ring *r, u32 permille)
{
	u32 tmp[FE_WL_CAP];

	if (!r->n)
		return 0;

	fe_ring_sorted(r, tmp);
	return tmp[fe_sorted_pick(r->n, permille)];
}

static u32 fe_hit_threshold(u32 target_us)
{
	return (u32)div_u64((u64)target_us * FE_HIT_NUM, FE_HIT_DEN);
}

/*
 * Health score of a filled window against a target frame time.
 *   600 x hit ratio (frames at or below 1.15 x T)
 * + 250 x tightness  (p50 close to or below T scores full, 1.5 x T zero)
 * + 150 x evenness   (1 - (p95 - p50) / p50, clamped to [0, 1])
 * Returns -1 while the window is still filling.
 */
s32 fe_score_of(const struct fe_ring *wm, u32 target_us)
{
	u32 tmp[FE_WL_CAP];
	u32 n, i, hits = 0, p50, p95, tight_q, hum, score;
	u32 thr = fe_hit_threshold(target_us);

	n = fe_ring_sorted(wm, tmp);
	if (n < FE_WM_CAP / 2)
		return -1;

	for (i = 0; i < n; i++) {
		if (tmp[i] <= thr)
			hits++;
	}

	p50 = tmp[fe_sorted_pick(n, 500)];
	p95 = tmp[fe_sorted_pick(n, 950)];

	/* tightness: p50/T clamped to [1.0, 1.5], mapped onto 0..250 */
	tight_q = (u32)div_u64((u64)p50 * 10, target_us);
	tight_q = clamp_t(u32, tight_q, 10, 15);

	/* evenness: relative spread clamped to [0, 1] */
	hum = p50 ? (u32)div_u64((u64)(p95 - p50) * 1000, p50) : 1000;
	hum = min_t(u32, hum, 1000);

	score = 600 * hits / n;
	score += 50 * (15 - tight_q);
	score += 150 * (1000 - hum) / 1000;

	return (s32)clamp_t(u32, score, 0, FE_SCORE_CEIL);
}

/*
 * Majority gear of the filled main window: the fps bucket holding at
 * least 3/4 of the frames, or 0 when no gear dominates (mixed or
 * still-filling window).
 */
u32 fe_window_major_fps(const struct fe_ring *wm)
{
	u32 tmp[FE_WM_CAP];
	u32 counts[FE_FPS_STEPS];
	u32 n, i, j, best = 0, bestn = 0;

	memset(counts, 0, sizeof(counts));
	n = fe_ring_collect(wm, tmp);
	if (n < FE_WM_CAP / 2)
		return 0;
	for (i = 0; i < n; i++) {
		u32 fps = (u32)div_u64(1000000ULL, max(tmp[i], 1u));

		for (j = 0; j < FE_FPS_STEPS; j++) {
			u32 want = fe_fps_steps[j];
			u32 lo = want - want / FE_AUTO_VOTE_DEN;
			u32 hi = want + want / FE_AUTO_VOTE_DEN;

			if (fps >= lo && fps <= hi) {
				counts[j]++;
				break;
			}
		}
	}
	for (j = 0; j < FE_FPS_STEPS; j++) {
		if (counts[j] > bestn) {
			bestn = counts[j];
			best = j;
		}
	}
	if (bestn * FE_AUTO_MAJ_DEN < n * FE_AUTO_MAJ_NUM)
		return 0;
	return fe_fps_steps[best];
}

/*
 * Resolve auto FPS from independent main-window batches. A candidate must
 * win two consecutive batches; sliding-window overlap cannot confirm it.
 */
bool fe_eval_auto(struct fe_target *t)
{
	u32 major;

	if (t->seq < t->wm.cap || t->seq - t->auto_seq < t->wm.cap)
		return false;
	t->auto_seq = t->seq;

	major = fe_window_major_fps(&t->wm);
	if (!major) {
		t->auto_arm = 0;
		t->auto_pick = 0;
		return false;
	}

	if (t->auto_arm && t->auto_pick == major) {
		t->fps = major;
		t->auto_locked = 1;
		t->auto_arm = 0;
		t->auto_pick = 0;
		return true;
	}

	t->auto_arm = 1;
	t->auto_pick = (u8)major;
	return false;
}
