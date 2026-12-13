// SPDX-License-Identifier: GPL-2.0
/*
 * Frame-gap proportional controller - the decision stage mapping
 * frame error onto control targets, the counterpart of the controller
 * stages inside the MI FEAS/perfmgr and OPLUS GEAS closed loops. All
 * callers hold fe_lock.
 */
#include "fe.h"

/* Util units per 100% positive frame-gap error; capacity scale is 1024. */
s32 fe_p_kp = 1024;

#define FE_RISE_STREAK	2
#define FE_HEALTHY_STREAK	16
#define FE_HEALTHY_SCORE	700
/* Auto-relock: higher-majority checkpoints before a fast relock and
 * the dwell time a lower majority must persist before one. */
#define FE_RELOCK_FAST		2
#define FE_RELOCK_SLOW_NS	5000000000ULL

static u32 fe_error_util(s32 error)
{
	u32 kp = READ_ONCE(fe_p_kp);

	if (error <= FE_MISS_ERR || !kp)
		return 0;
	return min_t(u64, div_u64((u64)(error - FE_P_DEADBAND) * kp,
				 1000), READ_ONCE(fe_floor_cap));
}

static void fe_apply(struct fe_target *t, u32 util, u8 act)
{
	util = min(util, READ_ONCE(fe_floor_cap));
	if (t->util_min != util) {
		t->util_min = util;
		t->decisions++;
		if (util)
			atomic64_inc(&fe_st_applies);
		else
			atomic64_inc(&fe_st_releases);
		fe_trace_add(t->p_err_permille, act, util);
	}
	/* Also refresh the task set when the requested util stays constant. */
	fe_uclamp_sync(util);
}

void fe_state_retarget(struct fe_target *t)
{
	fe_ring_clear(&t->ws);
	fe_ring_clear(&t->wm);
	fe_ring_clear(&t->wl);
	t->seq = 0;
	t->p_err_permille = 0;
	t->auto_seq = 0;
	t->auto_arm = 0;
	t->auto_pick = 0;
	t->bad_streak = 0;
	t->good_streak = 0;
	t->util_boost_until_ns = 0;
	t->util_boost_armed = true;
	/* auto_locked survives retargets: it marks "fps was resolved by
	 * the auto vote" and is cleared only by an explicit write. */
	t->fast_streak = 0;
	t->slow_since_ns = 0;
	t->relock_seq = 0;
	if (t->active) {
		fe_qos_release();
		fe_apply(t, 0, FE_ACT_RELEASE);
	} else
		t->util_min = 0;
}

void fe_state_reset(struct fe_target *t)
{
	fe_state_retarget(t);
	t->fps = READ_ONCE(fe_target_fps_cfg);
}

void fe_state_pause(struct fe_target *t, u64 now)
{
	if (!t->active)
		return;
	fe_apply(t, 0, FE_ACT_PAUSE);
	fe_state_retarget(t);
}

static void fe_relock(struct fe_target *t, u32 fps)
{
	fe_state_retarget(t);
	t->fps = fps;
	fe_trace_add(0, FE_ACT_TARGET, 0);
}

/*
 * Auto-locked gears follow scene changes (loading screens run at a
 * different rate than gameplay). A sustained majority at a higher
 * bucket can only be a wrong target - gameplay never outruns its
 * budget - so relock after two checkpoints. A lower majority may be
 * plain jank, so it must dwell before relocking.
 */
static void fe_relock_check(struct fe_target *t, u64 now)
{
	u32 major;

	if (!t->auto_locked || !t->fps)
		return;
	if (t->seq - t->relock_seq < t->wm.cap)
		return;
	t->relock_seq = t->seq;

	major = fe_window_major_fps(&t->wm);
	if (!major)
		return;

	if (major > t->fps) {
		if (++t->fast_streak >= FE_RELOCK_FAST)
			fe_relock(t, major);
		return;
	}
	t->fast_streak = 0;
	if (major < t->fps) {
		if (!t->slow_since_ns)
			t->slow_since_ns = now;
		else if (now - t->slow_since_ns >= FE_RELOCK_SLOW_NS)
			fe_relock(t, major);
		return;
	}
	t->slow_since_ns = 0;
}

void fe_state_on_frame(struct fe_target *t, u64 frame_us, u64 now)
{
	u32 target_us, short_us, desired, util;
	s32 err, short_err = 0;
	bool short_valid = false, long_healthy = false;

	fe_ring_push(&t->ws, frame_us);
	fe_ring_push(&t->wm, frame_us);
	fe_ring_push(&t->wl, frame_us);
	t->seq++;

	/* Locked auto gears track scene changes before any control runs;
	 * a relock clears the windows so the frame below starts fresh. */
	fe_relock_check(t, now);

	if (!t->fps) {
		if (fe_eval_auto(t)) {
			fe_state_retarget(t);
			fe_trace_add(0, FE_ACT_TARGET, 0);
		}
		return;
	}

	target_us = fe_target_frame_us(t->fps);
	if (!target_us)
		return;

	/* Queue cadence is feedback, not an estimate of CPU execution time. */
	err = div_s64(((s64)frame_us - target_us) * 1000, target_us);
	t->p_err_permille = err;

	/* Fast path: require repeated misses in the short window before rising. */
	if (t->ws.n == t->ws.cap) {
		short_us = fe_ring_quantile(&t->ws, 750);
		short_err = div_s64(((s64)short_us - target_us) * 1000,
				    target_us);
		short_valid = true;
		if (short_err > FE_MISS_ERR) {
			if (t->bad_streak < 255)
				t->bad_streak++;
		} else {
			t->bad_streak = 0;
		}

		desired = fe_error_util(short_err);
		if (t->bad_streak >= FE_RISE_STREAK && desired) {
			if (t->util_boost_armed) {
				t->util_boost_until_ns = now + FE_BOOST_NS;
				t->util_boost_armed = false;
			}
			if (now < t->util_boost_until_ns && desired > t->util_min) {
				/* Raise quickly, but avoid a full-cap jump on one outlier. */
				util = max(desired, t->util_min + max(t->util_min / 2, 32u));
				fe_apply(t, min(util, READ_ONCE(fe_floor_cap)), FE_ACT_P);
			}
		}
	}

	/* Recovery needs both the long history and the recent cadence. */
	if (t->wl.n == t->wl.cap) {
		long_healthy = short_valid && short_err <= FE_P_DEADBAND &&
			fe_score_of(&t->wl, target_us) >= FE_HEALTHY_SCORE;
		if (long_healthy) {
			if (t->good_streak < 255)
				t->good_streak++;
		} else {
			t->good_streak = 0;
		}
	} else {
		t->good_streak = 0;
	}

	if (t->good_streak >= FE_HEALTHY_STREAK)
		t->util_boost_armed = true;

	/* A recovered or stale miss must not leave a task floor behind. */
	if (t->util_min && (now >= t->util_boost_until_ns ||
			   t->good_streak >= FE_HEALTHY_STREAK)) {
		t->util_boost_until_ns = 0;
		fe_apply(t, 0, FE_ACT_RELEASE);
		t->good_streak = 0;
	}

	fe_uclamp_sync(t->util_min);

	fe_qos_step(short_err, err, long_healthy, short_valid);
}

void fe_target_status(struct seq_file *m, const struct fe_target *t)
{
	u32 target_us = t->fps ? fe_target_frame_us(t->fps) : 0;

	seq_printf(m, "tgid=%u surf=0x%llx active=%u frames=%llu fps=%u\n",
		   t->tgid, t->surf, t->active, t->frames, t->fps);
	seq_printf(m, "  util_min=%u error_permille=%d kp=%d T=%uus seq=%u\n",
		   t->util_min, t->p_err_permille, READ_ONCE(fe_p_kp),
		   target_us, t->seq);
	seq_printf(m, "  util_boost_armed=%u util_boost_until_ns=%llu\n",
		   t->util_boost_armed, t->util_boost_until_ns);
	seq_printf(m, "  win s=%u/%u m=%u/%u l=%u/%u p50=%u p95=%u\n",
		   t->ws.n, t->ws.cap, t->wm.n, t->wm.cap,
		   t->wl.n, t->wl.cap, fe_ring_quantile(&t->wm, 500),
		   fe_ring_quantile(&t->wm, 950));
}
