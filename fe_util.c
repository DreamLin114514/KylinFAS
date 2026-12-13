// SPDX-License-Identifier: GPL-2.0
/*
 * fe_util.c - capacity headroom ceiling.
 *
 * Frame health alone cannot tell "the game is fine at 1.8 GHz" from
 * "the game is fine but running at 2.6 GHz for nothing".  While the
 * frames stay healthy this loop narrows the cluster ceiling toward
 * the frequency the cluster's own runnable load implies: the floor
 * percentage of the ceiling is always kept, the rest is granted in
 * proportion to the scheduler's per-cpu runnable utilization - the
 * same load signal the mainline schedutil governor maps to
 * frequency, here expressed as a window constraint instead of a
 * target.  Any frame distress releases the cap instantly - the
 * frame side always wins.
 */
#include "fe.h"

#define FE_UTIL_SAMPLE_NS	1000000000LL	/* sampling period */

u32 fe_util_floor;	/* capacity-cap floor in percent, 0 = off (default) */

/*
 * Per-frame decision (cheap; the cluster sample and application are
 * 1s-gated inside fe_qos).  score is the main-window health of the
 * current frame.
 */
void fe_util_update(struct fe_target *t, s32 score, bool miss, u64 now)
{
	bool distress;

	if (!READ_ONCE(fe_util_floor)) {
		if (t->util_on) {
			t->util_on = 0;
			fe_qos_util_release();
		}
		return;
	}

	/*
	 * Release on real distress only: a miss, thermal ownership or a
	 * bad score.  The gray zone (600..850) keeps the current cap -
	 * releasing there would flap the request on score jitter around
	 * the good line.
	 */
	distress = fe_thermal_mode() || miss || score < FE_SCORE_BAD;

	if (distress) {
		if (t->util_on) {
			t->util_on = 0;
			fe_qos_util_release();
			fe_trace_add(-1, FE_ACT_UTIL, 0);
			pr_debug("fe: capacity cap released (score=%d miss=%d)\n",
				 score, miss);
		}
		return;
	}

	/* reapply at most once per sampling period while healthy */
	if (t->util_on && now - t->util_apply_ns < FE_UTIL_SAMPLE_NS)
		return;

	t->util_apply_ns = now;
	fe_qos_capacity_poll(READ_ONCE(fe_util_floor));
	if (!t->util_on) {
		t->util_on = 1;
		fe_trace_add(-1, FE_ACT_UTIL, 1);
		pr_debug("fe: capacity cap applied\n");
	}
}

void fe_util_status(struct seq_file *m)
{
	seq_printf(m, "cap floor=%u%% rq=%u/%u permille cap=%u/%u khz\n",
		   READ_ONCE(fe_util_floor),
		   fe_qos_rq_util_pm(0), fe_qos_rq_util_pm(1),
		   fe_qos_util_cap_khz(0), fe_qos_util_cap_khz(1));
	seq_printf(m, "p gain=%u khz/ms p_cap=%u/%u khz\n",
		   READ_ONCE(fe_p_gain),
		   fe_qos_p_cap_of(0), fe_qos_p_cap_of(1));
	fe_uclamp_status(m);
}
