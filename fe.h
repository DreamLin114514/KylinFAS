/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _KYLIN_FE_H
#define _KYLIN_FE_H

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/hrtimer.h>
#include <linux/list.h>
#include <linux/ktime.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uprobes.h>
#include <linux/slab.h>
#include <linux/math64.h>

#define FE_TARGET_MAX 48
#define FE_WS_CAP 8
#define FE_WM_CAP 32
#define FE_WL_CAP 128
#define FE_RING_TOTAL (FE_WS_CAP + FE_WM_CAP + FE_WL_CAP)
#define FE_SCORE_CEIL 1000
#define FE_HIT_NUM 115
#define FE_HIT_DEN 100
#define FE_MIN_FRAME_US 1000
#define FE_PAUSE_US_MIN 70000
#define FE_P_DEADBAND 50 /* normalized gap error, permille */
#define FE_MISS_ERR 150 /* match the 1.15T health-score hit band */
#define FE_BOOST_NS 200000000ULL
#define FE_UTIL_TOP 896u
#define FE_FRONT_REFRESH_NS 300000000LL
#define FE_ACTIVE_TIMEOUT_NS 3000000000LL
#define FE_GUARD_MIN_NS 100000000LL
#define FE_GUARD_MULT 3
#define FE_PROBE_RETRY_JF (7 * HZ)
#define FE_ACT_PAUSE 1
#define FE_ACT_RELEASE 2
#define FE_ACT_TARGET 3
#define FE_ACT_P 4

struct fe_ring {
	u32 *v;
	u16 cap, head, n;
};

static inline void fe_ring_setup(struct fe_ring *r, u32 *base, u32 cap)
{
	r->v = base;
	r->cap = cap;
	r->head = 0;
	r->n = 0;
}

struct task_struct;
struct pid;

struct fe_frame_node {
	struct pid *session_pid;
	u64 surf, ts;
	u32 tgid;
	struct work_struct work;
};

struct fe_target {
	struct list_head list;
	u64 surf, last_ts, hit_ns, votes;
	u32 tgid;
	u8 active;
	u32 ring_v[FE_RING_TOTAL];
	struct fe_ring ws, wm, wl;
	u32 seq, fps;
	u64 util_boost_until_ns;
	bool util_boost_armed;
	u32 util_min;
	s32 p_err_permille;
	u32 auto_seq;
	u8 auto_arm, auto_pick;
	u8 auto_locked;
	u8 fast_streak;
	u64 slow_since_ns;
	u32 relock_seq;
	u8 bad_streak, good_streak;
	u64 frames, decisions;
};

struct fe_trace_entry {
	u64 ts;
	s32 error_permille;
	u32 util_min;
	u8 act;
};

extern struct mutex fe_lock;
extern struct list_head fe_targets;
extern struct workqueue_struct *fe_wq;
extern u8 fe_enabled, fe_uclamp_en;
extern u32 fe_target_fps_cfg, fe_floor_cap;
extern s32 fe_p_kp;
extern u8 fe_freq_en;
extern u32 fe_freq_kp, fe_freq_window_steps, fe_freq_headroom;
int fe_qos_init(void);
void fe_qos_exit(void);
void fe_qos_step(s32 error_permille, s32 frame_error_permille,
		 bool long_healthy, bool control_ready);
void fe_qos_release(void);
void fe_qos_status(struct seq_file *m);
extern int fe_front_req, fe_front_cur;
extern struct hrtimer fe_watchdog;
extern struct work_struct fe_watchdog_work;
extern struct delayed_work fe_probe_dwork;
extern struct fe_target *fe_watchdog_tgt;
extern u64 fe_watchdog_ts;
extern atomic64_t fe_st_events, fe_st_drops, fe_st_applies;
extern atomic64_t fe_st_releases, fe_st_timeouts, fe_st_switches;
extern atomic64_t fe_st_attempts, fe_st_failures;

void fe_trace_add(s32 error_permille, u8 act, u32 util_min);
struct fe_target *fe_find_target(u32 tgid, u64 surf);
void fe_free_all_targets(void);
bool fe_frame_report(struct pid *session_pid, u32 tgid, u64 surf, u64 ts_ns);
struct task_struct *fe_session_task(void);
void fe_ring_push(struct fe_ring *r, u32 v);
void fe_ring_clear(struct fe_ring *r);
u32 fe_ring_quantile(const struct fe_ring *r, u32 permille);
s32 fe_score_of(const struct fe_ring *wm, u32 target_us);
bool fe_eval_auto(struct fe_target *t);
u32 fe_window_major_fps(const struct fe_ring *wm);
u32 fe_target_frame_us(u32 fps);
void fe_state_on_frame(struct fe_target *t, u64 frame_us, u64 now_ns);
void fe_state_pause(struct fe_target *t, u64 now_ns);
void fe_state_reset(struct fe_target *t);
void fe_state_retarget(struct fe_target *t);
void fe_target_status(struct seq_file *m, const struct fe_target *t);
void fe_uclamp_sync(u32 util_min);
void fe_uclamp_status(struct seq_file *m);
void fe_uclamp_release_all(void);
void fe_uclamp_policy_runtime(const struct cpumask *cpus,
			      u64 *runtime_ns, u32 *util, int *top_cpu);
int fe_session_tgid(void);
void fe_probe_work_fn(struct work_struct *work);
void fe_probe_teardown(void);
int fe_probe_status(struct seq_file *m);
#endif
