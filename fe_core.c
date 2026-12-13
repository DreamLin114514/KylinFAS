// SPDX-License-Identifier: GPL-2.0
/*
 * fe_core.c - frame event pipeline, surface lifecycle and the
 * sysfs/proc control surface.
 *
 * This engine is a kernel-side frame-aware game scheduler of the same
 * family as the vendor closed loops - Xiaomi's FEAS/perfmgr frame
 * stack and the OPLUS GEAS multi-domain loop: render cadence rather
 * than raw load drives CPU frequency and task placement.
 *
 * Flow: the uprobe hands frame events to the engine workqueue; the
 * worker applies the explicit game session binding (userspace writes
 * the game process id to the game_pid node - the engine performs no
 * implicit detection, front-app resolution stays with userspace as in
 * those vendor stacks), keeps one elected primary surface of that
 * process and reduces frame gaps into the evaluation windows. The P
 * controller applies a per-task utilization floor by default; optional
 * CPUFreq QoS OPP windows and task floors are released when frames
 * pause.
 */
#include <linux/kobject.h>
#include <linux/sched.h>
#include <linux/threads.h>
#include <linux/pid_namespace.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include "fe.h"

static struct pid *fe_session_pid;

DEFINE_MUTEX(fe_lock);
LIST_HEAD(fe_targets);

struct workqueue_struct *fe_wq;
u8 fe_enabled;
u32 fe_target_fps_cfg;
int fe_front_req;
int fe_front_cur;
u32 fe_floor_cap = FE_UTIL_TOP;
/* Combine per-task utilization floors with policy-wide QoS control. */
u8 fe_uclamp_en = 1;
u8 fe_freq_en = 1;
u32 fe_freq_kp = 1024;
u32 fe_freq_window_steps = 2;
/* Permille headroom above the center OPP for the QoS MAX window. */
u32 fe_freq_headroom = 150;

/* bound session tgid for the boost helpers, 0 = no session */
int fe_session_tgid(void)
{
	return READ_ONCE(fe_front_cur);
}

/* Caller holds fe_lock and must put the returned task reference. */
struct task_struct *fe_session_task(void)
{
	lockdep_assert_held(&fe_lock);
	return fe_session_pid ? get_pid_task(fe_session_pid, PIDTYPE_TGID) : NULL;
}

struct hrtimer fe_watchdog;
struct work_struct fe_watchdog_work;
struct delayed_work fe_probe_dwork;
struct fe_target *fe_watchdog_tgt;
u64 fe_watchdog_ts;

atomic64_t fe_st_events = ATOMIC64_INIT(0);
atomic64_t fe_st_drops = ATOMIC64_INIT(0);
atomic64_t fe_st_applies = ATOMIC64_INIT(0);
atomic64_t fe_st_releases = ATOMIC64_INIT(0);
atomic64_t fe_st_timeouts = ATOMIC64_INIT(0);
atomic64_t fe_st_switches = ATOMIC64_INIT(0);
atomic64_t fe_st_attempts = ATOMIC64_INIT(0);
atomic64_t fe_st_failures = ATOMIC64_INIT(0);

static DEFINE_MUTEX(fe_cfg_lock);	/* start/stop + config writes */
static u64 fe_session_start_ns;

#define FE_TRACE_MAX		128

/* decision trace ring */
static struct fe_trace_entry fe_trace_ring[FE_TRACE_MAX];
static u32 fe_trace_head;
static u32 fe_trace_n;

static struct kobject *fe_kobj;
static struct proc_dir_entry *fe_proc_dir;

static void fe_frame_work(struct work_struct *w);

void fe_trace_add(s32 error_permille, u8 act, u32 util_min)
{
	struct fe_trace_entry *e;

	e = &fe_trace_ring[fe_trace_head];
	e->ts = ktime_get_ns();
	e->error_permille = error_permille;
	e->util_min = util_min;
	e->act = act;
	fe_trace_head = (fe_trace_head + 1) % FE_TRACE_MAX;
	if (fe_trace_n < FE_TRACE_MAX)
		fe_trace_n++;
}

struct fe_target *fe_find_target(u32 tgid, u64 surf)
{
	struct fe_target *t;

	list_for_each_entry(t, &fe_targets, list) {
		if (t->tgid == tgid && t->surf == surf)
			return t;
	}
	return NULL;
}

/*
 * Drop every tracked surface.  Callers hold fe_lock; the watchdog is
 * cancelled first so its snapshot can never reference a freed target.
 */
void fe_free_all_targets(void)
{
	struct fe_target *t, *tmp;

	hrtimer_cancel(&fe_watchdog);
	fe_watchdog_tgt = NULL;
	fe_uclamp_release_all();
	fe_qos_release();

	list_for_each_entry_safe(t, tmp, &fe_targets, list) {
		list_del(&t->list);
		kfree(t);
	}
}

/* ------------------------------------------------------------------ */
/* Frame event pipeline                                                */
/* ------------------------------------------------------------------ */
bool fe_frame_report(struct pid *session_pid, u32 tgid, u64 surf, u64 ts_ns)
{
	struct fe_frame_node *n;

	if (!READ_ONCE(fe_enabled) || !fe_wq)
		return false;

	n = kzalloc(sizeof(*n), GFP_ATOMIC);
	if (!n) {
		atomic64_inc(&fe_st_drops);
		return false;
	}

	INIT_WORK(&n->work, fe_frame_work);
	n->session_pid = get_pid(session_pid);
	n->tgid = tgid;
	n->surf = surf;
	n->ts = ts_ns;

	if (queue_work(fe_wq, &n->work))
		return true;
	put_pid(n->session_pid);
	kfree(n);
	return false;
}

/* elect the primary surface among the foreground process' surfaces */
static void fe_elect(struct fe_target *t, u64 ts)
{
	struct fe_target *pos, *active = NULL, *best = NULL;
	u64 best_votes = 0;

	list_for_each_entry(pos, &fe_targets, list) {
		if (pos->active) {
			active = pos;
			break;
		}
	}

	if (active && active != t && ts >= active->hit_ns &&
	    ts - active->hit_ns >= FE_ACTIVE_TIMEOUT_NS) {
		/* the previous primary went quiet: re-elect */
		fe_state_reset(active);
		active->active = 0;
		active = NULL;
	}

	if (!active) {
		list_for_each_entry(pos, &fe_targets, list) {
			if (READ_ONCE(fe_front_cur) > 0 &&
			    pos->tgid != (u32)READ_ONCE(fe_front_cur))
				continue;
			if (ts >= pos->hit_ns &&
			    ts - pos->hit_ns >= FE_ACTIVE_TIMEOUT_NS)
				continue;
			if (pos->votes > best_votes) {
				best_votes = pos->votes;
				best = pos;
			}
		}
		list_for_each_entry(pos, &fe_targets, list)
			pos->votes = 0;

		if (best && best != active) {
			best->active = 1;
			fe_state_reset(best);
			atomic64_inc(&fe_st_switches);
			pr_debug("fe: primary tgid=%u surf=0x%llx\n",
				 best->tgid, best->surf);
		}
	} else if (active == t) {
		active->hit_ns = ts;
	}
}

static struct fe_target *fe_target_create(u32 tgid, u64 surf, u64 ts)
{
	struct fe_target *t, *pos, *oldest = NULL;
	u32 count = 0;

	list_for_each_entry(pos, &fe_targets, list) {
		count++;
		if (!pos->active && ts >= pos->hit_ns &&
		    ts - pos->hit_ns >= FE_ACTIVE_TIMEOUT_NS &&
		    (!oldest || pos->hit_ns < oldest->hit_ns))
			oldest = pos;
	}
	if (count >= FE_TARGET_MAX) {
		if (!oldest) {
			atomic64_inc(&fe_st_drops);
			return NULL;
		}
		if (fe_watchdog_tgt == oldest) {
			hrtimer_cancel(&fe_watchdog);
			fe_watchdog_tgt = NULL;
		}
		list_del(&oldest->list);
		kfree(oldest);
	}

	t = kzalloc(sizeof(*t), GFP_KERNEL);
	if (!t) {
		atomic64_inc(&fe_st_drops);
		return NULL;
	}

	t->tgid = tgid;
	t->surf = surf;
	fe_ring_setup(&t->ws, &t->ring_v[0], FE_WS_CAP);
	fe_ring_setup(&t->wm, &t->ring_v[FE_WS_CAP], FE_WM_CAP);
	fe_ring_setup(&t->wl, &t->ring_v[FE_WS_CAP + FE_WM_CAP], FE_WL_CAP);
	fe_state_reset(t);
	list_add_tail(&t->list, &fe_targets);
	return t;
}

/*
 * Arm the watchdog: if no frame arrives before the deadline, the
 * surface went idle (app exited, queue stalled) and the window reopens.
 */
static void fe_watchdog_arm(struct fe_target *t, u64 ts)
{
	u64 span = t->fps ?
		   (u64)fe_target_frame_us(t->fps) * (FE_GUARD_MULT * 1000) :
		   200000000LL;

	fe_watchdog_tgt = t;
	fe_watchdog_ts = ts;
	hrtimer_start_range_ns(&fe_watchdog, ts + max_t(u64, span, FE_GUARD_MIN_NS),
			       0, HRTIMER_MODE_ABS);
}

static enum hrtimer_restart fe_watchdog_fn(struct hrtimer *hrt)
{
	if (READ_ONCE(fe_enabled) && fe_wq)
		queue_work(fe_wq, &fe_watchdog_work);
	return HRTIMER_NORESTART;
}

static void fe_watchdog_work_fn(struct work_struct *work)
{
	struct fe_target *t;

	mutex_lock(&fe_lock);
	t = fe_watchdog_tgt;
	if (READ_ONCE(fe_enabled) && t && t->active &&
	    t->last_ts == fe_watchdog_ts &&
	    ktime_get_ns() >= fe_watchdog_ts +
	    max_t(u64, t->fps ? (u64)fe_target_frame_us(t->fps) *
		  FE_GUARD_MULT * 1000 : 200000000ULL, FE_GUARD_MIN_NS)) {
		atomic64_inc(&fe_st_timeouts);
		pr_debug("fe: watchdog release tgid=%u surf=0x%llx\n",
			 t->tgid, t->surf);
		fe_state_pause(t, ktime_get_ns());
	}
	mutex_unlock(&fe_lock);
}

static void fe_frame_work(struct work_struct *w)
{
	struct fe_frame_node *node = container_of(w, struct fe_frame_node, work);
	struct fe_target *t;
	u32 tgid = node->tgid;
	u64 surf = node->surf;
	u64 ts = node->ts;

	if (!READ_ONCE(fe_enabled))
		goto out_free;

	mutex_lock(&fe_lock);

	if (!READ_ONCE(fe_enabled) || node->session_pid != fe_session_pid ||
	    ts < fe_session_start_ns) {
		mutex_unlock(&fe_lock);
		goto out_free;
	}

	/*
	 * Explicit session model: the engine tracks frames only for the
	 * process userspace bound through the game_pid node.  Without a
	 * binding the engine stays fully inert - no implicit detection,
	 * no election of background surfaces.
	 */
	if (fe_front_cur <= 0 || tgid != (u32)fe_front_cur) {
		mutex_unlock(&fe_lock);
		goto out_free;
	}

	t = fe_find_target(tgid, surf);
	if (!t)
		t = fe_target_create(tgid, surf, ts);
	if (!t) {
		mutex_unlock(&fe_lock);
		goto out_free;
	}

	if (ts <= t->hit_ns || ts <= t->last_ts) {
		mutex_unlock(&fe_lock);
		goto out_free;
	}

	t->votes++;
	t->hit_ns = ts;
	fe_elect(t, ts);

	if (t->active) {
		u64 prev = t->last_ts;

		t->last_ts = ts;
		t->frames++;

		if (prev && ts > prev) {
			u64 delta_us = (ts - prev) / 1000;
			u32 pause_us = FE_PAUSE_US_MIN;

			/* the pause line scales with the target rate */
			if (t->fps)
				pause_us = max_t(u32, pause_us,
						 fe_target_frame_us(t->fps) * 3);

			if (delta_us >= pause_us) {
				/* menu / loading gap: reopen the window */
				fe_state_pause(t, ts);
			} else if (delta_us >= FE_MIN_FRAME_US) {
				fe_state_on_frame(t, (u32)delta_us, ts);
			}
		}
		fe_watchdog_arm(t, ts);
	}

	mutex_unlock(&fe_lock);

out_free:
	put_pid(node->session_pid);
	kfree(node);
}

/* ------------------------------------------------------------------ */
/* Engine start / stop                                                 */
/* ------------------------------------------------------------------ */
/* Callers hold fe_cfg_lock. */
static void fe_engine_start(void)
{
	if (READ_ONCE(fe_enabled))
		return;

	mutex_lock(&fe_lock);
	fe_front_cur = fe_front_req;
	fe_session_start_ns = ktime_get_ns();
	WRITE_ONCE(fe_enabled, 1);
	mutex_unlock(&fe_lock);
	queue_delayed_work(system_unbound_wq, &fe_probe_dwork, 0);
}

static void fe_engine_stop(void)
{
	if (!READ_ONCE(fe_enabled))
		return;

	WRITE_ONCE(fe_enabled, 0);
	cancel_delayed_work_sync(&fe_probe_dwork);
	fe_probe_teardown();
	hrtimer_cancel(&fe_watchdog);
	flush_workqueue(fe_wq);
	mutex_lock(&fe_lock);
	fe_free_all_targets();
	fe_front_cur = 0;
	mutex_unlock(&fe_lock);
}

/* ------------------------------------------------------------------ */
/* sysfs: /sys/kernel/kylin_fas/                                       */
/* ------------------------------------------------------------------ */
static ssize_t enable_show(struct kobject *kobj, struct kobj_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(fe_enabled));
}

static ssize_t enable_store(struct kobject *kobj, struct kobj_attribute *attr,
			    const char *buf, size_t count)
{
	int v, ret;

	ret = kstrtoint(buf, 0, &v);
	if (ret)
		return ret;

	if (v != 0 && v != 1)
		return -EINVAL;
	mutex_lock(&fe_cfg_lock);
	if (v)
		fe_engine_start();
	else
		fe_engine_stop();
	mutex_unlock(&fe_cfg_lock);
	return count;
}

static ssize_t target_fps_show(struct kobject *kobj, struct kobj_attribute *attr,
			       char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_target_fps_cfg));
}

static ssize_t target_fps_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	u32 v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	if (v && (v < 24 || v > 144))
		return -EINVAL;

	mutex_lock(&fe_cfg_lock);
	WRITE_ONCE(fe_target_fps_cfg, v);
	if (READ_ONCE(fe_enabled)) {
		struct fe_target *t;

		mutex_lock(&fe_lock);
		list_for_each_entry(t, &fe_targets, list) {
			t->fps = v;
			/* An explicit write overrides the auto gear, and an
			 * explicit 0 re-arms the vote from scratch. */
			t->auto_locked = 0;
			fe_state_retarget(t);
		}
		mutex_unlock(&fe_lock);
	}
	mutex_unlock(&fe_cfg_lock);
	return count;
}

static ssize_t game_pid_show(struct kobject *kobj, struct kobj_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "%d %u\n", READ_ONCE(fe_front_req),
			  READ_ONCE(fe_target_fps_cfg));
}

/*
 * Explicit game session binding: "<tgid> [fps]".
 *   tgid > 0 - track only this process (auto-starts the engine);
 *   optional fps fixes the target rate (0 keeps the current setting);
 *   tgid 0 ends the session: targets dropped, floors released, the
 *   engine stays armed for the next binding.
 * Userspace detects the game package process and writes here; the
 * engine performs no implicit game detection on its own.
 */
static ssize_t game_pid_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	unsigned int tgid = 0, fps = 0;
	struct pid *pid = NULL, *old;
	struct task_struct *task;
	struct fe_target *t;
	int matched;

	matched = sscanf(buf, "%u %u", &tgid, &fps);
	if (matched < 1 || tgid >= PID_MAX_LIMIT ||
	    (tgid && matched > 1 && fps && (fps < 24 || fps > 144)))
		return -EINVAL;

	if (tgid) {
		/* queueBuffer reports TGIDs in the initial PID namespace. */
		rcu_read_lock();
		pid = get_pid(find_pid_ns(tgid, &init_pid_ns));
		rcu_read_unlock();
		task = pid ? get_pid_task(pid, PIDTYPE_TGID) : NULL;
		if (!task) {
			put_pid(pid);
			return -ESRCH;
		}
		put_task_struct(task);
	}

	mutex_lock(&fe_cfg_lock);
	mutex_lock(&fe_lock);
	old = fe_session_pid;
	if (old != pid) {
		fe_free_all_targets();
		fe_session_start_ns = ktime_get_ns();
	}
	fe_session_pid = pid;
	put_pid(old);
	WRITE_ONCE(fe_front_req, (int)tgid);
	fe_front_cur = (int)tgid;
	if (tgid && matched > 1 && fps) {
		WRITE_ONCE(fe_target_fps_cfg, fps);
		list_for_each_entry(t, &fe_targets, list) {
			t->fps = fps;
			t->auto_locked = 0;
			fe_state_retarget(t);
		}
	}
	mutex_unlock(&fe_lock);
	if (tgid)
		fe_engine_start();
	mutex_unlock(&fe_cfg_lock);
	return count;
}

static ssize_t floor_cap_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_floor_cap));
}

static ssize_t floor_cap_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	u32 v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	if (v > FE_UTIL_TOP)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_floor_cap, v);
	{
		struct fe_target *t;

		list_for_each_entry(t, &fe_targets, list)
			fe_state_retarget(t);
	}
	mutex_unlock(&fe_lock);
	return count;
}

/* per-thread util floor boost; disabling clears the floors */
static ssize_t uclamp_boost_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	u8 v;
	int ret;

	ret = kstrtou8(buf, 0, &v);
	if (ret)
		return ret;
	if (v > 1)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_uclamp_en, v);
	if (!v) {
		fe_uclamp_sync(0);
	} else {
		struct fe_target *t;

		fe_qos_release();
		list_for_each_entry(t, &fe_targets, list) {
			if (t->active) {
				fe_uclamp_sync(t->util_min);
				break;
			}
		}
	}
	mutex_unlock(&fe_lock);
	return count;
}

static ssize_t uclamp_boost_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_uclamp_en));
}

/* P gain of the proportional floor: util units per 100% frame error */
static ssize_t p_kp_store(struct kobject *kobj, struct kobj_attribute *attr,
			  const char *buf, size_t count)
{
	s32 v;
	int ret;

	ret = kstrtos32(buf, 0, &v);
	if (ret)
		return ret;
	if (v < 0 || v > 8192)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_p_kp, v);
	{
		struct fe_target *t;

		list_for_each_entry(t, &fe_targets, list)
			fe_state_retarget(t);
	}
	mutex_unlock(&fe_lock);
	return count;
}

static ssize_t p_kp_show(struct kobject *kobj, struct kobj_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(fe_p_kp));
}

static ssize_t freq_en_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	u8 v;
	int ret;

	ret = kstrtou8(buf, 0, &v);
	if (ret)
		return ret;
	if (v > 1)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_freq_en, v);
	if (!v)
		fe_qos_release();
	mutex_unlock(&fe_lock);
	return count;
}

static ssize_t freq_en_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_freq_en));
}

static ssize_t freq_kp_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	u32 v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	if (v > 8192)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_freq_kp, v);
	if (!v)
		fe_qos_release();
	mutex_unlock(&fe_lock);
	return count;
}

static ssize_t freq_kp_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_freq_kp));
}

static ssize_t freq_window_steps_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	u32 v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	if (v > 64)
		return -EINVAL;

	mutex_lock(&fe_lock);
	WRITE_ONCE(fe_freq_window_steps, v);
	mutex_unlock(&fe_lock);
	return count;
}

static ssize_t freq_window_steps_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_freq_window_steps));
}

static ssize_t freq_headroom_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	u32 v;
	int ret;

	ret = kstrtouint(buf, 0, &v);
	if (ret)
		return ret;
	/* Keep 1000 + headroom far from u32 overflow at the use site. */
	if (v > 10000)
		return -EINVAL;

	WRITE_ONCE(fe_freq_headroom, v);
	return count;
}

static ssize_t freq_headroom_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(fe_freq_headroom));
}

static struct kobj_attribute fe_enable_attr =
	__ATTR(enable, 0644, enable_show, enable_store);
static struct kobj_attribute fe_target_fps_attr =
	__ATTR(target_fps, 0644, target_fps_show, target_fps_store);
static struct kobj_attribute fe_game_pid_attr =
	__ATTR(game_pid, 0644, game_pid_show, game_pid_store);
static struct kobj_attribute fe_floor_cap_attr =
	__ATTR(floor_cap, 0644, floor_cap_show, floor_cap_store);
static struct kobj_attribute fe_uclamp_boost_attr =
	__ATTR(uclamp_boost, 0644, uclamp_boost_show, uclamp_boost_store);
static struct kobj_attribute fe_p_kp_attr =
	__ATTR(p_kp, 0644, p_kp_show, p_kp_store);
static struct kobj_attribute fe_freq_en_attr =
	__ATTR(freq_en, 0644, freq_en_show, freq_en_store);
static struct kobj_attribute fe_freq_kp_attr =
	__ATTR(freq_kp, 0644, freq_kp_show, freq_kp_store);
static struct kobj_attribute fe_freq_window_steps_attr =
	__ATTR(freq_window_steps, 0644,
	       freq_window_steps_show, freq_window_steps_store);
static struct kobj_attribute fe_freq_headroom_attr =
	__ATTR(freq_headroom, 0644, freq_headroom_show, freq_headroom_store);

static struct attribute *fe_attrs[] = {
	&fe_enable_attr.attr,
	&fe_target_fps_attr.attr,
	&fe_game_pid_attr.attr,
	&fe_floor_cap_attr.attr,
	&fe_uclamp_boost_attr.attr,
	&fe_p_kp_attr.attr,
	&fe_freq_en_attr.attr,
	&fe_freq_kp_attr.attr,
	&fe_freq_window_steps_attr.attr,
	&fe_freq_headroom_attr.attr,
	NULL,
};
static const struct attribute_group fe_attr_group = {
	.attrs = fe_attrs,
};

/* ------------------------------------------------------------------ */
/* proc: /proc/kylin_fas/                                              */
/* ------------------------------------------------------------------ */
static const char * const fe_act_names[] = {
	"", "pause", "release", "target", "p"
};

static int fe_status_show(struct seq_file *m, void *v)
{
	struct fe_target *t;

	seq_printf(m, "enabled=%u game_pid=%d game_cur=%d target_fps=%u floor_cap=%u\n",
		   READ_ONCE(fe_enabled), READ_ONCE(fe_front_req),
		   READ_ONCE(fe_front_cur), READ_ONCE(fe_target_fps_cfg),
		   READ_ONCE(fe_floor_cap));
	seq_printf(m, "events=%lld drops=%lld applies=%lld releases=%lld timeouts=%lld\n",
		   atomic64_read(&fe_st_events), atomic64_read(&fe_st_drops),
		   atomic64_read(&fe_st_applies),
		   atomic64_read(&fe_st_releases),
		   atomic64_read(&fe_st_timeouts));
	seq_printf(m, "switches=%lld attempts=%lld failures=%lld\n",
		   atomic64_read(&fe_st_switches),
		   atomic64_read(&fe_st_attempts),
		   atomic64_read(&fe_st_failures));

	fe_probe_status(m);
	fe_qos_status(m);

	mutex_lock(&fe_lock);
	fe_uclamp_status(m);
	list_for_each_entry(t, &fe_targets, list)
		fe_target_status(m, t);
	mutex_unlock(&fe_lock);

	return 0;
}

static int fe_trace_show(struct seq_file *m, void *v)
{
	u32 i, count;

	mutex_lock(&fe_lock);
	count = fe_trace_n;
	for (i = 0; i < count; i++) {
		u32 idx = (fe_trace_head + FE_TRACE_MAX - count + i) % FE_TRACE_MAX;
		struct fe_trace_entry *e = &fe_trace_ring[idx];
		const char *act = (e->act < ARRAY_SIZE(fe_act_names)) ?
				  fe_act_names[e->act] : "?";

		seq_printf(m, "[%u] ts=%llu error_permille=%d util_min=%u act=%s\n",
			   i, e->ts, e->error_permille, e->util_min, act);
	}
	mutex_unlock(&fe_lock);
	return 0;
}

static int fe_status_open(struct inode *inode, struct file *file)
{
	return single_open(file, fe_status_show, NULL);
}

static int fe_trace_open(struct inode *inode, struct file *file)
{
	return single_open(file, fe_trace_show, NULL);
}

static const struct proc_ops fe_status_ops = {
	.proc_open = fe_status_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static const struct proc_ops fe_trace_ops = {
	.proc_open = fe_trace_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

/* ------------------------------------------------------------------ */
/* Module entry                                                        */
/* ------------------------------------------------------------------ */
static int __init fe_init(void)
{
	int ret;

	INIT_WORK(&fe_watchdog_work, fe_watchdog_work_fn);
	INIT_DELAYED_WORK(&fe_probe_dwork, fe_probe_work_fn);
	hrtimer_init(&fe_watchdog, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	fe_watchdog.function = fe_watchdog_fn;

	fe_wq = alloc_workqueue("kylin_fas",
				WQ_UNBOUND | WQ_HIGHPRI |
				WQ_POWER_EFFICIENT, 1);
	if (!fe_wq)
		return -ENOMEM;

	ret = fe_qos_init();
	if (ret)
		goto err_wq;

	fe_kobj = kobject_create_and_add("kylin_fas", kernel_kobj);
	if (!fe_kobj) {
		ret = -ENOMEM;
		goto err_qos;
	}

	fe_proc_dir = proc_mkdir("kylin_fas", NULL);
	if (!fe_proc_dir) {
		ret = -ENOMEM;
		goto err_kobj;
	}
	if (!proc_create("status", 0444, fe_proc_dir, &fe_status_ops) ||
	    !proc_create("score_trace", 0444, fe_proc_dir, &fe_trace_ops)) {
		remove_proc_subtree("kylin_fas", NULL);
		fe_proc_dir = NULL;
		ret = -ENOMEM;
		goto err_kobj;
	}

	ret = sysfs_create_group(fe_kobj, &fe_attr_group);
	if (ret) {
		remove_proc_subtree("kylin_fas", NULL);
		fe_proc_dir = NULL;
		/* A visible attribute may have started a session before rollback. */
		mutex_lock(&fe_cfg_lock);
		fe_engine_stop();
		mutex_lock(&fe_lock);
		fe_free_all_targets();
		put_pid(fe_session_pid);
		fe_session_pid = NULL;
		fe_front_req = 0;
		fe_front_cur = 0;
		mutex_unlock(&fe_lock);
		mutex_unlock(&fe_cfg_lock);
		goto err_kobj;
	}

	pr_info("fe: frame engine ready (sysfs kernel/kylin_fas, proc kylin_fas)\n");
	return 0;

err_kobj:
	kobject_put(fe_kobj);
	fe_kobj = NULL;
err_qos:
	fe_qos_exit();
err_wq:
	destroy_workqueue(fe_wq);
	fe_wq = NULL;
	return ret;
}

static void __exit fe_exit(void)
{
	if (fe_kobj)
		sysfs_remove_group(fe_kobj, &fe_attr_group);

	mutex_lock(&fe_cfg_lock);
	fe_engine_stop();
	mutex_lock(&fe_lock);
	fe_free_all_targets();
	put_pid(fe_session_pid);
	fe_session_pid = NULL;
	fe_front_req = 0;
	fe_front_cur = 0;
	mutex_unlock(&fe_lock);
	mutex_unlock(&fe_cfg_lock);

	if (fe_kobj) {
		kobject_put(fe_kobj);
		fe_kobj = NULL;
	}
	remove_proc_subtree("kylin_fas", NULL);
	fe_proc_dir = NULL;
	fe_qos_exit();
	destroy_workqueue(fe_wq);
	fe_wq = NULL;
}
module_init(fe_init);
module_exit(fe_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("kylin_fas: frame-gap per-task utilization controller");
