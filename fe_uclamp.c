// SPDX-License-Identifier: GPL-2.0
/*
 * Independent per-task frame-session requests - the scheduler-side
 * boost leg complementing the cpufreq clamps, the same pairing of
 * frequency QoS and task utilization floors used by vendor frame
 * loops such as the OPLUS GEAS closed loop. All callers hold fe_lock.
 */
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/pid.h>
#include <linux/rcupdate.h>
#include <linux/cpumask.h>

#include "fe.h"

#define FE_UCLAMP_REFRESH_NS 100000000ULL

struct fe_request {
	struct list_head node;
	struct task_struct *task;
	u32 util;
	u32 policy_util;
	u64 exec_ns;
	u64 runtime_ns[NR_CPUS];
	int sample_cpu;
	int util_cpu;
	bool seen;
};

static LIST_HEAD(fe_requests);
static u64 fe_sample_ns, fe_sample_ts;
static u32 fe_last_util, fe_threads, fe_set;
static u32 fe_ok, fe_errors;
static int fe_last_error;
static pid_t fe_error_pid;

static void fe_request_set(struct fe_request *r, u32 util)
{
	int ret;

	if (r->util == util)
		return;
	ret = sched_kylin_fas_request(r->task, util);
	if (ret) {
		fe_errors++;
		fe_last_error = ret;
		fe_error_pid = task_pid_nr(r->task);
		/* The scheduler clears a rejected nonzero request under rq lock. */
		r->util = 0;
	} else {
		fe_ok++;
		r->util = util;
	}
}

static void fe_request_free(struct fe_request *r)
{
	fe_request_set(r, 0);
	list_del(&r->node);
	put_task_struct(r->task);
	kfree(r);
}

static void fe_release_all(void)
{
	struct fe_request *r, *tmp;

	list_for_each_entry_safe(r, tmp, &fe_requests, node)
		fe_request_free(r);
	fe_last_util = 0;
	fe_threads = 0;
	fe_set = 0;
	fe_sample_ns = 0;
	fe_sample_ts = 0;
}

/* Attribute each execution interval to the CPU sampled at its start. */
static void fe_sample_runtime(u64 now)
{
	struct fe_request *r;
	u64 interval;

	if (!fe_sample_ts) {
		list_for_each_entry(r, &fe_requests, node) {
			r->exec_ns = READ_ONCE(r->task->se.sum_exec_runtime);
			memset(r->runtime_ns, 0, sizeof(r->runtime_ns));
			r->sample_cpu = task_cpu(r->task);
			r->util_cpu = r->sample_cpu;
			r->policy_util = 0;
		}
		fe_sample_ts = now;
		return;
	}
	interval = now - fe_sample_ts;
	if (!interval) {
		fe_sample_ts = now;
		return;
	}
	list_for_each_entry(r, &fe_requests, node) {
		u64 exec = READ_ONCE(r->task->se.sum_exec_runtime);
		u64 d = exec - r->exec_ns;
		int cpu = task_cpu(r->task);
		int sample_cpu = r->sample_cpu;

		r->exec_ns = exec;
		memset(r->runtime_ns, 0, sizeof(r->runtime_ns));
		if (sample_cpu >= 0 && sample_cpu < nr_cpu_ids)
			r->runtime_ns[sample_cpu] = d;
		r->util_cpu = sample_cpu;
		r->policy_util = clamp_t(u32,
			div_u64(d * 1000, interval), 0, 1000);
		r->sample_cpu = cpu;
	}
	fe_sample_ts = now;
}

static bool fe_refresh_tasks(void)
{
	struct task_struct *grp, *t;
	struct fe_request *r, *tmp;
	bool complete = true;

	list_for_each_entry(r, &fe_requests, node)
		r->seen = false;
	grp = fe_session_task();
	if (!grp)
		return false;
	rcu_read_lock();
	/* signal->thread_head includes the group leader. */
	for_each_thread(grp, t) {
		bool found = false;

		if (READ_ONCE(t->flags) & PF_EXITING)
			continue;
		list_for_each_entry(r, &fe_requests, node) {
			if (r->task == t) {
				r->seen = true;
				found = true;
				break;
			}
		}
		if (found)
			continue;
		r = kzalloc(sizeof(*r), GFP_ATOMIC);
		if (!r) {
			complete = false;
			break;
		}
		get_task_struct(t);
		r->task = t;
		r->exec_ns = READ_ONCE(t->se.sum_exec_runtime);
		r->sample_cpu = task_cpu(t);
		r->util_cpu = r->sample_cpu;
		r->seen = true;
		list_add_tail(&r->node, &fe_requests);
	}
	rcu_read_unlock();
	put_task_struct(grp);
	list_for_each_entry_safe(r, tmp, &fe_requests, node) {
		if (!r->seen)
			fe_request_free(r);
	}
	return complete;
}

void fe_uclamp_sync(u32 util_min)
{
	struct fe_request *r, *tmp;
	u64 now = ktime_get_ns();
	bool floors_on, refreshed = false;

	lockdep_assert_held(&fe_lock);
	if (fe_session_tgid() <= 0) {
		fe_release_all();
		return;
	}
	if (now >= fe_sample_ns) {
		if (!fe_refresh_tasks()) {
			fe_release_all();
			return;
		}
		fe_sample_runtime(now);
		fe_sample_ns = now + FE_UCLAMP_REFRESH_NS;
		refreshed = true;
	}
	floors_on = util_min && READ_ONCE(fe_uclamp_en);
	if (!floors_on) {
		/* Clear the per-task floors but keep the set for sampling. */
		if (fe_last_util) {
			list_for_each_entry_safe(r, tmp, &fe_requests, node)
				fe_request_set(r, 0);
			fe_last_util = 0;
			fe_set = 0;
		}
		return;
	}
	util_min = min(util_min, READ_ONCE(fe_floor_cap));
	if (util_min == fe_last_util && !refreshed)
		return;
	fe_threads = 0;
	fe_set = 0;
	list_for_each_entry_safe(r, tmp, &fe_requests, node) {
		unsigned int policy = READ_ONCE(r->task->policy);
		u32 want = 0;

		if (READ_ONCE(r->task->flags) & PF_EXITING) {
			fe_request_free(r);
			continue;
		}
		fe_threads++;
		if (policy == SCHED_NORMAL || policy == SCHED_BATCH)
			want = util_min;
		fe_request_set(r, want);
		if (r->util)
			fe_set++;
	}
	fe_last_util = util_min;
}

void fe_uclamp_release_all(void)
{
	lockdep_assert_held(&fe_lock);
	fe_release_all();
}

void fe_uclamp_policy_runtime(const struct cpumask *cpus,
			      u64 *runtime_ns, u32 *util, int *top_cpu)
{
	struct fe_request *r;
	u64 runtime = 0;
	u32 max_util = 0;
	int cpu = -1;

	if (cpus) {
		list_for_each_entry(r, &fe_requests, node) {
			unsigned int current_cpu;

			for_each_cpu(current_cpu, cpus)
				runtime += r->runtime_ns[current_cpu];
			if (r->util_cpu >= 0 &&
			    cpumask_test_cpu(r->util_cpu, cpus) &&
			    r->policy_util >= max_util) {
				max_util = r->policy_util;
				cpu = r->util_cpu;
			}
		}
	}
	if (runtime_ns)
		*runtime_ns = runtime;
	if (util)
		*util = max_util;
	if (top_cpu)
		*top_cpu = cpu;
}

void fe_uclamp_status(struct seq_file *m)
{
	seq_printf(m, "uclamp on=%u requested=%u threads=%u set=%u ok=%u errors=%u last_error=%d pid=%d\n",
		   READ_ONCE(fe_uclamp_en), fe_last_util, fe_threads, fe_set,
		   fe_ok, fe_errors, fe_last_error, fe_error_pid);
}
