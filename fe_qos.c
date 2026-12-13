// SPDX-License-Identifier: GPL-2.0
#include <linux/cpufreq.h>
#include <linux/cpu.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/overflow.h>
#include <linux/sched/topology.h>
#include <linux/sort.h>
#include "fe.h"

struct fe_qos_policy {
	struct list_head node;
	struct cpufreq_policy *policy;
	struct cpumask cpus;
	unsigned long capacity;
	unsigned int *opps;
	unsigned int nr_opps;
	struct freq_qos_request min_req;
	bool min_added;
	bool selected;
	bool table_error;
	int table_error_code;
	unsigned int requested_min;
	unsigned int requested_max;
	unsigned int center_khz;
	u64 last_update_ns;
	u64 min_boost_until_ns;
	bool min_boost_armed;
	u8 boost_stages;
	unsigned int boost_floor_khz;
	u8 rise_streak;
	u8 healthy_streak;
	bool external_cap;
	u32 external_max;
	unsigned int core_max_saved;
	unsigned int core_max_applied;
	bool core_max_owned;
	bool core_max_restore_pending;
	int core_max_error;
	u64 runtime_ns;
	u32 runtime_util;
	int top_cpu;
	int last_error;
};

#define FE_QOS_RISE_STREAK	2
#define FE_QOS_HEALTHY_STREAK	8
#define FE_QOS_UPDATE_NS	50000000ULL
#define FE_QOS_RELAX_NS	200000000ULL
#define FE_QOS_BIG_BOOST_ERR	500 /* frame >= 1.5 * target */
#define FE_QOS_BIG_BOOST_STAGES	3

static LIST_HEAD(fe_qos_policies);
static struct fe_qos_policy *fe_qos_mid;
static struct fe_qos_policy *fe_qos_big;
static DEFINE_MUTEX(fe_qos_mutex);
static DEFINE_MUTEX(fe_qos_lifecycle_mutex);
static struct notifier_block fe_qos_policy_nb;
static bool fe_qos_notifier_registered;
static bool fe_qos_initialized;
static unsigned long fe_qos_little_capacity = ULONG_MAX;
static void fe_qos_restore_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(fe_qos_restore_work, fe_qos_restore_work_fn);

static int fe_qos_policy_cmp(const void *a, const void *b)
{
	unsigned int fa = *(const unsigned int *)a;
	unsigned int fb = *(const unsigned int *)b;

	return fa < fb ? -1 : fa > fb;
}

static unsigned int fe_qos_policy_capacity(struct cpufreq_policy *policy)
{
	unsigned int cpu;
	unsigned long capacity = ULONG_MAX;

	for_each_cpu(cpu, policy->related_cpus)
		capacity = min(capacity, arch_scale_cpu_capacity(cpu));
	return capacity == ULONG_MAX ? 0 : capacity;
}

static struct fe_qos_policy *fe_qos_find_policy(struct cpufreq_policy *policy)
{
	struct fe_qos_policy *entry;

	list_for_each_entry(entry, &fe_qos_policies, node)
		if (entry->policy == policy)
			return entry;
	return NULL;
}

static void fe_qos_reset_control(struct fe_qos_policy *entry)
{
	entry->last_update_ns = 0;
	entry->min_boost_until_ns = 0;
	entry->min_boost_armed = true;
	entry->boost_stages = 0;
	entry->boost_floor_khz = 0;
	entry->rise_streak = 0;
	entry->healthy_streak = 0;
}

/* Match scaling_max_freq stores without waiting under fe_qos_mutex. */
static int fe_qos_set_core_max(struct fe_qos_policy *entry, unsigned int value)
{
	struct cpufreq_policy *policy = entry->policy;
	struct freq_qos_request *req;
	unsigned int current_max;
	int ret;

	if (!down_write_trylock(&policy->rwsem)) {
		ret = -EBUSY;
		goto error;
	}
	req = policy->max_freq_req;
	if (!req || !freq_qos_request_active(req) || req->type != FREQ_QOS_MAX) {
		ret = -ENODEV;
		goto unlock;
	}
	current_max = READ_ONCE(req->pnode.prio);
	if (!entry->core_max_owned || current_max != entry->core_max_applied)
		entry->core_max_saved = current_max;
	ret = freq_qos_update_request(req, value);
	if (ret >= 0) {
		entry->core_max_applied = value;
		entry->requested_max = value;
		entry->core_max_owned = true;
		entry->core_max_restore_pending = false;
	}
unlock:
	up_write(&policy->rwsem);
error:
	entry->core_max_error = ret < 0 ? ret : 0;
	if (ret < 0 && !entry->last_error)
		entry->last_error = ret;
	return ret < 0 ? ret : 0;
}

/* Both fe_qos_mutex and policy->rwsem are held. */
static void fe_qos_restore_core_max_locked(struct fe_qos_policy *entry)
{
	struct freq_qos_request *req = entry->policy->max_freq_req;

	if (entry->core_max_owned && req && freq_qos_request_active(req) &&
	    req->type == FREQ_QOS_MAX &&
	    READ_ONCE(req->pnode.prio) == entry->core_max_applied) {
		/* An active MAX request only returns 0 or 1 from this update. */
		freq_qos_update_request(req, entry->core_max_saved);
	}
	entry->requested_max = FREQ_QOS_MAX_DEFAULT_VALUE;
	entry->core_max_owned = false;
	entry->core_max_restore_pending = false;
	entry->core_max_error = 0;
}

static void fe_qos_restore_core_max(struct fe_qos_policy *entry)
{
	struct cpufreq_policy *policy = entry->policy;

	if (!entry->core_max_owned)
		return;
	if (down_write_trylock(&policy->rwsem)) {
		fe_qos_restore_core_max_locked(entry);
		up_write(&policy->rwsem);
		return;
	}
	entry->core_max_restore_pending = true;
	entry->core_max_error = -EBUSY;
	if (fe_qos_initialized)
		mod_delayed_work(system_wq, &fe_qos_restore_work,
				 msecs_to_jiffies(20));
}

static void fe_qos_clear_window(struct fe_qos_policy *entry)
{
	int ret;

	if (entry->min_added) {
		ret = freq_qos_update_request(&entry->min_req,
					      FREQ_QOS_MIN_DEFAULT_VALUE);
		if (ret < 0) {
			if (!entry->last_error)
				entry->last_error = ret;
		} else {
			entry->requested_min = FREQ_QOS_MIN_DEFAULT_VALUE;
		}
	}
	fe_qos_restore_core_max(entry);
	if (entry->requested_min == FREQ_QOS_MIN_DEFAULT_VALUE &&
	    !entry->core_max_owned) {
		entry->center_khz = 0;
		fe_qos_reset_control(entry);
	}
}

static void fe_qos_restore_work_fn(struct work_struct *work)
{
	struct fe_qos_policy *entry;

	mutex_lock(&fe_qos_mutex);
	if (fe_qos_initialized) {
		list_for_each_entry(entry, &fe_qos_policies, node)
			if (entry->core_max_restore_pending)
				fe_qos_clear_window(entry);
	}
	mutex_unlock(&fe_qos_mutex);
}

static void fe_qos_reselect_locked(void)
{
	struct fe_qos_policy *entry;
	struct fe_qos_policy *best = NULL, *second = NULL;
	unsigned int best_max = 0, second_max = 0, top;
	unsigned long lowest = ULONG_MAX;
	bool selected;

	list_for_each_entry(entry, &fe_qos_policies, node) {
		lowest = min(lowest, entry->capacity);
		if (!entry->nr_opps)
			continue;
		top = entry->opps[entry->nr_opps - 1];
		if (!best || top > best_max) {
			second = best;
			second_max = best_max;
			best = entry;
			best_max = top;
		} else if (!second || top > second_max) {
			second = entry;
			second_max = top;
		}
	}
	fe_qos_little_capacity = lowest;

	/* A role change invalidates both the controller and its mapped floor. */
	if (fe_qos_mid != second || fe_qos_big != best)
		list_for_each_entry(entry, &fe_qos_policies, node)
			if (entry->selected)
				fe_qos_clear_window(entry);
	fe_qos_mid = second;
	fe_qos_big = best;

	list_for_each_entry(entry, &fe_qos_policies, node) {
		selected = entry == best || entry == second;
		if (entry->selected && !selected)
			fe_qos_clear_window(entry);
		entry->selected = selected;
	}
}

static int fe_qos_read_opps(struct fe_qos_policy *entry)
{
	struct cpufreq_frequency_table *pos;
	struct cpufreq_policy *policy = entry->policy;
	unsigned int count = 0, i = 0;

	if (!policy->freq_table)
		return -ENODATA;
	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		count++;
	if (!count)
		return -ENODATA;

	entry->opps = kcalloc(count, sizeof(*entry->opps), GFP_KERNEL);
	if (!entry->opps)
		return -ENOMEM;
	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		entry->opps[i++] = pos->frequency;
	sort(entry->opps, count, sizeof(*entry->opps), fe_qos_policy_cmp, NULL);
	entry->nr_opps = 0;
	for (i = 0; i < count; i++)
		if (!entry->nr_opps ||
		    entry->opps[i] != entry->opps[entry->nr_opps - 1])
			entry->opps[entry->nr_opps++] = entry->opps[i];
	if (!entry->nr_opps) {
		kfree(entry->opps);
		entry->opps = NULL;
		return -ENODATA;
	}
	return 0;
}

static void fe_qos_remove_entry_locked(struct fe_qos_policy *entry)
{
	if (entry->min_added)
		freq_qos_remove_request(&entry->min_req);
	list_del(&entry->node);
	fe_qos_reselect_locked();
	kfree(entry->opps);
	kfree(entry);
}

static void fe_qos_register_policy(struct cpufreq_policy *policy)
{
	struct fe_qos_policy *entry;
	int ret;

	mutex_lock(&fe_qos_mutex);
	if (!fe_qos_initialized || fe_qos_find_policy(policy))
		goto out;

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		goto out;
	entry->policy = policy;
	cpumask_copy(&entry->cpus, policy->related_cpus);
	entry->capacity = fe_qos_policy_capacity(policy);
	ret = fe_qos_read_opps(entry);
	if (ret) {
		entry->table_error = true;
		entry->table_error_code = ret;
		entry->last_error = ret;
		if (ret == -ENOMEM) {
			kfree(entry);
			goto out;
		}
	}

	ret = freq_qos_add_request(&policy->constraints, &entry->min_req,
				   FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE);
	if (ret < 0) {
		entry->last_error = ret;
		kfree(entry->opps);
		kfree(entry);
		goto out;
	}
	entry->min_added = true;
	entry->requested_max = FREQ_QOS_MAX_DEFAULT_VALUE;
	fe_qos_reset_control(entry);
	list_add_tail(&entry->node, &fe_qos_policies);
	fe_qos_reselect_locked();
out:
	mutex_unlock(&fe_qos_mutex);
}

static void fe_qos_unregister_policy(struct cpufreq_policy *policy)
{
	struct fe_qos_policy *entry;

	mutex_lock(&fe_qos_mutex);
	entry = fe_qos_find_policy(policy);
	if (entry) {
		/* The core removes max_freq_req immediately after this callback. */
		entry->core_max_owned = false;
		entry->core_max_restore_pending = false;
		fe_qos_remove_entry_locked(entry);
	}
	mutex_unlock(&fe_qos_mutex);
}

static int fe_qos_policy_notify(struct notifier_block *nb,
				unsigned long action, void *data)
{
	struct cpufreq_policy *policy = data;

	if (action == CPUFREQ_CREATE_POLICY)
		fe_qos_register_policy(policy);
	else if (action == CPUFREQ_REMOVE_POLICY)
		fe_qos_unregister_policy(policy);
	return NOTIFY_OK;
}

static int fe_qos_set_min(struct fe_qos_policy *entry, unsigned int value)
{
	int ret;

	if (entry->requested_min == value)
		return 0;

	ret = freq_qos_update_request(&entry->min_req, value);
	if (ret < 0) {
		if (!entry->last_error)
			entry->last_error = ret;
		return ret;
	}
	entry->requested_min = value;
	return 0;
}

static bool fe_qos_clamp_min(struct fe_qos_policy *entry,
			     unsigned int *min_freq,
			     unsigned int allowed_max)
{
	unsigned int i;

	if (*min_freq == FREQ_QOS_MIN_DEFAULT_VALUE ||
	    *min_freq <= allowed_max)
		return true;

	for (i = entry->nr_opps; i > 0; i--) {
		if (entry->opps[i - 1] <= allowed_max) {
			*min_freq = entry->opps[i - 1];
			return true;
		}
	}
	return false;
}

static bool fe_qos_apply_window(struct fe_qos_policy *entry,
				unsigned int min_freq, unsigned int max_freq)
{
	unsigned int allowed_max;
	s32 aggregate_min, aggregate_max;
	int ret;

	entry->last_error = 0;
	min_freq = min(min_freq, max_freq);
	/* Drop our old floor before lowering the Scene MAX request. */
	if (min_freq < entry->requested_min && fe_qos_set_min(entry, min_freq))
		goto reset;
	ret = fe_qos_set_core_max(entry, max_freq);
	if (ret && ret != -EBUSY)
		goto reset;
	/* A busy MAX writer must not leave our floor above an external cap. */
	if (ret == -EBUSY)
		min_freq = min(min_freq, entry->requested_min);

	aggregate_max = freq_qos_read_value(&entry->policy->constraints,
					    FREQ_QOS_MAX);
	allowed_max = min_t(unsigned int,
			    (unsigned int)max_t(s32, aggregate_max, 0), max_freq);
	if (!fe_qos_clamp_min(entry, &min_freq, allowed_max))
		min_freq = FREQ_QOS_MIN_DEFAULT_VALUE;
	if (min_freq < entry->requested_min && fe_qos_set_min(entry, min_freq))
		goto reset;

	/* An external MIN conflict must not discard our frequency ceiling. */
	aggregate_min = freq_qos_read_value(&entry->policy->constraints,
					    FREQ_QOS_MIN);
	if (aggregate_min > allowed_max)
		min_freq = FREQ_QOS_MIN_DEFAULT_VALUE;
	if (fe_qos_set_min(entry, min_freq))
		goto reset;
	return !ret;

reset:
	fe_qos_clear_window(entry);
	return false;
}

static unsigned int fe_qos_nearest_opp_index(struct fe_qos_policy *entry,
					     unsigned int target)
{
	unsigned int i, best = 0;

	for (i = 1; i < entry->nr_opps; i++) {
		if (target <= entry->opps[i - 1])
			break;
		if (target < entry->opps[i]) {
			if (target - entry->opps[i - 1] <= entry->opps[i] - target)
				break;
		}
		best = i;
	}
	return best;
}

static void fe_qos_window_for_center(struct fe_qos_policy *entry,
				     unsigned int center_index,
				     unsigned int *min_freq,
				     unsigned int *max_freq)
{
	unsigned int steps = READ_ONCE(fe_freq_window_steps);
	unsigned int headroom = READ_ONCE(fe_freq_headroom);
	u64 target_max;
	unsigned int i;

	*min_freq = entry->opps[center_index > steps ? center_index - steps : 0];
	target_max = div_u64((u64)entry->opps[center_index] *
			     (1000u + headroom) + 999, 1000);
	for (i = center_index; i < entry->nr_opps; i++)
		if (entry->opps[i] >= target_max)
			break;
	if (i == entry->nr_opps)
		i = entry->nr_opps - 1;
	*max_freq = max(entry->opps[i], *min_freq);
}

/* Map the shared mid control value onto the big OPP span, rounded up in mid. */
static unsigned int fe_qos_big_opp_index(struct fe_qos_policy *mid,
					 struct fe_qos_policy *big, u64 virtual_khz)
{
	unsigned int mid_span = mid->nr_opps - 1;
	unsigned int big_span = big->nr_opps - 1;
	unsigned int idx = 0;

	while (idx < mid_span && mid->opps[idx] < virtual_khz)
		idx++;
	if (!mid_span)
		return 0;
	return div_u64((u64)big_span * idx + mid_span / 2, mid_span);
}

static void fe_qos_step_big(s32 frame_error, bool long_healthy, u32 kp, u64 now)
{
	struct fe_qos_policy *mid = fe_qos_mid, *big = fe_qos_big;
	u32 mapped, min_freq = FREQ_QOS_MIN_DEFAULT_VALUE, max_freq;
	u64 virtual_khz, boost_khz;
	bool boost_enter = false;

	if (!mid || !big)
		return;
	if (mid->core_max_restore_pending || big->core_max_restore_pending) {
		fe_qos_clear_window(big);
		return;
	}

	if (long_healthy && frame_error <= FE_P_DEADBAND) {
		if (big->healthy_streak < FE_QOS_HEALTHY_STREAK)
			big->healthy_streak++;
		if (big->healthy_streak >= FE_QOS_HEALTHY_STREAK)
			big->min_boost_armed = true;
	} else {
		big->healthy_streak = 0;
	}

	/* Keep the floor for three frames, extending only until the hard deadline. */
	if (big->boost_stages) {
		if (now >= big->min_boost_until_ns ||
		    (big->boost_stages == 1 && frame_error <= 0)) {
			big->boost_stages = 0;
			big->boost_floor_khz = 0;
			big->min_boost_until_ns = 0;
		} else if (big->boost_stages > 1) {
			big->boost_stages--;
		}
	}

	virtual_khz = mid->center_khz;
	if (!virtual_khz)
		virtual_khz = clamp_t(u32, cpufreq_quick_get(mid->policy->cpu),
				      mid->opps[0], mid->opps[mid->nr_opps - 1]);
	if (frame_error >= FE_QOS_BIG_BOOST_ERR &&
	    !big->boost_stages && big->min_boost_armed) {
		boost_khz = virtual_khz + div_u64((u64)frame_error * 1000 *
						 min(kp, 4096u), 1024);
		mapped = fe_qos_big_opp_index(mid, big, boost_khz);
		big->boost_floor_khz = big->opps[mapped];
		big->boost_stages = FE_QOS_BIG_BOOST_STAGES;
		big->min_boost_until_ns = now + FE_BOOST_NS;
		big->min_boost_armed = false;
		boost_enter = true;
	}
	/* Without a mid controller, only the temporary boost may own a ceiling. */
	if (!mid->center_khz && !big->boost_stages) {
		if (big->center_khz || big->core_max_owned)
			fe_qos_clear_window(big);
		return;
	}

	fe_uclamp_policy_runtime(&big->cpus, &big->runtime_ns,
				 &big->runtime_util, &big->top_cpu);
	big->external_max = max_t(s32,
		freq_qos_read_value(&big->policy->constraints, FREQ_QOS_MAX), 0);
	big->external_cap = big->external_max < big->opps[big->nr_opps - 1] &&
		(big->requested_max == FREQ_QOS_MAX_DEFAULT_VALUE ||
		 big->external_max < big->requested_max);

	mapped = fe_qos_big_opp_index(mid, big, virtual_khz);
	max_freq = big->opps[mapped];
	if (big->boost_stages) {
		min_freq = big->boost_floor_khz;
		max_freq = max(max_freq, min_freq);
	}
	if (max_freq == big->requested_max && min_freq == big->requested_min &&
	    !big->external_cap && !boost_enter)
		return;
	if (fe_qos_apply_window(big, min_freq, max_freq)) {
		big->center_khz = big->opps[mapped];
		big->last_update_ns = now;
	}
}

void fe_qos_step(s32 error_permille, s32 frame_error_permille,
		 bool long_healthy, bool control_ready)
{
	struct fe_qos_policy *entry;
	u32 kp = READ_ONCE(fe_freq_kp);
	u64 now = ktime_get_ns();

	lockdep_assert_held(&fe_lock);
	mutex_lock(&fe_qos_mutex);
	if (!fe_qos_initialized || !READ_ONCE(fe_freq_en) || !kp)
		goto release;

	list_for_each_entry(entry, &fe_qos_policies, node) {
		u32 center, current_freq, min_freq, max_freq;
		u32 hw_min, hw_max, range;
		u64 scaled, magnitude;
		s64 delta, limit, next_center;
		bool rising, update_center, healthy = false, first_rise = false;

		if (entry->core_max_restore_pending) {
			fe_qos_clear_window(entry);
			continue;
		}
		if (!entry->selected || !entry->nr_opps || !control_ready ||
		    (entry == fe_qos_big && fe_qos_mid))
			continue;

		if (entry->min_boost_until_ns && now >= entry->min_boost_until_ns) {
			if (fe_qos_set_min(entry, FREQ_QOS_MIN_DEFAULT_VALUE))
				continue;
			entry->min_boost_until_ns = 0;
		}

		fe_uclamp_policy_runtime(&entry->cpus, &entry->runtime_ns,
					 &entry->runtime_util, &entry->top_cpu);
		hw_min = entry->opps[0];
		hw_max = entry->opps[entry->nr_opps - 1];
		current_freq = cpufreq_quick_get(entry->policy->cpu);
		entry->external_max = max_t(s32,
			freq_qos_read_value(&entry->policy->constraints,
						FREQ_QOS_MAX), 0);
		entry->external_cap = entry->external_max < hw_max &&
			(entry->requested_max == FREQ_QOS_MAX_DEFAULT_VALUE ||
			 entry->external_max < entry->requested_max);

		/* Match the health score's 1.15T hit band. */
		rising = error_permille > FE_MISS_ERR;
		if (rising) {
			if (entry->rise_streak < U8_MAX)
				entry->rise_streak++;
			entry->healthy_streak = 0;
			first_rise = entry->rise_streak == FE_QOS_RISE_STREAK;
			rising = entry->rise_streak >= FE_QOS_RISE_STREAK;
		} else {
			entry->rise_streak = 0;
			if (!long_healthy || error_permille > FE_P_DEADBAND) {
				entry->healthy_streak = 0;
			} else {
				if (entry->healthy_streak < U8_MAX)
					entry->healthy_streak++;
				healthy = entry->healthy_streak >= FE_QOS_HEALTHY_STREAK;
			}
			if (healthy) {
				entry->min_boost_armed = true;
				if (entry->min_boost_until_ns) {
					if (fe_qos_set_min(entry,
							   FREQ_QOS_MIN_DEFAULT_VALUE))
						continue;
					entry->min_boost_until_ns = 0;
				}
			}
		}
		update_center = rising || healthy;
		if (!first_rise && entry->last_update_ns &&
		    now - entry->last_update_ns <
			(rising ? FE_QOS_UPDATE_NS : FE_QOS_RELAX_NS))
			update_center = false;
		if (!update_center)
			continue;

		next_center = entry->center_khz ? entry->center_khz :
			clamp_t(u32, current_freq, hw_min, hw_max);
		range = hw_max - hw_min;
		limit = max_t(s64, range / (rising ? 8 : 32), 1);
		if (rising)
			magnitude = error_permille - FE_P_DEADBAND;
		else
			magnitude = error_permille < -FE_P_DEADBAND ?
				(u64)(-(s64)error_permille - FE_P_DEADBAND) :
				FE_P_DEADBAND;
		if (check_mul_overflow((u64)range * kp, magnitude, &scaled) ||
		    scaled >= (u64)limit * 1024000)
			delta = limit;
		else
			delta = max_t(s64, div_u64(scaled, 1024000), 1);
		if (!rising)
			delta = -delta;
		next_center = clamp_t(s64, next_center + delta, hw_min, hw_max);

		center = fe_qos_nearest_opp_index(entry, next_center);
		fe_qos_window_for_center(entry, center, &min_freq, &max_freq);
		if (rising && entry->min_boost_armed) {
			entry->min_boost_until_ns = now + FE_BOOST_NS;
			entry->min_boost_armed = false;
		}
		if (!entry->min_boost_until_ns)
			min_freq = FREQ_QOS_MIN_DEFAULT_VALUE;
		if (!fe_qos_apply_window(entry, min_freq, max_freq))
			continue;
		entry->center_khz = next_center;
		entry->last_update_ns = now;
		if (!rising)
			entry->healthy_streak = 0;
	}
	fe_qos_step_big(frame_error_permille, long_healthy, kp, now);
	goto out;
release:
	list_for_each_entry(entry, &fe_qos_policies, node)
		fe_qos_clear_window(entry);
out:
	mutex_unlock(&fe_qos_mutex);
}

void fe_qos_release(void)
{
	struct fe_qos_policy *entry;

	mutex_lock(&fe_qos_mutex);
	list_for_each_entry(entry, &fe_qos_policies, node)
		fe_qos_clear_window(entry);
	mutex_unlock(&fe_qos_mutex);
}

int fe_qos_init(void)
{
	unsigned int cpu;
	int ret;

	mutex_lock(&fe_qos_lifecycle_mutex);
	mutex_lock(&fe_qos_mutex);
	if (fe_qos_initialized) {
		mutex_unlock(&fe_qos_mutex);
		mutex_unlock(&fe_qos_lifecycle_mutex);
		return 0;
	}
	fe_qos_initialized = true;
	mutex_unlock(&fe_qos_mutex);

	fe_qos_policy_nb.notifier_call = fe_qos_policy_notify;
	ret = cpufreq_register_notifier(&fe_qos_policy_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret) {
		mutex_lock(&fe_qos_mutex);
		fe_qos_initialized = false;
		mutex_unlock(&fe_qos_mutex);
		mutex_unlock(&fe_qos_lifecycle_mutex);
		return ret;
	}
	fe_qos_notifier_registered = true;

	cpus_read_lock();
	for_each_possible_cpu(cpu) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (!policy)
			continue;
		fe_qos_register_policy(policy);
		cpufreq_cpu_put(policy);
	}
	cpus_read_unlock();
	mutex_unlock(&fe_qos_lifecycle_mutex);
	return 0;
}

void fe_qos_exit(void)
{
	struct fe_qos_policy *entry;
	struct cpufreq_policy *policy;

	mutex_lock(&fe_qos_lifecycle_mutex);
	mutex_lock(&fe_qos_mutex);
	if (!fe_qos_initialized) {
		mutex_unlock(&fe_qos_mutex);
		mutex_unlock(&fe_qos_lifecycle_mutex);
		return;
	}
	fe_qos_initialized = false;
	mutex_unlock(&fe_qos_mutex);
	cancel_delayed_work_sync(&fe_qos_restore_work);

	/* Keep REMOVE notifications active until every request is detached. */
	mutex_lock(&fe_qos_mutex);
	while (!list_empty(&fe_qos_policies)) {
		entry = list_first_entry(&fe_qos_policies, struct fe_qos_policy, node);
		policy = entry->policy;
		kobject_get(&policy->kobj);
		mutex_unlock(&fe_qos_mutex);

		/* Wait outside fe_qos_mutex, then revalidate after a possible REMOVE. */
		down_write(&policy->rwsem);
		mutex_lock(&fe_qos_mutex);
		entry = fe_qos_find_policy(policy);
		if (entry) {
			fe_qos_set_min(entry, FREQ_QOS_MIN_DEFAULT_VALUE);
			fe_qos_restore_core_max_locked(entry);
			fe_qos_remove_entry_locked(entry);
		}
		mutex_unlock(&fe_qos_mutex);
		up_write(&policy->rwsem);
		kobject_put(&policy->kobj);	/* paired with kobject_get above */
		mutex_lock(&fe_qos_mutex);
	}
	fe_qos_little_capacity = ULONG_MAX;
	mutex_unlock(&fe_qos_mutex);

	/* Unregister may wait for a callback that takes fe_qos_mutex. */
	if (fe_qos_notifier_registered) {
		cpufreq_unregister_notifier(&fe_qos_policy_nb,
					    CPUFREQ_POLICY_NOTIFIER);
		fe_qos_notifier_registered = false;
	}
	mutex_unlock(&fe_qos_lifecycle_mutex);
}

void fe_qos_status(struct seq_file *m)
{
	struct fe_qos_policy *entry;

	mutex_lock(&fe_qos_mutex);
	seq_printf(m, "enabled=%u kp=%u headroom=%u window_steps=%u little_capacity=%lu\n",
		   READ_ONCE(fe_freq_en), READ_ONCE(fe_freq_kp),
		   READ_ONCE(fe_freq_headroom),
		   READ_ONCE(fe_freq_window_steps), fe_qos_little_capacity);
	list_for_each_entry(entry, &fe_qos_policies, node) {
		s32 min_value = freq_qos_read_value(&entry->policy->constraints,
						   FREQ_QOS_MIN);
		s32 max_value = freq_qos_read_value(&entry->policy->constraints,
						   FREQ_QOS_MAX);

		seq_printf(m,
			   "cpus=%*pbl selected=%u table_error=%d min=%u max=%u center=%u aggregate_min=%d aggregate_max=%d external_cap=%u external_max=%u core_max_owned=%u core_max_saved=%u core_max_applied=%u core_max_restore_pending=%u core_max_error=%d runtime_ns=%llu runtime_util=%u top_cpu=%d last_error=%d\n",
			   cpumask_pr_args(&entry->cpus), entry->selected,
			   entry->table_error ? entry->table_error_code : 0,
			   entry->requested_min, entry->requested_max,
			   entry->center_khz, min_value, max_value,
			   entry->external_cap, entry->external_max,
			   entry->core_max_owned, entry->core_max_saved,
			   entry->core_max_applied, entry->core_max_restore_pending,
			   entry->core_max_error, entry->runtime_ns, entry->runtime_util,
			   entry->top_cpu, entry->last_error);
		seq_printf(m, "  role=%s min_boost_armed=%u min_boost_until_ns=%llu boost_stages=%u boost_floor=%u\n",
			   entry == fe_qos_big ? "big" :
			   entry == fe_qos_mid ? "mid" : "none",
			   entry->min_boost_armed, entry->min_boost_until_ns,
			   entry->boost_stages, entry->boost_floor_khz);
	}
	mutex_unlock(&fe_qos_mutex);
}
