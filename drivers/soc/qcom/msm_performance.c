// SPDX-License-Identifier: GPL-2.0-only
/*
 * Mainline-native msm_performance cpu_{min,max}_freq bridge over freq_qos.
 *
 * Exposes /sys/module/msm_performance/parameters/cpu_min_freq and
 * /sys/module/msm_performance/parameters/cpu_max_freq for QTI perf-hal
 * (perf2-service) using standard mainline cpufreq freq_qos requests.
 */

#define pr_fmt(fmt) "msm_performance: " fmt

#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/string.h>

struct cpu_perf_qos {
	struct freq_qos_request min_req;
	struct freq_qos_request max_req;
	bool initialized;
	u32 min_khz;
	u32 max_khz;
};

static DEFINE_PER_CPU(struct cpu_perf_qos, cpu_qos);
static DEFINE_MUTEX(perf_qos_lock);

static int ensure_cpu_qos_locked(unsigned int cpu)
{
	struct cpu_perf_qos *q = &per_cpu(cpu_qos, cpu);
	struct cpufreq_policy *policy;
	int ret;

	if (q->initialized)
		return 0;

	policy = cpufreq_cpu_get(cpu);
	if (!policy)
		return -EPROBE_DEFER;

	ret = freq_qos_add_request(&policy->constraints, &q->min_req,
				   FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE);
	if (ret < 0) {
		cpufreq_cpu_put(policy);
		return ret;
	}

	ret = freq_qos_add_request(&policy->constraints, &q->max_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	if (ret < 0) {
		freq_qos_remove_request(&q->min_req);
		cpufreq_cpu_put(policy);
		return ret;
	}

	q->min_khz = 0;
	q->max_khz = UINT_MAX;
	q->initialized = true;
	cpufreq_cpu_put(policy);
	return 0;
}

static int apply_cpu_freq_param(const char *buf, bool is_min)
{
	char *kbuf, *p, *tok;
	int ret = 0;

	if (!buf)
		return -EINVAL;

	kbuf = kstrdup(buf, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	mutex_lock(&perf_qos_lock);
	p = kbuf;
	while ((tok = strsep(&p, " \t\n\r")) != NULL) {
		unsigned int cpu, val;
		struct cpu_perf_qos *q;
		s32 qos_val;

		if (!*tok)
			continue;

		if (sscanf(tok, "%u:%u", &cpu, &val) != 2)
			continue;

		if (cpu >= nr_cpu_ids || !cpu_possible(cpu))
			continue;

		ret = ensure_cpu_qos_locked(cpu);
		if (ret < 0)
			continue;

		q = &per_cpu(cpu_qos, cpu);
		if (is_min) {
			q->min_khz = val;
			qos_val = (val >= (u32)FREQ_QOS_MAX_DEFAULT_VALUE) ?
				  FREQ_QOS_MAX_DEFAULT_VALUE : (s32)val;
			freq_qos_update_request(&q->min_req, qos_val);
		} else {
			q->max_khz = (val == 0) ? UINT_MAX : val;
			qos_val = (val == 0 || val >= (u32)FREQ_QOS_MAX_DEFAULT_VALUE) ?
				  FREQ_QOS_MAX_DEFAULT_VALUE : (s32)val;
			freq_qos_update_request(&q->max_req, qos_val);
		}
	}
	mutex_unlock(&perf_qos_lock);

	kfree(kbuf);
	return 0;
}

static int format_cpu_freq_param(char *buf, bool is_min)
{
	unsigned int cpu;
	int len = 0;

	mutex_lock(&perf_qos_lock);
	for_each_possible_cpu(cpu) {
		struct cpu_perf_qos *q = &per_cpu(cpu_qos, cpu);
		u32 val = is_min ? q->min_khz : (q->initialized ? q->max_khz : UINT_MAX);

		len += scnprintf(buf + len, PAGE_SIZE - len, "%u:%u ", cpu, val);
	}
	mutex_unlock(&perf_qos_lock);

	if (len > 0 && len < PAGE_SIZE)
		buf[len - 1] = '\n';
	return len;
}

static int set_cpu_min_freq(const char *buf, const struct kernel_param *kp)
{
	return apply_cpu_freq_param(buf, true);
}

static int get_cpu_min_freq(char *buf, const struct kernel_param *kp)
{
	return format_cpu_freq_param(buf, true);
}

static const struct kernel_param_ops param_ops_cpu_min_freq = {
	.set = set_cpu_min_freq,
	.get = get_cpu_min_freq,
};
module_param_cb(cpu_min_freq, &param_ops_cpu_min_freq, NULL, 0644);

static int set_cpu_max_freq(const char *buf, const struct kernel_param *kp)
{
	return apply_cpu_freq_param(buf, false);
}

static int get_cpu_max_freq(char *buf, const struct kernel_param *kp)
{
	return format_cpu_freq_param(buf, false);
}

static const struct kernel_param_ops param_ops_cpu_max_freq = {
	.set = set_cpu_max_freq,
	.get = get_cpu_max_freq,
};
module_param_cb(cpu_max_freq, &param_ops_cpu_max_freq, NULL, 0644);

MODULE_DESCRIPTION("Mainline freq_qos bridge for QTI msm_performance");
MODULE_LICENSE("GPL");
