// SPDX-License-Identifier: GPL-2.0-only
/*
 *  linux/drivers/cpufreq/cpufreq_scarlet.c
 *
 *  CPUfreq governor 'scarlet': pin both min and max of the policy to the
 *  highest frequency currently allowed by the policy limits.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/module.h>

static void cpufreq_gov_scarlet_limits(struct cpufreq_policy *policy)
{
	/*
	 * policy->min is recomputed from the QoS requests by
	 * cpufreq_set_policy() before every governor switch or limits
	 * update, so there is nothing to restore when leaving this governor.
	 */
	policy->min = policy->max;

	pr_debug("pinning CPU%u to %u kHz\n", policy->cpu, policy->max);
	__cpufreq_driver_target(policy, policy->max, CPUFREQ_RELATION_H);
}

static struct cpufreq_governor cpufreq_gov_scarlet = {
	.name		= "scarlet",
	.owner		= THIS_MODULE,
	.flags		= CPUFREQ_GOV_STRICT_TARGET,
	.limits		= cpufreq_gov_scarlet_limits,
};

MODULE_DESCRIPTION("CPUfreq policy governor 'scarlet'");
MODULE_LICENSE("GPL");

cpufreq_governor_init(cpufreq_gov_scarlet);
cpufreq_governor_exit(cpufreq_gov_scarlet);
