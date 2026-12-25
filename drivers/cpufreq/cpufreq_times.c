// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU time of every uid at every CPU frequency, in /proc/uid_time_in_state.
 *
 * Android computes the battery usage of the apps from it when it cannot count
 * with BPF, which needs the type information of the kernel.
 *
 * Copyright (C) 2018 Google, Inc.
 */

#include <linux/cpufreq.h>
#include <linux/cpufreq_times.h>
#include <linux/cred.h>
#include <linux/hashtable.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define UID_HASH_BITS	8

/**
 * struct cpu_freqs - the frequencies of a policy
 * @offset: first of these frequencies in the rows of the uids
 * @count: number of entries in @freq
 * @last_index: the frequency in use
 * @freq: the frequencies, in the order of the table of the policy
 */
struct cpu_freqs {
	unsigned int offset;
	unsigned int count;
	unsigned int last_index;
	unsigned int freq[] __counted_by(count);
};

struct uid_entry {
	struct hlist_node hash;
	uid_t uid;
	u64 time[];
};

static struct cpu_freqs *all_freqs[NR_CPUS];
static unsigned int next_offset;
/* Length of the rows. Zero until every CPU has its frequencies. */
static unsigned int nr_steps;

/* Entries are added under uid_lock and never go away. */
static DEFINE_HASHTABLE(uid_table, UID_HASH_BITS);
static DEFINE_SPINLOCK(uid_lock);

static struct uid_entry *uid_entry_get(uid_t uid, unsigned int steps)
{
	struct uid_entry *entry;

	lockdep_assert_held(&uid_lock);

	hash_for_each_possible(uid_table, entry, hash, uid)
		if (entry->uid == uid)
			return entry;

	entry = kzalloc(struct_size(entry, time, steps), GFP_ATOMIC | __GFP_NOWARN);
	if (!entry)
		return NULL;
	entry->uid = uid;
	hash_add_rcu(uid_table, &entry->hash, uid);

	return entry;
}

void cpufreq_acct_update_power(struct task_struct *p, u64 cputime)
{
	unsigned int steps = smp_load_acquire(&nr_steps);
	struct uid_entry *entry;
	struct cpu_freqs *freqs;
	unsigned long flags;
	uid_t uid;

	if (!steps || is_idle_task(p))
		return;

	freqs = all_freqs[task_cpu(p)];
	uid = from_kuid(&init_user_ns, task_uid(p));

	spin_lock_irqsave(&uid_lock, flags);
	entry = uid_entry_get(uid, steps);
	if (entry)
		entry->time[freqs->offset + READ_ONCE(freqs->last_index)] += cputime;
	spin_unlock_irqrestore(&uid_lock, flags);
}

static int cpufreq_times_index(const struct cpu_freqs *freqs, unsigned int freq)
{
	unsigned int i;

	for (i = 0; i < freqs->count; i++)
		if (freqs->freq[i] == freq)
			return i;

	return -1;
}

/* Called for every transition, also by the scheduler */
void cpufreq_times_record_transition(struct cpufreq_policy *policy,
				     unsigned int new_freq)
{
	struct cpu_freqs *freqs = all_freqs[policy->cpu];
	int index;

	if (!freqs)
		return;

	index = cpufreq_times_index(freqs, new_freq);
	if (index >= 0)
		WRITE_ONCE(freqs->last_index, index);
}

/* Called for every new policy, one at a time */
void cpufreq_times_create_policy(struct cpufreq_policy *policy)
{
	struct cpufreq_frequency_table *pos;
	unsigned int count = 0, i = 0;
	struct cpu_freqs *freqs;
	int cpu;

	if (!policy->freq_table || all_freqs[policy->cpu])
		return;

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		count++;
	if (!count)
		return;

	freqs = kzalloc(struct_size(freqs, freq, count), GFP_KERNEL);
	if (!freqs)
		return;

	freqs->count = count;
	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		freqs->freq[i++] = pos->frequency;

	freqs->offset = next_offset;
	next_offset += count;
	for_each_cpu(cpu, policy->related_cpus)
		all_freqs[cpu] = freqs;
	cpufreq_times_record_transition(policy, policy->cur);

	for_each_possible_cpu(cpu)
		if (!all_freqs[cpu])
			return;

	smp_store_release(&nr_steps, next_offset);
}

/* The frequencies for the first line, the times of @entry for the others */
static void uid_time_in_state_row(struct seq_file *m, const struct uid_entry *entry)
{
	const struct cpu_freqs *freqs, *last = NULL;
	unsigned int i;
	u64 time;
	int cpu;

	for_each_possible_cpu(cpu) {
		freqs = all_freqs[cpu];
		if (freqs == last)
			continue;
		last = freqs;
		for (i = 0; i < freqs->count; i++) {
			time = entry ? READ_ONCE(entry->time[freqs->offset + i]) : 0;
			seq_put_decimal_ull(m, " ", entry ? nsec_to_clock_t(time) :
							    freqs->freq[i]);
		}
	}
	seq_putc(m, '\n');
}

static int uid_time_in_state_show(struct seq_file *m, void *v)
{
	struct uid_entry *entry;
	unsigned int bkt;

	/* The reader wants every row as long as the first */
	if (!smp_load_acquire(&nr_steps))
		return 0;

	seq_puts(m, "uid:");
	uid_time_in_state_row(m, NULL);

	rcu_read_lock();
	hash_for_each_rcu(uid_table, bkt, entry, hash) {
		seq_put_decimal_ull(m, "", entry->uid);
		seq_putc(m, ':');
		uid_time_in_state_row(m, entry);
	}
	rcu_read_unlock();

	return 0;
}

static int uid_time_in_state_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, uid_time_in_state_show, NULL, SZ_32K);
}

static const struct proc_ops uid_time_in_state_ops = {
	.proc_open	= uid_time_in_state_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init cpufreq_times_init(void)
{
	proc_create("uid_time_in_state", 0444, NULL, &uid_time_in_state_ops);
	return 0;
}
late_initcall(cpufreq_times_init);
