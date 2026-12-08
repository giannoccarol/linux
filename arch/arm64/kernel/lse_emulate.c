// SPDX-License-Identifier: GPL-2.0-only
/*
 * Emulation of the ARMv8.1 LSE atomics (CAS, LD<op>/ST<op>, SWP) for EL0 on
 * CPUs without them. Each instruction is decoded at the undefined-instruction
 * trap and performed with an LL/SC compare-and-swap loop on the user address.
 */

#include <linux/init.h>
#include <linux/sched/signal.h>
#include <linux/uaccess.h>

#include <asm/cpufeature.h>
#include <asm/insn.h>
#include <asm/ptrace.h>
#include <asm/traps.h>

#define LSE_CAS_MASK	0x3fa07c00
#define LSE_CAS_VAL	0x08a07c00
#define LSE_AMO_MASK	0x3f200c00
#define LSE_AMO_VAL	0x38200000

enum lse_op { LSE_ADD, LSE_CLR, LSE_EOR, LSE_SET, LSE_SMAX, LSE_SMIN,
	      LSE_UMAX, LSE_UMIN, LSE_SWP };

/*
 * One compare-and-swap attempt: returns 0 with *cur = the value read (the
 * store happened iff *cur == old), -EAGAIN if the exclusive store kept
 * failing, -EFAULT on a fault.
 */
#define LSE_CMPXCHG(sz, ldx, stx, R)					\
static int lse_cmpxchg_##sz(void __user *uaddr, u64 old, u64 new,	\
			    u64 *cur)					\
{									\
	unsigned int loops = 128;					\
	int ret = 0;							\
	u64 val, tmp;							\
									\
	uaccess_enable_privileged();					\
	asm volatile(							\
"1:	" ldx "	%" R "[val], [%[addr]]\n"				\
"	cmp	%" R "[val], %" R "[old]\n"				\
"	b.ne	4f\n"							\
"2:	" stx "	%w[tmp], %" R "[new], [%[addr]]\n"			\
"	cbz	%w[tmp], 4f\n"						\
"	subs	%w[loops], %w[loops], #1\n"				\
"	b.ne	1b\n"							\
"	mov	%w[ret], %w[again]\n"					\
"4:\n"									\
	_ASM_EXTABLE_UACCESS_ERR(1b, 4b, %w[ret])			\
	_ASM_EXTABLE_UACCESS_ERR(2b, 4b, %w[ret])			\
	: [ret] "+r" (ret), [val] "=&r" (val), [tmp] "=&r" (tmp),	\
	  [loops] "+r" (loops)						\
	: [addr] "r" (uaddr), [old] "r" (old), [new] "r" (new),		\
	  [again] "Ir" (-EAGAIN)					\
	: "cc", "memory");						\
	uaccess_disable_privileged();					\
	*cur = val;							\
	return ret;							\
}

LSE_CMPXCHG(8,  "ldaxrb", "stlxrb", "w")
LSE_CMPXCHG(16, "ldaxrh", "stlxrh", "w")
LSE_CMPXCHG(32, "ldaxr",  "stlxr",  "w")
LSE_CMPXCHG(64, "ldaxr",  "stlxr",  "x")

static int lse_cmpxchg(void __user *uaddr, unsigned int size, u64 old,
		       u64 new, u64 *cur)
{
	switch (size) {
	case 1: return lse_cmpxchg_8(uaddr, old & 0xff, new, cur);
	case 2: return lse_cmpxchg_16(uaddr, old & 0xffff, new, cur);
	case 4: return lse_cmpxchg_32(uaddr, old & 0xffffffff, new, cur);
	default: return lse_cmpxchg_64(uaddr, old, new, cur);
	}
}

static int lse_read(void __user *uaddr, unsigned int size, u64 *val)
{
	int err;

	switch (size) {
	case 1: { u8 v; err = get_user(v, (u8 __user *)uaddr); *val = v; break; }
	case 2: { u16 v; err = get_user(v, (u16 __user *)uaddr); *val = v; break; }
	case 4: { u32 v; err = get_user(v, (u32 __user *)uaddr); *val = v; break; }
	default: err = get_user(*val, (u64 __user *)uaddr); break;
	}
	return err;
}

static u64 lse_trunc(u64 v, unsigned int size)
{
	return size == 8 ? v : v & ((1ULL << (size * 8)) - 1);
}

static s64 lse_sext(u64 v, unsigned int size)
{
	unsigned int sh = 64 - size * 8;

	return (s64)(v << sh) >> sh;
}

static u64 lse_apply(enum lse_op op, u64 old, u64 arg, unsigned int size)
{
	switch (op) {
	case LSE_ADD:  return old + arg;
	case LSE_CLR:  return old & ~arg;
	case LSE_EOR:  return old ^ arg;
	case LSE_SET:  return old | arg;
	case LSE_SMAX: return lse_sext(old, size) > lse_sext(arg, size) ? old : arg;
	case LSE_SMIN: return lse_sext(old, size) < lse_sext(arg, size) ? old : arg;
	case LSE_UMAX: return lse_trunc(old, size) > lse_trunc(arg, size) ? old : arg;
	case LSE_UMIN: return lse_trunc(old, size) < lse_trunc(arg, size) ? old : arg;
	default:       return arg;	/* SWP */
	}
}

static u64 lse_base(struct pt_regs *regs, unsigned int rn)
{
	return rn == 31 ? regs->sp : pt_regs_read_reg(regs, rn);
}

/* Fault, misalignment or bad address: signal as the hardware would. */
static bool lse_fault(void __user *uaddr, unsigned long addr, int err,
		      unsigned int size)
{
	if (err == -EFAULT || !access_ok(uaddr, size))
		force_sig_fault(SIGSEGV, SEGV_MAPERR, (void __user *)addr);
	else if (addr & (size - 1))
		force_sig_fault(SIGBUS, BUS_ADRALN, (void __user *)addr);
	return true;
}

static bool lse_emulate_cas(struct pt_regs *regs, u32 insn)
{
	unsigned int size = 1 << (insn >> 30);
	unsigned int rs = (insn >> 16) & 31, rn = (insn >> 5) & 31, rt = insn & 31;
	unsigned long addr = untagged_addr(lse_base(regs, rn));
	void __user *uaddr = (void __user *)addr;
	u64 expected = lse_trunc(pt_regs_read_reg(regs, rs), size);
	u64 new = lse_trunc(pt_regs_read_reg(regs, rt), size);
	u64 cur;
	int err;

	if ((addr & (size - 1)) || !access_ok(uaddr, size))
		return lse_fault(uaddr, addr, 0, size);
	err = lse_cmpxchg(uaddr, size, expected, new, &cur);
	if (err == -EAGAIN)
		return true;	/* re-execute: trap again later */
	if (err)
		return lse_fault(uaddr, addr, err, size);

	pt_regs_write_reg(regs, rs, lse_trunc(cur, size));
	arm64_skip_faulting_instruction(regs, AARCH64_INSN_SIZE);
	return true;
}

static bool lse_emulate_amo(struct pt_regs *regs, u32 insn)
{
	unsigned int size = 1 << (insn >> 30);
	unsigned int rs = (insn >> 16) & 31, rn = (insn >> 5) & 31, rt = insn & 31;
	unsigned int o3 = (insn >> 15) & 1, opc = (insn >> 12) & 7;
	unsigned long addr;
	void __user *uaddr;
	enum lse_op op;
	u64 arg, old, cur;
	int err, tries;

	if (!o3)
		op = opc;
	else if (opc == 0)
		op = LSE_SWP;
	else
		return false;	/* LDAPR and unallocated: not emulated */

	addr = untagged_addr(lse_base(regs, rn));
	uaddr = (void __user *)addr;
	if ((addr & (size - 1)) || !access_ok(uaddr, size))
		return lse_fault(uaddr, addr, 0, size);

	arg = lse_trunc(pt_regs_read_reg(regs, rs), size);
	/* Read the current value, then compare-and-swap until it sticks. */
	err = lse_read(uaddr, size, &old);
	if (err)
		return lse_fault(uaddr, addr, -EFAULT, size);
	for (tries = 0; tries < 64; tries++) {
		u64 new = lse_trunc(lse_apply(op, old, arg, size), size);

		err = lse_cmpxchg(uaddr, size, old, new, &cur);
		if (err == -EFAULT)
			return lse_fault(uaddr, addr, err, size);
		cur = lse_trunc(cur, size);
		if (!err && cur == old)
			break;
		old = cur;
	}
	if (tries == 64)
		return true;	/* heavy contention: re-execute later */

	pt_regs_write_reg(regs, rt, old);
	arm64_skip_faulting_instruction(regs, AARCH64_INSN_SIZE);
	return true;
}

bool try_emulate_lse_atomic(struct pt_regs *regs, u32 insn)
{
	bool done;

	if (!user_mode(regs) || compat_user_mode(regs) ||
	    cpus_have_final_cap(ARM64_HAS_LSE_ATOMICS))
		return false;

	if ((insn & LSE_CAS_MASK) == LSE_CAS_VAL)
		done = lse_emulate_cas(regs, insn);
	else if ((insn & LSE_AMO_MASK) == LSE_AMO_VAL)
		done = lse_emulate_amo(regs, insn);
	else
		return false;

	return done;
}
