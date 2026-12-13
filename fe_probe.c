// SPDX-License-Identifier: GPL-2.0
/*
 * fe_probe.c - graphics queue producer probe.
 *
 * Frame-event acquisition stage. The vendor loops of this family take
 * the same signal from their userspace halves (GEAS over ioctl,
 * Xiaomi perfmgr likewise), while this engine hooks the submission
 * point directly: it resolves the buffer queue producer's frame
 * submission entry inside /system/lib64/libgui.so from its ELF symbol
 * tables, converts the virtual address into a file offset through the
 * covering PROGBITS section and arms a uprobe on it.  Resolution
 * retries every few seconds while the engine is enabled; the probe is
 * removed whenever the engine is disabled.
 */
#include <linux/compiler.h>
#include <linux/elf.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/namei.h>
#include <linux/pid.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include "fe.h"

#define FE_LIBGUI_PATH		"/system/lib64/libgui.so"

/* the producer method every surface commits frames through */
#define FE_QUEUE_SYMBOL		"_ZN7android19BufferQueueProducer11queueBufferEiRKNS_" \
				"22IGraphicBufferProducer16QueueBufferInputEPNS1_" \
				"17QueueBufferOutputE"

struct fe_probe_desc {
	const char *label;
	const char *symbol;
	struct uprobe_consumer uc;
};

static struct vfsmount *probe_mnt;
static struct dentry *probe_dentry;
static loff_t probe_off;
static bool probe_on;

static int fe_uprobe_hit(struct uprobe_consumer *uc, struct pt_regs *regs);

static struct fe_probe_desc fe_probes[] = {
	{
		.label = "gfx_queue_commit",
		.symbol = FE_QUEUE_SYMBOL,
		.uc = { .handler = fe_uprobe_hit },
	},
};

/*
 * uprobe hit, atomic context.  The producer passes its instance as the
 * first argument; that pointer identifies the surface.  The event is
 * handed to the engine workqueue with the submitting process id.
 */
static int fe_uprobe_hit(struct uprobe_consumer *uc, struct pt_regs *regs)
{
	u64 surf = regs->regs[0];

	atomic64_inc(&fe_st_events);

	if (timekeeping_suspended)
		return 0;

	fe_frame_report(task_tgid(current), current->tgid, surf, ktime_get_ns());
	return 0;
}

/* validate the ELF identity, section counts and section table bounds */
static bool fe_elf_header_ok(const Elf64_Ehdr *eh, u64 fsize)
{
	if (memcmp(eh->e_ident, ELFMAG, SELFMAG) != 0)
		return false;
	if (eh->e_ident[EI_CLASS] != ELFCLASS64)
		return false;
	if (eh->e_ident[EI_DATA] != ELFDATA2LSB)
		return false;
	if (eh->e_ident[EI_VERSION] != EV_CURRENT)
		return false;
	if (eh->e_shnum < 1 || eh->e_shnum > 0x200)
		return false;
	if (eh->e_shstrndx < 1 || eh->e_shstrndx >= eh->e_shnum)
		return false;
	if (eh->e_shentsize != sizeof(Elf64_Shdr))
		return false;
	/* the section table must live inside the file */
	if (eh->e_shoff == 0 || eh->e_shoff >= fsize)
		return false;
	if ((u64)eh->e_shnum * sizeof(Elf64_Shdr) > fsize - eh->e_shoff)
		return false;
	return true;
}

static int fe_read_exact(struct file *f, void *buf, size_t len, loff_t pos)
{
	loff_t p = pos;
	ssize_t rd;

	rd = kernel_read(f, buf, len, &p);
	if (rd == (ssize_t)len)
		return 0;
	return rd < 0 ? rd : -EBADF;
}

/*
 * Walk the symbol tables for an exact mangled match and translate the
 * virtual address into a file offset via the containing PROGBITS
 * section.  Returns 0 when the symbol is not found.
 */
static loff_t fe_symbol_offset(struct file *f, const Elf64_Ehdr *eh,
			       u64 fsize, const char *want)
{
	Elf64_Shdr *shdrs;
	loff_t found = 0;
	size_t want_len = strlen(want);
	u32 i;
	u64 j;

	shdrs = kvmalloc(eh->e_shnum * sizeof(*shdrs), GFP_KERNEL);
	if (!shdrs)
		return 0;
	if (fe_read_exact(f, shdrs, eh->e_shnum * sizeof(*shdrs), eh->e_shoff))
		goto out_free;

	for (i = 0; i < eh->e_shnum && !found; i++) {
		const Elf64_Shdr *sh = &shdrs[i];
		const Elf64_Shdr *strsh;
		Elf64_Sym *syms;
		char *strs;
		u64 count;

		if (sh->sh_type != SHT_SYMTAB && sh->sh_type != SHT_DYNSYM)
			continue;
		if (sh->sh_entsize != sizeof(Elf64_Sym) || !sh->sh_size ||
		    sh->sh_size % sizeof(Elf64_Sym) || sh->sh_link >= eh->e_shnum)
			continue;
		if (!sh->sh_offset || sh->sh_offset >= fsize ||
		    sh->sh_size > fsize - sh->sh_offset)
			continue;

		strsh = &shdrs[sh->sh_link];
		if (strsh->sh_type != SHT_STRTAB || !strsh->sh_size ||
		    strsh->sh_offset >= fsize ||
		    strsh->sh_size > fsize - strsh->sh_offset)
			continue;

		syms = kvmalloc(sh->sh_size, GFP_KERNEL);
		strs = kvmalloc(strsh->sh_size, GFP_KERNEL);
		if (!syms || !strs) {
			kvfree(syms);
			kvfree(strs);
			continue;
		}
		if (fe_read_exact(f, syms, sh->sh_size, sh->sh_offset) ||
		    fe_read_exact(f, strs, strsh->sh_size, strsh->sh_offset)) {
			kvfree(syms);
			kvfree(strs);
			continue;
		}

		count = sh->sh_size / sizeof(Elf64_Sym);
		for (j = 0; j < count; j++) {
			const Elf64_Sym *sym = &syms[j];
			u32 k;

			if (!sym->st_value || !sym->st_name)
				continue;
			if (ELF64_ST_TYPE(sym->st_info) != STT_FUNC)
				continue;
			if (sym->st_name >= strsh->sh_size)
				continue;
			if (strsh->sh_size - sym->st_name <= want_len ||
			    memcmp(strs + sym->st_name, want, want_len + 1))
				continue;

			for (k = 0; k < eh->e_shnum; k++) {
				const Elf64_Shdr *sec = &shdrs[k];

				if (sec->sh_type != SHT_PROGBITS || !sec->sh_size)
					continue;
				if (sec->sh_offset >= fsize ||
				    sec->sh_size > fsize - sec->sh_offset)
					continue;
				if (sym->st_value < sec->sh_addr)
					continue;
				if (sym->st_value - sec->sh_addr >= sec->sh_size)
					continue;
				found = sec->sh_offset +
					(sym->st_value - sec->sh_addr);
				break;
			}
			break;
		}

		kvfree(syms);
		kvfree(strs);
	}

out_free:
	kvfree(shdrs);
	return found;
}

static int fe_probe_arm(loff_t off)
{
	struct path path;
	int ret;

	ret = kern_path(FE_LIBGUI_PATH, LOOKUP_FOLLOW, &path);
	if (ret)
		return ret;

	ret = uprobe_register(d_inode(path.dentry), off, &fe_probes[0].uc);
	if (ret) {
		path_put(&path);
		return ret;
	}

	probe_mnt = path.mnt;
	probe_dentry = path.dentry;
	WRITE_ONCE(probe_off, off);
	WRITE_ONCE(probe_on, true);
	return 0;
}

void fe_probe_teardown(void)
{
	if (!READ_ONCE(probe_on))
		return;

	if (probe_dentry) {
		uprobe_unregister(d_inode(probe_dentry), READ_ONCE(probe_off),
				  &fe_probes[0].uc);
		dput(probe_dentry);
	}
	if (probe_mnt)
		mntput(probe_mnt);

	WRITE_ONCE(probe_on, false);
	probe_dentry = NULL;
	probe_mnt = NULL;
	WRITE_ONCE(probe_off, 0);
}

/*
 * Registration worker: parse the library, arm the probe, and requeue
 * itself after a delay until the engine is disabled or it succeeds.
 */
void fe_probe_work_fn(struct work_struct *work)
{
	struct file *f;
	loff_t off = 0;
	int err = 0;

	if (!READ_ONCE(fe_enabled) || READ_ONCE(probe_on))
		return;

	atomic64_inc(&fe_st_attempts);

	f = filp_open(FE_LIBGUI_PATH, O_RDONLY, 0);
	if (IS_ERR(f)) {
		err = PTR_ERR(f);
	} else {
		Elf64_Ehdr *eh;
		u64 fsize = i_size_read(file_inode(f));

		eh = kvmalloc(sizeof(*eh), GFP_KERNEL);
		if (!eh) {
			err = -ENOMEM;
		} else {
			err = fe_read_exact(f, eh, sizeof(*eh), 0);
			if (!err && fe_elf_header_ok(eh, fsize))
				off = fe_symbol_offset(f, eh, fsize,
						       fe_probes[0].symbol);
			else if (!err)
				err = -EINVAL;
			kvfree(eh);
		}
		filp_close(f, NULL);
	}

	if (off)
		err = fe_probe_arm(off);
	else if (!err)
		err = -ENOENT;

	if (!err) {
		pr_info("fe: probe '%s' armed at 0x%llx\n",
			fe_probes[0].label, (u64)off);
		return;
	}

	atomic64_inc(&fe_st_failures);
	if (READ_ONCE(fe_enabled))
		queue_delayed_work(system_unbound_wq, &fe_probe_dwork,
				   FE_PROBE_RETRY_JF);
	pr_info_ratelimited("fe: probe '%s' unresolved: %d\n",
			    fe_probes[0].label, err);
}

int fe_probe_status(struct seq_file *m)
{
	seq_printf(m, "probe label=%s armed=%d offset=0x%llx\n",
		   fe_probes[0].label, READ_ONCE(probe_on),
		   (u64)READ_ONCE(probe_off));
	return 0;
}
