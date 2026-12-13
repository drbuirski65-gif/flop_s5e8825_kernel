#include <linux/string.h>
#include <linux/kernel.h>
#include <linux/slab.h>
// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>


/* VCAM_LOCK_SPOOF: Force locked bootloader & Knox 0x0 in /proc/cmdline */
static void vcam_sanitize_cmdline(char *buf)
{
	static const char * const reps[][2] = {
		{ "androidboot.verifiedbootstate=orange", "androidboot.verifiedbootstate=green " },
		{ "androidboot.verifiedbootstate=yellow", "androidboot.verifiedbootstate=green " },
		{ "androidboot.verifiedbootstate=red",    "androidboot.verifiedbootstate=green"  },
		{ "androidboot.vbmeta.device_state=unlocked", "androidboot.vbmeta.device_state=locked  " },
		{ "androidboot.flash.locked=0", "androidboot.flash.locked=1" },
		{ "androidboot.warranty_bit=1", "androidboot.warranty_bit=0" },
		{ "androidboot.veritymode=disabled", "androidboot.veritymode=enforcing" },
	};
	int i;
	for (i = 0; i < ARRAY_SIZE(reps); i++) {
		char *hit = strstr(buf, reps[i][0]);
		if (hit) {
			size_t n = strlen(reps[i][0]);
			size_t r = strlen(reps[i][1]);
			if (r <= n)
				memcpy(hit, reps[i][1], r);
		}
	}
}

static int cmdline_proc_show(struct seq_file *m, void *v)
{
	{ char *tmp = kstrdup(saved_command_line, GFP_KERNEL); if (tmp) { vcam_sanitize_cmdline(tmp); seq_puts(m, tmp); kfree(tmp); } else { seq_puts(m, saved_command_line); } }
	seq_putc(m, '\n');
	return 0;
}

static int __init proc_cmdline_init(void)
{
	proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	return 0;
}
fs_initcall(proc_cmdline_init);
