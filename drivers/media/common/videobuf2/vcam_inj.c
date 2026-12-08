// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <media/videobuf2-core.h>

#define VCAM_MAX_SZ (8U * 1024U * 1024U)
#define VCAM_DEF_SZ (1280U * 720U * 3U / 2U)

static unsigned int vcam_frame_size = VCAM_DEF_SZ;
module_param(vcam_frame_size, uint, 0644);

static DEFINE_MUTEX(vcam_lock);
static u8 *vcam_ready;
static u8 *vcam_stage;
static size_t vcam_rlen;
static size_t vcam_soff;
static bool vcam_on;

void vcam_inj_hook(struct vb2_buffer *vb);

static int vcam_alloc(void)
{
	if (!vcam_ready) {
		vcam_ready = vzalloc(VCAM_MAX_SZ);
		if (!vcam_ready)
			return -ENOMEM;
	}
	if (!vcam_stage) {
		vcam_stage = vzalloc(VCAM_MAX_SZ);
		if (!vcam_stage)
			return -ENOMEM;
	}
	return 0;
}

static int vcam_open(struct inode *ino, struct file *fp)
{
	int r;

	mutex_lock(&vcam_lock);
	r = vcam_alloc();
	if (!r)
		vcam_soff = 0;
	mutex_unlock(&vcam_lock);
	return r;
}

static ssize_t vcam_read(struct file *fp, char __user *ubuf, size_t cnt, loff_t *pos)
{
	char b[64];
	int n = scnprintf(b, sizeof(b), "active=%d frame_size=%u ready=%zu\n", READ_ONCE(vcam_on) ? 1 : 0, vcam_frame_size, vcam_rlen);

	return simple_read_from_buffer(ubuf, cnt, pos, b, n);
}

static ssize_t vcam_write(struct file *fp, const char __user *ubuf, size_t cnt, loff_t *pos)
{
	size_t fsz, done = 0;
	int r;

	if (!cnt)
		return 0;
	mutex_lock(&vcam_lock);
	r = vcam_alloc();
	if (r) {
		mutex_unlock(&vcam_lock);
		return r;
	}
	fsz = vcam_frame_size;
	if (!fsz || fsz > VCAM_MAX_SZ)
		fsz = VCAM_DEF_SZ;
	while (done < cnt) {
		size_t sp = fsz - vcam_soff;
		size_t ch = min_t(size_t, cnt - done, sp);

		if (copy_from_user(vcam_stage + vcam_soff, ubuf + done, ch)) {
			mutex_unlock(&vcam_lock);
			return -EFAULT;
		}
		vcam_soff += ch;
		done += ch;
		if (vcam_soff >= fsz) {
			u8 *t = vcam_ready;

			vcam_ready = vcam_stage;
			vcam_stage = t;
			vcam_rlen = fsz;
			vcam_soff = 0;
			WRITE_ONCE(vcam_on, true);
		}
	}
	mutex_unlock(&vcam_lock);
	return (ssize_t)done;
}

static int vcam_rel(struct inode *ino, struct file *fp)
{
	mutex_lock(&vcam_lock);
	vcam_soff = 0;
	vcam_rlen = 0;
	WRITE_ONCE(vcam_on, false);
	mutex_unlock(&vcam_lock);
	return 0;
}

void vcam_inj_hook(struct vb2_buffer *vb)
{
	size_t psz, clen;
	void *dst;

	if (!vb || !READ_ONCE(vcam_on) || vb->num_planes == 0)
		return;
	if (vb->vb2_queue && vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE && vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return;
	if (!mutex_trylock(&vcam_lock))
		return;
	if (!vcam_on || !vcam_ready || !vcam_rlen)
		goto out;
	psz = vb2_plane_size(vb, 0);
	clen = min_t(size_t, vcam_rlen, psz);
	if (!clen)
		goto out;
	dst = vb2_plane_vaddr(vb, 0);
	if (dst) {
		memcpy(dst, vcam_ready, clen);
	} else if (vb->planes[0].dbuf) {
		struct dma_buf *db = vb->planes[0].dbuf;
		void *va = dma_buf_vmap(db);

		if (va) {
			dma_buf_begin_cpu_access(db, DMA_TO_DEVICE);
			memcpy(va, vcam_ready, clen);
			dma_buf_end_cpu_access(db, DMA_TO_DEVICE);
			dma_buf_vunmap(db, va);
		}
	}
out:
	mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_hook);

static const struct file_operations vcam_fops = {
	.owner = THIS_MODULE,
	.open = vcam_open,
	.read = vcam_read,
	.write = vcam_write,
	.release = vcam_rel,
	.llseek = noop_llseek,
};

static struct miscdevice vcam_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vcam_inj",
	.fops = &vcam_fops,
	.mode = 0666,
};

static int __init vcam_inj_init(void)
{
	return misc_register(&vcam_misc);
}
device_initcall(vcam_inj_init);
