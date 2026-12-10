// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/dma-buf.h>
#include <linux/videodev2.h>
#include <linux/ktime.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-core.h>

#define VCAM_MAX_SLOTS 8
#define VCAM_MAX_FRAME_SIZE (16 * 1024 * 1024)

struct vcam_slot {
	bool active;
	u32 width;
	u32 height;
	u32 stride;
	size_t size;
	u8 *data;
};

static struct vcam_slot slots[VCAM_MAX_SLOTS];
static DEFINE_MUTEX(vcam_lock);
static bool vcam_enabled = true;
static u32 frame_counter;
static u32 seq_counter;
static u64 last_ts_ns;

static const s8 prnu_lut[64] = {
	 1, -1,  0,  2, -1,  1,  0, -2,
	-1,  2, -1,  0,  1, -2,  1,  0,
	 0, -1,  2, -1,  0,  1, -1,  2,
	 2,  0, -2,  1, -1,  0,  2, -1,
	-2,  1,  0, -1,  2, -1,  0,  1,
	 1,  0,  1, -2,  0,  2, -1, -1,
	 0,  2, -1,  1, -2,  0,  1, -1,
	-1, -1,  2,  0,  1, -1, -2,  2
};

static struct vcam_slot *vcam_find_slot(u32 w, u32 h, u32 st)
{
	int i, best = -1;
	size_t req = (size_t)(st ? st : w) * h * 3 / 2;
	for (i = 0; i < VCAM_MAX_SLOTS; i++) {
		if (!slots[i].active || !slots[i].data)
			continue;
		if (slots[i].width == w && slots[i].height == h)
			return &slots[i];
		if (best < 0 && slots[i].size >= req)
			best = i;
	}
	return (best >= 0) ? &slots[best] : NULL;
}

static void vcam_isp_copy(u8 *dst, const u8 *src, u32 w, u32 h,
			  u32 dst_st, u32 src_st, u32 seed)
{
	u32 y, x, t = frame_counter++;
	u32 y_src = src_st * h;
	u32 y_dst = dst_st * h;
	u32 uv_h = h / 2;
	u32 cw = min(w, dst_st);
	for (y = 0; y < h; y++) {
		const u8 *sr = src + y * src_st;
		u8 *dr = dst + y * dst_st;
		u32 ridx = ((y + seed) & 7) << 3;
		for (x = 0; x < cw; x++) {
			int v = sr[x];
			int p = prnu_lut[ridx + ((x + seed) & 7)];
			int n = (int)(((x * 13 + y * 7 + t) & 3) - 1);
			v += p + (n >> 1);
			if (v < 16) v = 16;
			else if (v > 235) v = 235;
			dr[x] = (u8)v;
		}
	}
	for (y = 0; y < uv_h; y++) {
		const u8 *sr = src + y_src + y * src_st;
		u8 *dr = dst + y_dst + y * dst_st;
		for (x = 0; x < cw; x++) {
			int cv = sr[x];
			u32 hv = (x * 5 + y * 11 + t) & 7;
			if (hv == 0) cv += 1;
			else if (hv == 4) cv -= 1;
			if (cv < 16) cv = 16;
			else if (cv > 240) cv = 240;
			dr[x] = (u8)cv;
		}
	}
}


static void vcam_scale_crop_nv12(const u8 *src, u32 sw, u32 sh,
                                 u8 *dst, u32 dw, u32 dh, u32 ctr)
{
    u32 cw = sw, ch = sh, ox = 0, oy = 0, x, y;
    s32 ae_drift = (s32)((ctr >> 3) & 3) - 1;
    if ((u64)sw * dh > (u64)dw * sh) {
        cw = (u32)(((u64)sh * dw) / dh) & ~1U;
        ox = ((sw - cw) / 2) & ~1U;
    } else if ((u64)sw * dh < (u64)dw * sh) {
        ch = (u32)(((u64)sw * dh) / dw) & ~1U;
        oy = ((sh - ch) / 2) & ~1U;
    }
    for (y = 0; y < dh; y++) {
        u32 sy = oy + (y * ch) / dh;
        const u8 *srow = src + sy * sw;
        u8 *drow = dst + y * dw;
        for (x = 0; x < dw; x++) {
            u32 sx = ox + (x * cw) / dw;
            s32 v = (s32)srow[sx] + ae_drift;
            if (v < 16) v = 16;
            if (v > 235) v = 235;
            drow[x] = (u8)v;
        }
    }
    for (y = 0; y < dh / 2; y++) {
        u32 sy = (oy / 2) + (y * (ch / 2)) / (dh / 2);
        const u8 *suv = src + sw * sh + sy * sw;
        u8 *duv = dst + dw * dh + y * dw;
        for (x = 0; x < dw; x += 2) {
            u32 sx = (ox + (x * cw) / dw) & ~1U;
            duv[x] = suv[sx];
            duv[x + 1] = suv[sx + 1];
        }
    }
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb,
			 struct v4l2_buffer *b)
{
	struct vcam_slot *slot;
	void *vaddr = NULL;
	struct dma_buf *dbuf = NULL;
	u32 w = 0, h = 0, st = 0, seed = 0;
	size_t bytesused = 0;
	bool mapped = false;
	u64 now_ns, jit;
	if (!vcam_enabled || !vb)
		return;
	if (vb->vb2_queue)
		seed = (u32)(uintptr_t)vb->vb2_queue & 0x3f;
	bytesused = vb2_get_plane_payload(vb, 0);
	if (bytesused < 640 * 480 * 3 / 2)
		return;
	if (bytesused >= 1920 * 1080 * 3 / 2) {
		w = 1920; h = 1080; st = 1920;
	} else if (bytesused >= 1280 * 960 * 3 / 2) {
		w = 1280; h = 960; st = 1280;
	} else if (bytesused >= 1280 * 720 * 3 / 2) {
		w = 1280; h = 720; st = 1280;
	} else if (bytesused >= 960 * 720 * 3 / 2) {
		w = 960; h = 720; st = 960;
	} else {
		w = 640; h = 480; st = 640;
	}
	mutex_lock(&vcam_lock);
	slot = vcam_find_slot(w, h, st);
	if (!slot) {
		mutex_unlock(&vcam_lock);
		return;
	}
	vaddr = vb2_plane_vaddr(vb, 0);
	if (!vaddr && vb->planes[0].dbuf) {
		dbuf = vb->planes[0].dbuf;
		vaddr = dma_buf_vmap(dbuf);
		if (vaddr) mapped = true;
	}
	if (vaddr) {
		u32 sst = slot->stride ? slot->stride : slot->width;
		if (dbuf) dma_buf_begin_cpu_access(dbuf, DMA_FROM_DEVICE);
		vcam_isp_copy((u8 *)vaddr, slot->data, w, h, st, sst, seed);
		if (dbuf) dma_buf_end_cpu_access(dbuf, DMA_TO_DEVICE);
		now_ns = ktime_get_boottime_ns();
		jit = ((u64)(frame_counter * 1103515245U + 12345U) & 0x3ffffULL);
		now_ns += jit;
		if (now_ns <= last_ts_ns) now_ns = last_ts_ns + 1000ULL;
		last_ts_ns = now_ns;
		vb->timestamp = now_ns;
		if (b) {
			b->sequence = ++seq_counter;
			b->field = V4L2_FIELD_NONE;
		}
	}
	if (mapped && dbuf) dma_buf_vunmap(dbuf, vaddr);
	mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *f, const char __user *buf,
			  size_t count, loff_t *ppos)
{
	u32 hdr[4], idx, w, h, st;
	size_t pay;
	if (count == 1) {
		char cmd;
		if (copy_from_user(&cmd, buf, 1)) return -EFAULT;
		if (cmd == '0') vcam_enabled = false;
		else if (cmd == '1') vcam_enabled = true;
		return 1;
	}
	if (count < sizeof(hdr)) return -EINVAL;
	if (copy_from_user(hdr, buf, sizeof(hdr))) return -EFAULT;
	idx = hdr[0]; w = hdr[1]; h = hdr[2];
	st = hdr[3] ? hdr[3] : w;
	pay = count - sizeof(hdr);
	if (idx >= VCAM_MAX_SLOTS || w < 160 || h < 120 ||
	    pay == 0 || pay > VCAM_MAX_FRAME_SIZE)
		return -EINVAL;
	mutex_lock(&vcam_lock);
	if (!slots[idx].data || slots[idx].size < pay) {
		vfree(slots[idx].data);
		slots[idx].data = vmalloc(pay);
		if (!slots[idx].data) {
			slots[idx].active = false;
			slots[idx].size = 0;
			mutex_unlock(&vcam_lock);
			return -ENOMEM;
		}
	}
	if (copy_from_user(slots[idx].data, buf + sizeof(hdr), pay)) {
		mutex_unlock(&vcam_lock);
		return -EFAULT;
	}
	slots[idx].width = w;
	slots[idx].height = h;
	slots[idx].stride = st;
	slots[idx].size = pay;
	slots[idx].active = true;
	vcam_enabled = true;
	mutex_unlock(&vcam_lock);
	return count;
}


static u32 vcam_req_w = 1280;
static u32 vcam_req_h = 960;
static u32 vcam_frame_ctr = 0;

static ssize_t vcam_dev_read(struct file *f, char __user *ubuf,
                             size_t len, loff_t *off)
{
    char msg[64];
    int n;
    if (*off > 0) return 0;
    n = scnprintf(msg, sizeof(msg), "%u %u\n", vcam_req_w, vcam_req_h);
    if (len < (size_t)n) return -EINVAL;
    if (copy_to_user(ubuf, msg, n)) return -EFAULT;
    *off += n;
    return n;
}

static const struct file_operations vcam_fops = {
    .read = vcam_dev_read,
	.owner = THIS_MODULE,
	.write = vcam_write,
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
late_initcall(vcam_inj_init);
