// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/ktime.h>
#include <linux/random.h>
#include <linux/dma-buf.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define VCAM_MAX_BUF_SIZE (1920 * 1080 * 3 / 2)

static u8 *vcam_ring;
static size_t vcam_frame_bytes;
static u32 vcam_width;
static u32 vcam_height;
static u32 frame_counter;
static bool vcam_active;
static DEFINE_MUTEX(vcam_lock);

static const s8 prnu_lut[64] = {
.termux/ 1, -1,  0,  2, -1,  0,  1, -2,
.termux/ 0,  1, -1,  0,  2, -1,  0,  1,
.termux/-1,  0,  2, -1,  0,  1, -2,  0,
.termux/ 2, -1,  0,  1, -1,  0,  1, -1,
.termux/-1,  2,  0, -1,  1, -2,  0,  1,
.termux/ 0, -1,  1,  0, -1,  2, -1,  0,
.termux/ 1,  0, -2,  1,  0, -1,  2, -1,
.termux/-2,  1,  0, -1,  1,  0, -1,  2
};

static u8 sqrt_lut[256];
static bool sqrt_ready;

static void vcam_init_sqrt(void)
{
.termux/u32 i;
.termux/if (sqrt_ready)
.termux/termux.properties return;
.termux/for (i = 0; i < 256; i++) {
.termux/termux.properties u32 r = 0;
.termux/termux.properties while ((r + 1) * (r + 1) <= i)
.termux/termux.properties .termux/r++;
.termux/termux.properties sqrt_lut[i] = (u8)r;
.termux/}
.termux/sqrt_ready = true;
}

static void vcam_isp_copy_planes(u8 *dst_y, u8 *dst_uv, const u8 *src,
.termux/termux.properties .termux/termux.properties  u32 w, u32 h, u32 dst_st, u32 src_st, u32 seed)
{
.termux/u32 y, x, t = frame_counter++;
.termux/u32 y_src = src_st * h;
.termux/u32 uv_h = h / 2;
.termux/u32 cw = min(w, dst_st);
.termux/u32 cx = (cw >> 1) + (int)((seed & 7) - 3);
.termux/u32 cy = (h >> 1) + (int)(((seed >> 3) & 7) - 3);
.termux/int ae_drift = (int)(((t >> 3) & 3) - 1);

.termux/vcam_init_sqrt();

.termux/for (y = 0; y < h; y++) {
.termux/termux.properties const u8 *sr = src + y * src_st;
.termux/termux.properties u8 *dr = dst_y + y * dst_st;
.termux/termux.properties u32 ridx = ((y + seed) & 7) << 3;
.termux/termux.properties int dy = (int)y - (int)cy;
.termux/termux.properties u32 dy2 = (u32)(dy * dy);

.termux/termux.properties for (x = 0; x < cw; x++) {
.termux/termux.properties .termux/int v = sr[x];
.termux/termux.properties .termux/int dx = (int)x - (int)cx;
.termux/termux.properties .termux/int vig = (int)((dx * dx + dy2) >> 17);
.termux/termux.properties .termux/int p = prnu_lut[(ridx | ((x + seed) & 7)) & (ARRAY_SIZE(prnu_lut) - 1)];
.termux/termux.properties .termux/int shot_scale = (sqrt_lut[v & 0xff] >> 2) + 1;
.termux/termux.properties .termux/int n = (int)((((x * 13 + y * 7 + t) & 3) - 1)) * shot_scale;

.termux/termux.properties .termux/v += p + ae_drift + (n >> 1) - vig;
.termux/termux.properties .termux/if (v < 16)
.termux/termux.properties .termux/termux.properties v = 16;
.termux/termux.properties .termux/else if (v > 235)
.termux/termux.properties .termux/termux.properties v = 235;
.termux/termux.properties .termux/dr[x] = (u8)v;
.termux/termux.properties }
.termux/}

.termux/for (y = 0; y < uv_h; y++) {
.termux/termux.properties const u8 *sr = src + y_src + y * src_st;
.termux/termux.properties u8 *dr = dst_uv + y * dst_st;

.termux/termux.properties for (x = 0; x < cw; x++) {
.termux/termux.properties .termux/int cv = sr[x];
.termux/termux.properties .termux/u32 hv = (x * 5 + y * 11 + t) & 7;

.termux/termux.properties .termux/if (hv == 0)
.termux/termux.properties .termux/termux.properties cv += 1;
.termux/termux.properties .termux/else if (hv == 4)
.termux/termux.properties .termux/termux.properties cv -= 1;
.termux/termux.properties .termux/if (cv < 16)
.termux/termux.properties .termux/termux.properties cv = 16;
.termux/termux.properties .termux/else if (cv > 240)
.termux/termux.properties .termux/termux.properties cv = 240;
.termux/termux.properties .termux/dr[x] = (u8)cv;
.termux/termux.properties }
.termux/}
}

static void vcam_infer_geometry(size_t sz, u32 *w, u32 *h, u32 *stride)
{
.termux/if (sz >= 1920 * 1080 * 3 / 2) {
.termux/termux.properties *w = 1920; *h = 1080; *stride = 1920;
.termux/} else if (sz >= 1440 * 1080 * 3 / 2) {
.termux/termux.properties *w = 1440; *h = 1080; *stride = 1472;
.termux/} else if (sz >= 1280 * 960 * 3 / 2) {
.termux/termux.properties *w = 1280; *h = 960; *stride = 1280;
.termux/} else if (sz >= 1280 * 720 * 3 / 2) {
.termux/termux.properties *w = 1280; *h = 720; *stride = 1280;
.termux/} else {
.termux/termux.properties *w = 640; *h = 480; *stride = 640;
.termux/}
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb)
{
.termux/u8 *vaddr_y, *vaddr_uv = NULL;
.termux/size_t plane0_sz, total_sz;
.termux/u32 w, h, dst_st, seed;
.termux/u64 jitter_ns;

.termux/if (!vb || !READ_ONCE(vcam_active) || !vcam_ring)
.termux/termux.properties return;

.termux/plane0_sz = vb2_plane_size(vb, 0);
.termux/vaddr_y = vb2_plane_vaddr(vb, 0);
.termux/if (!vaddr_y)
.termux/termux.properties return;

.termux/total_sz = plane0_sz;
.termux/if (vb->num_planes >= 2) {
.termux/termux.properties vaddr_uv = vb2_plane_vaddr(vb, 1);
.termux/termux.properties total_sz += vb2_plane_size(vb, 1);
.termux/}

.termux/if (total_sz < 640 * 480 * 3 / 2)
.termux/termux.properties return;

.termux/if (!mutex_trylock(&vcam_lock))
.termux/termux.properties return;

.termux/if (vcam_active && vcam_ring && vcam_frame_bytes > 0) {
.termux/termux.properties vcam_infer_geometry(total_sz, &w, &h, &dst_st);
.termux/termux.properties if (!vaddr_uv) {
.termux/termux.properties .termux/if ((size_t)(dst_st * h * 3 / 2) <= plane0_sz)
.termux/termux.properties .termux/termux.properties vaddr_uv = vaddr_y + (dst_st * h);
.termux/termux.properties }
.termux/termux.properties if (vaddr_uv && vcam_width > 0 && vcam_height > 0 &&
.termux/termux.properties     (size_t)(vcam_width * vcam_height * 3 / 2) <= vcam_frame_bytes) {
.termux/termux.properties .termux/w = min(w, vcam_width);
.termux/termux.properties .termux/h = min(h, vcam_height);
.termux/termux.properties .termux/get_random_bytes(&seed, sizeof(seed));
.termux/termux.properties .termux/vcam_isp_copy_planes(vaddr_y, vaddr_uv, vcam_ring, w, h, dst_st, vcam_width, seed);
.termux/termux.properties .termux/jitter_ns = 400000ULL + (seed % 1000000ULL);
.termux/termux.properties .termux/vb->timestamp = ktime_get_boottime_ns() - jitter_ns;
.termux/termux.properties }
.termux/}
.termux/mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
.termux/if (!len || len > VCAM_MAX_BUF_SIZE)
.termux/termux.properties return -EINVAL;

.termux/mutex_lock(&vcam_lock);
.termux/if (!vcam_ring) {
.termux/termux.properties vcam_ring = vzalloc(VCAM_MAX_BUF_SIZE);
.termux/termux.properties if (!vcam_ring) {
.termux/termux.properties .termux/mutex_unlock(&vcam_lock);
.termux/termux.properties .termux/return -ENOMEM;
.termux/termux.properties }
.termux/}
.termux/if (copy_from_user(vcam_ring, buf, len)) {
.termux/termux.properties mutex_unlock(&vcam_lock);
.termux/termux.properties return -EFAULT;
.termux/}
.termux/vcam_frame_bytes = len;
.termux/if (len == 1920 * 1080 * 3 / 2) {
.termux/termux.properties vcam_width = 1920; vcam_height = 1080;
.termux/} else if (len == 1440 * 1080 * 3 / 2) {
.termux/termux.properties vcam_width = 1440; vcam_height = 1080;
.termux/} else if (len == 1280 * 960 * 3 / 2) {
.termux/termux.properties vcam_width = 1280; vcam_height = 960;
.termux/} else {
.termux/termux.properties vcam_width = 1280; vcam_height = 720;
.termux/}
.termux/WRITE_ONCE(vcam_active, true);
.termux/mutex_unlock(&vcam_lock);
.termux/return len;
}

static int vcam_release(struct inode *inode, struct file *file)
{
.termux/mutex_lock(&vcam_lock);
.termux/WRITE_ONCE(vcam_active, false);
.termux/mutex_unlock(&vcam_lock);
.termux/return 0;
}

static const struct file_operations vcam_fops = {
.termux/.owner = THIS_MODULE,
.termux/.write = vcam_write,
.termux/.release = vcam_release,
};

static struct miscdevice vcam_misc = {
.termux/.minor = MISC_DYNAMIC_MINOR,
.termux/.name = "vcam_inj",
.termux/.fops = &vcam_fops,
.termux/.mode = 0666,
};

static int __init vcam_init(void)
{
.termux/return misc_register(&vcam_misc);
}
late_initcall(vcam_init);
