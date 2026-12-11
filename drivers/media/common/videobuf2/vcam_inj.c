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
#include <linux/dma-direction.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define VCAM_MAX_W 1920
#define VCAM_MAX_H 1080
#define VCAM_MAX_NV12_SIZE (VCAM_MAX_W * VCAM_MAX_H * 3 / 2)
#define VCAM_MAGIC 0x5643414D
#define VCAM_FLAG_MIRROR_X (1U << 0)
#define VCAM_FLAG_SWAP_UV  (1U << 1)

struct vcam_frame_hdr {
__u32 magic;
__u32 width;
__u32 height;
__u32 format;
__u32 camera_id;
__u32 flags;
};

static DEFINE_MUTEX(vcam_lock);
static u8 *vcam_buf;
static u32 vcam_w;
static u32 vcam_h;
static u32 vcam_cam_id;
static u32 vcam_flags;
static bool vcam_active;
static u32 vcam_frame_seq;

static const u8 sqrt_lut[256] = {
0, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 4, 4, 4,
4, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 6,
6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7,
7, 7, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8,
8, 8, 8, 8, 8, 8, 8, 8, 8, 9, 9, 9, 9, 9, 9, 9,
9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 9, 10, 10, 10, 10, 10,
10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 11,
11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11,
11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12,
12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 13, 13,
13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13, 13,
13, 13, 13, 13, 13, 13, 13, 14, 14, 14, 14, 14, 14, 14, 14, 14,
14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
14, 14, 14, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15,
15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15,
15, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16
};

static const s8 prnu_lut[64] = {
1, -1, 0, 2, -2, 1, 0, -1, 2, 0, -1, 1, -2, 1, 0, 1,
-1, 2, -1, 0, 1, -2, 1, 0, -1, 1, 2, -1, 0, -2, 1, 0,
0, 1, -2, 1, 0, -1, 2, -1, 1, 0, -1, 2, -2, 1, 0, -1,
2, -1, 0, 1, -1, 2, -2, 1, 0, -1, 1, 0, -2, 1, -1, 2
};

static inline u32 vcam_prng(u32 *state)
{
u32 x = *state;
x ^= x << 13;
x ^= x >> 17;
x ^= x << 5;
*state = x;
return x;
}

static u32 exynos_stride_align(u32 w)
{
if (w == 1440)
return 1472;
return ALIGN(w, 64);
}

static void vcam_isp_copy_planes(u8 *dst_y, u32 dst_y_stride,
 u8 *dst_uv, u32 dst_uv_stride,
 u32 dst_w, u32 dst_h)
{
u32 x, y;
u32 seed;
s32 ae_drift;
u32 half_w = dst_w >> 1;
u32 half_h = dst_h >> 1;
bool mirror_x = (vcam_flags & VCAM_FLAG_MIRROR_X) != 0;
bool swap_uv = (vcam_flags & VCAM_FLAG_SWAP_UV) != 0;

if (!vcam_buf || !vcam_w || !vcam_h || !dst_y)
return;

vcam_frame_seq++;
seed = 0x9E3779B9U ^ (vcam_frame_seq * 2654435761U) ^ get_random_u32();
ae_drift = (s32)((vcam_frame_seq & 31) - 16) >> 3;

for (y = 0; y < dst_h; y++) {
u32 sy = (y * vcam_h) / dst_h;
const u8 *src_row = vcam_buf + (sy * vcam_w);
u8 *dst_row = dst_y + (y * dst_y_stride);
s32 dy = (s32)y - (s32)half_h;
u32 dy2 = (u32)(dy * dy);

for (x = 0; x < dst_w; x++) {
u32 sx = (x * vcam_w) / dst_w;
s32 val;
u32 r = vcam_prng(&seed);
s32 shot, prnu, dx, vig;
u32 r2, max_r2;

if (mirror_x)
sx = (vcam_w - 1) - sx;

val = (s32)src_row[sx];
shot = ((s32)(r & 7) - 3) * (s32)sqrt_lut[val & 255] >> 3;
prnu = (s32)prnu_lut[(x + y * 7) & 63];
dx = (s32)x - (s32)half_w;
r2 = (u32)(dx * dx) + dy2;
max_r2 = (half_w * half_w) + (half_h * half_h) + 1;
vig = (s32)((r2 * 14) / max_r2);

val = val + shot + prnu + ae_drift - vig;
if (val < 16)
val = 16;
else if (val > 235)
val = 235;
dst_row[x] = (u8)val;
}
}

if (dst_uv) {
const u8 *src_uv_base = vcam_buf + (vcam_w * vcam_h);
u32 src_half_w = vcam_w >> 1;
u32 src_half_h = vcam_h >> 1;

for (y = 0; y < half_h; y++) {
u32 sy = (y * src_half_h) / half_h;
const u8 *s_row = src_uv_base + (sy * vcam_w);
u8 *d_row = dst_uv + (y * dst_uv_stride);

for (x = 0; x < half_w; x++) {
u32 sx_pair = (x * src_half_w) / half_w;
u32 sx;
u32 r = vcam_prng(&seed);
s32 u, v;

if (mirror_x)
sx_pair = (src_half_w - 1) - sx_pair;
sx = sx_pair << 1;

u = (s32)s_row[sx] + ((s32)(r & 3) - 1);
v = (s32)s_row[sx + 1] + ((s32)((r >> 2) & 3) - 1);

if (u < 16)
u = 16;
else if (u > 240)
u = 240;
if (v < 16)
v = 16;
else if (v > 240)
v = 240;

if (swap_uv) {
d_row[x << 1] = (u8)v;
d_row[(x << 1) + 1] = (u8)u;
} else {
d_row[x << 1] = (u8)u;
d_row[(x << 1) + 1] = (u8)v;
}
}
}
}
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb)
{
u8 *y_ptr;
u8 *uv_ptr = NULL;
unsigned long y_size;
u32 w = 640, h = 480, stride;
u64 jitter_ns;
struct dma_buf *dbuf0 = NULL;
struct dma_buf *dbuf1 = NULL;

if (!vcam_active || !vb)
return;

if (!mutex_trylock(&vcam_lock))
return;

if (!vcam_active || !vcam_buf) {
mutex_unlock(&vcam_lock);
return;
}

y_ptr = vb2_plane_vaddr(vb, 0);
y_size = vb2_get_plane_payload(vb, 0);
if (!y_size)
y_size = vb2_plane_size(vb, 0);

if (y_ptr && y_size >= 640 * 480) {
if (y_size >= 1920 * 1080) {
w = 1920;
h = 1080;
} else if (y_size >= 1440 * 1080) {
w = 1440;
h = 1080;
} else if (y_size >= 1280 * 720) {
w = 1280;
h = 720;
}
stride = exynos_stride_align(w);

dbuf0 = vb->planes[0].dbuf;
if (dbuf0)
dma_buf_begin_cpu_access(dbuf0, DMA_TO_DEVICE);

if (vb->num_planes >= 2) {
uv_ptr = vb2_plane_vaddr(vb, 1);
dbuf1 = vb->planes[1].dbuf;
if (dbuf1)
dma_buf_begin_cpu_access(dbuf1, DMA_TO_DEVICE);
} else if (y_size >= (stride * h * 3) / 2) {
uv_ptr = y_ptr + (stride * h);
}

vcam_isp_copy_planes(y_ptr, stride, uv_ptr, stride, w, h);

if (dbuf1)
dma_buf_end_cpu_access(dbuf1, DMA_TO_DEVICE);
if (dbuf0)
dma_buf_end_cpu_access(dbuf0, DMA_TO_DEVICE);

jitter_ns = 400000ULL + (get_random_u32() % 1000000ULL);
vb->timestamp = ktime_get_boottime_ns() - jitter_ns;
}

mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *file, const char __user *buf,
  size_t count, loff_t *ppos)
{
struct vcam_frame_hdr hdr;
size_t payload_len;

if (count < sizeof(hdr))
return -EINVAL;

if (copy_from_user(&hdr, buf, sizeof(hdr)))
return -EFAULT;

if (hdr.magic != VCAM_MAGIC || hdr.width == 0 || hdr.height == 0 ||
    hdr.width > VCAM_MAX_W || hdr.height > VCAM_MAX_H)
return -EINVAL;

payload_len = (size_t)hdr.width * hdr.height * 3 / 2;
if (count < sizeof(hdr) + payload_len || payload_len > VCAM_MAX_NV12_SIZE)
return -EINVAL;

mutex_lock(&vcam_lock);
if (!vcam_buf) {
vcam_buf = vzalloc(VCAM_MAX_NV12_SIZE);
if (!vcam_buf) {
mutex_unlock(&vcam_lock);
return -ENOMEM;
}
}

if (copy_from_user(vcam_buf, buf + sizeof(hdr), payload_len)) {
mutex_unlock(&vcam_lock);
return -EFAULT;
}

vcam_w = hdr.width;
vcam_h = hdr.height;
vcam_cam_id = hdr.camera_id;
vcam_flags = hdr.flags;
vcam_active = true;
mutex_unlock(&vcam_lock);

return count;
}

static int vcam_release(struct inode *inode, struct file *file)
{
mutex_lock(&vcam_lock);
vcam_active = false;
mutex_unlock(&vcam_lock);
return 0;
}

static const struct file_operations vcam_fops = {
.owner = THIS_MODULE,
.write = vcam_write,
.release = vcam_release,
};

static struct miscdevice vcam_misc = {
.minor = MISC_DYNAMIC_MINOR,
.name = "vcam_inj",
.fops = &vcam_fops,
.mode = 0660,
};

static int __init vcam_inj_init(void)
{
return misc_register(&vcam_misc);
}

static void __exit vcam_inj_exit(void)
{
misc_deregister(&vcam_misc);
if (vcam_buf)
vfree(vcam_buf);
}

module_init(vcam_inj_init);
module_exit(vcam_inj_exit);
MODULE_LICENSE("GPL");

// build-id: 1797014354
