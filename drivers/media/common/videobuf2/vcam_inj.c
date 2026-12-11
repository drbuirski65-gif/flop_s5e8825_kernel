// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/random.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define VCAM_MAX_W 1920
#define VCAM_MAX_H 1080
#define VCAM_MAX_NV12_SIZE (VCAM_MAX_W * VCAM_MAX_H * 3 / 2)
#define VCAM_MAGIC 0x5643414D
#define VCAM_FLAG_MIRROR_X    (1U << 0)
#define VCAM_FLAG_SWAP_UV     (1U << 1)
#define VCAM_FLAG_ROT90       (1U << 2)
#define VCAM_FLAG_ROT180      (1U << 3)
#define VCAM_FLAG_ROT270      (1U << 4)
#define VCAM_FLAG_HOLD_STATIC (1U << 5)

struct vcam_frame_hdr {
__u32 magic;
__u32 width;
__u32 height;
__u32 format;
__u32 camera_id;
__u32 flags;
};

struct vcam_slot {
struct mutex lock;
u8 *buf;
u32 w;
u32 h;
u32 cam_id;
u32 flags;
bool valid;
};

static DEFINE_MUTEX(vcam_write_lock);
static struct vcam_slot vcam_slots[2];
static atomic_t vcam_front = ATOMIC_INIT(0);
static bool vcam_active;
static u32 vcam_frame_seq;
static u64 vcam_last_ts;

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

static const s8 prnu_lut[256] = {
1, -1, 0, 2, -2, 1, 0, -1, 2, 0, -1, 1, -2, 1, 0, 1,
-1, 2, -1, 0, 1, -2, 1, 0, -1, 1, 2, -1, 0, -2, 1, 0,
0, 1, -2, 1, 0, -1, 2, -1, 1, 0, -1, 2, -2, 1, 0, -1,
2, -1, 0, 1, -1, 2, -2, 1, 0, -1, 1, 0, -2, 1, -1, 2,
-1, 0, 1, -2, 2, -1, 1, 0, -2, 1, 0, -1, 1, 2, -1, 0,
1, -2, 0, 1, -1, 2, 0, -1, 1, -2, 2, 0, -1, 1, 0, -1,
0, 2, -1, 1, -2, 0, 1, -1, 2, -1, 1, -2, 0, 1, -1, 0,
-2, 1, 0, -1, 1, 0, -2, 2, -1, 0, 1, -1, 2, -2, 0, 1,
2, 0, -1, 1, -1, 2, -2, 0, 1, -1, 0, 2, -1, 1, -2, 0,
-1, 1, 2, -2, 0, -1, 1, 0, -1, 2, -2, 1, 0, -1, 2, -1,
0, -2, 1, 0, 2, -1, 1, -2, 0, 1, -1, 0, 2, -1, 1, -1,
1, -1, 0, 2, -1, 0, -2, 1, 2, -1, 0, 1, -2, 0, 1, -1,
-2, 0, 1, -1, 1, 2, 0, -1, -2, 1, 2, -1, 0, 1, -1, 2,
0, 1, -2, 1, 0, -1, 2, 0, -1, 1, -2, 0, 1, -1, 2, -1,
1, -1, 2, 0, -2, 1, -1, 1, 0, -2, 1, 2, -1, 0, -1, 1,
-1, 2, -1, 0, 1, -2, 0, 1, -1, 0, 2, -1, 1, -2, 0, 1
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

static void vcam_isp_copy_planes(const u8 *src_buf, u32 src_w, u32 src_h,
 u32 flags, u8 *dst_y, u32 dst_y_stride,
 u8 *dst_uv, u32 dst_uv_stride,
 u32 dst_w, u32 dst_h)
{
u32 x, y;
u32 seed;
s32 ae_drift;
u32 half_w = dst_w >> 1;
u32 half_h = dst_h >> 1;
u32 max_r2;
bool mirror_x = (flags & VCAM_FLAG_MIRROR_X) != 0;
bool swap_uv = (flags & VCAM_FLAG_SWAP_UV) != 0;
bool rot90 = (flags & VCAM_FLAG_ROT90) != 0;
bool rot180 = (flags & VCAM_FLAG_ROT180) != 0;
bool rot270 = (flags & VCAM_FLAG_ROT270) != 0;

if (!src_buf || !src_w || !src_h || !dst_y || !dst_w || !dst_h)
return;

vcam_frame_seq++;
seed = 0x9E3779B9U ^ (vcam_frame_seq * 2654435761U) ^ get_random_u32();
ae_drift = (s32)((vcam_frame_seq & 31) - 16) >> 3;
max_r2 = (half_w * half_w) + (half_h * half_h) + 1;

for (y = 0; y < dst_h; y++) {
u8 *dst_row = dst_y + ((unsigned long)y * dst_y_stride);
s32 dy = (s32)y - (s32)half_h;
u32 dy2 = (u32)(dy * dy);
s32 row_noise;

row_noise = (s32)(vcam_prng(&seed) & 3) - 1;

for (x = 0; x < dst_w; x++) {
u32 sx, sy, r, r2, h2d;
s32 val, shot, prnu, dx, vig;

if (rot90) {
sx = (y * src_w) / dst_h;
sy = ((dst_w - 1 - x) * src_h) / dst_w;
} else if (rot270) {
sx = ((dst_h - 1 - y) * src_w) / dst_h;
sy = (x * src_h) / dst_w;
} else if (rot180) {
sx = ((dst_w - 1 - x) * src_w) / dst_w;
sy = ((dst_h - 1 - y) * src_h) / dst_h;
} else {
sx = (x * src_w) / dst_w;
sy = (y * src_h) / dst_h;
}

if (mirror_x)
sx = (src_w - 1) - sx;
if (sx >= src_w)
sx = src_w - 1;
if (sy >= src_h)
sy = src_h - 1;

val = (s32)src_buf[((unsigned long)sy * src_w) + sx];
r = vcam_prng(&seed);
shot = ((s32)(r & 7) - 3) * (s32)sqrt_lut[val & 255] >> 3;
h2d = ((x * 73856093U) ^ (y * 19349663U)) >> 24;
prnu = (s32)prnu_lut[h2d & 255];
dx = (s32)x - (s32)half_w;
r2 = (u32)(dx * dx) + dy2;
vig = (s32)((r2 * 14) / max_r2);

val = val + shot + prnu + row_noise + ae_drift - vig;
if (val < 16)
val = 16;
else if (val > 235)
val = 235;
dst_row[x] = (u8)val;
}
}

if (dst_uv && half_w && half_h) {
const u8 *src_uv_base = src_buf + ((unsigned long)src_w * src_h);
u32 src_half_w = src_w >> 1;
u32 src_half_h = src_h >> 1;

if (!src_half_w || !src_half_h)
return;

for (y = 0; y < half_h; y++) {
u8 *d_row = dst_uv + ((unsigned long)y * dst_uv_stride);

for (x = 0; x < half_w; x++) {
u32 sx_uv, sy_uv, uv_off, r;
s32 u, v;

if (rot90) {
sx_uv = (y * src_half_w) / half_h;
sy_uv = ((half_w - 1 - x) * src_half_h) / half_w;
} else if (rot270) {
sx_uv = ((half_h - 1 - y) * src_half_w) / half_h;
sy_uv = (x * src_half_h) / half_w;
} else if (rot180) {
sx_uv = ((half_w - 1 - x) * src_half_w) / half_w;
sy_uv = ((half_h - 1 - y) * src_half_h) / half_h;
} else {
sx_uv = (x * src_half_w) / half_w;
sy_uv = (y * src_half_h) / half_h;
}

if (mirror_x)
sx_uv = (src_half_w - 1) - sx_uv;
if (sx_uv >= src_half_w)
sx_uv = src_half_w - 1;
if (sy_uv >= src_half_h)
sy_uv = src_half_h - 1;

uv_off = (sy_uv * src_w) + (sx_uv << 1);
r = vcam_prng(&seed);
u = (s32)src_uv_base[uv_off] + ((s32)(r & 3) - 1);
v = (s32)src_uv_base[uv_off + 1] + ((s32)((r >> 2) & 3) - 1);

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
unsigned long y_size, y_alloc, uv_alloc = 0;
u32 w = 640, h = 480, y_stride, uv_stride = 0;
u64 jitter_ns, ts;
struct dma_buf *dbuf0 = NULL;
struct dma_buf *dbuf1 = NULL;
struct vcam_slot *slot;
int idx, locked_idx = -1;

if (!READ_ONCE(vcam_active) || !vb || !vb->vb2_queue)
return;

if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
    vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
return;

idx = atomic_read(&vcam_front) & 1;
if (mutex_trylock(&vcam_slots[idx].lock)) {
locked_idx = idx;
} else if (mutex_trylock(&vcam_slots[1 - idx].lock)) {
locked_idx = 1 - idx;
} else {
return;
}

slot = &vcam_slots[locked_idx];
if (!READ_ONCE(vcam_active) || !slot->valid || !slot->buf) {
mutex_unlock(&slot->lock);
return;
}

y_ptr = vb2_plane_vaddr(vb, 0);
y_alloc = vb2_plane_size(vb, 0);
y_size = vb2_get_plane_payload(vb, 0);
if (!y_size || y_size > y_alloc)
y_size = y_alloc;

if (y_ptr && y_alloc >= 640 * 480) {
if (y_size >= 1920 * 1080 && y_alloc >= 1920 * 1080) {
w = 1920;
h = 1080;
} else if (y_size >= 1440 * 1080 && y_alloc >= 1440 * 1080) {
w = 1440;
h = 1080;
} else if (y_size >= 1280 * 960 && y_alloc >= 1280 * 960) {
w = 1280;
h = 960;
} else if (y_size >= 1280 * 720 && y_alloc >= 1280 * 720) {
w = 1280;
h = 720;
} else if (y_size >= 960 * 720 && y_alloc >= 960 * 720) {
w = 960;
h = 720;
}

y_stride = exynos_stride_align(w);
if ((unsigned long)y_stride * h > y_alloc)
y_stride = w;

if ((unsigned long)y_stride * h <= y_alloc) {
dbuf0 = vb->planes[0].dbuf;
if (dbuf0)
dma_buf_begin_cpu_access(dbuf0, DMA_TO_DEVICE);

if (vb->num_planes >= 2) {
uv_ptr = vb2_plane_vaddr(vb, 1);
uv_alloc = vb2_plane_size(vb, 1);
if (uv_ptr && uv_alloc >= (unsigned long)y_stride * (h >> 1)) {
uv_stride = y_stride;
} else if (uv_ptr && uv_alloc >= (unsigned long)w * (h >> 1)) {
uv_stride = w;
} else {
uv_ptr = NULL;
}
if (uv_ptr) {
dbuf1 = vb->planes[1].dbuf;
if (dbuf1)
dma_buf_begin_cpu_access(dbuf1, DMA_TO_DEVICE);
}
} else if (y_alloc >= ((unsigned long)y_stride * h) +
      ((unsigned long)y_stride * (h >> 1))) {
uv_ptr = y_ptr + ((unsigned long)y_stride * h);
uv_stride = y_stride;
} else if (y_alloc >= ((unsigned long)w * h * 3) / 2) {
y_stride = w;
uv_stride = w;
uv_ptr = y_ptr + ((unsigned long)w * h);
}

vcam_isp_copy_planes(slot->buf, slot->w, slot->h,
     slot->flags, y_ptr, y_stride,
     uv_ptr, uv_stride, w, h);

if (dbuf1)
dma_buf_end_cpu_access(dbuf1, DMA_TO_DEVICE);
if (dbuf0)
dma_buf_end_cpu_access(dbuf0, DMA_TO_DEVICE);

jitter_ns = 400000ULL + (get_random_u32() % 1000000ULL);
ts = ktime_get_boottime_ns() - jitter_ns;
if (ts <= vcam_last_ts)
ts = vcam_last_ts + 100000ULL;
vcam_last_ts = ts;
vb->timestamp = ts;
}
}

mutex_unlock(&slot->lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *file, const char __user *buf,
  size_t count, loff_t *ppos)
{
struct vcam_frame_hdr hdr;
size_t payload_len;
int back;
struct vcam_slot *slot;

if (count < sizeof(hdr))
return -EINVAL;

if (copy_from_user(&hdr, buf, sizeof(hdr)))
return -EFAULT;

if (hdr.magic != VCAM_MAGIC)
return -EINVAL;

/* Zero-dimension control packet cleanly disables injection */
if (hdr.width == 0 && hdr.height == 0) {
WRITE_ONCE(vcam_active, false);
return sizeof(hdr);
}

if (hdr.width < 16 || hdr.height < 16 ||
    (hdr.width & 1) || (hdr.height & 1) ||
    hdr.width > VCAM_MAX_W || hdr.height > VCAM_MAX_H)
return -EINVAL;

payload_len = (size_t)hdr.width * hdr.height * 3 / 2;
if (count < sizeof(hdr) + payload_len || payload_len > VCAM_MAX_NV12_SIZE)
return -EINVAL;

mutex_lock(&vcam_write_lock);
back = 1 - (atomic_read(&vcam_front) & 1);
slot = &vcam_slots[back];

mutex_lock(&slot->lock);
if (!slot->buf) {
slot->buf = vzalloc(VCAM_MAX_NV12_SIZE);
if (!slot->buf) {
mutex_unlock(&slot->lock);
mutex_unlock(&vcam_write_lock);
return -ENOMEM;
}
}

if (copy_from_user(slot->buf, buf + sizeof(hdr), payload_len)) {
mutex_unlock(&slot->lock);
mutex_unlock(&vcam_write_lock);
return -EFAULT;
}

slot->w = hdr.width;
slot->h = hdr.height;
slot->cam_id = hdr.camera_id;
slot->flags = hdr.flags;
slot->valid = true;
mutex_unlock(&slot->lock);

atomic_set(&vcam_front, back);
WRITE_ONCE(vcam_active, true);
mutex_unlock(&vcam_write_lock);

return count;
}

static int vcam_release(struct inode *inode, struct file *file)
{
WRITE_ONCE(vcam_active, false);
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
mutex_init(&vcam_slots[0].lock);
mutex_init(&vcam_slots[1].lock);
return misc_register(&vcam_misc);
}

static void __exit vcam_inj_exit(void)
{
misc_deregister(&vcam_misc);
if (vcam_slots[0].buf)
vfree(vcam_slots[0].buf);
if (vcam_slots[1].buf)
vfree(vcam_slots[1].buf);
}

module_init(vcam_inj_init);
module_exit(vcam_inj_exit);
MODULE_LICENSE("GPL");

// build-id: 1797015080
