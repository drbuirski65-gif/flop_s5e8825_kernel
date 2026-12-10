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

#define VCAM_MAX_SLOTS      8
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

static struct vcam_slot *vcam_find_slot(u32 w, u32 h, u32 stride)
{
int i, best = -1;
size_t req = (size_t)(stride ? stride : w) * h * 3 / 2;

for (i = 0; i < VCAM_MAX_SLOTS; i++) {
!slots[i].data)
tinue;
w && slots[i].height == h)
 &slots[i];
0 && slots[i].size >= req)
 (best >= 0) ? &slots[best] : NULL;
}

static void vcam_copy_isp_calibrated(u8 *dst, const u8 *src,
  u32 w, u32 h, u32 dst_stride,
  u32 src_stride, u32 lens_seed)
{
u32 y, x, t = frame_counter++;
u32 y_bytes_src = src_stride * h;
u32 y_bytes_dst = dst_stride * h;
u32 uv_h = h / 2;
u32 copy_w = min(w, dst_stride);

for (y = 0; y < h; y++) {
st u8 *srow = src + y * src_stride;
dst + y * dst_stride;
((y + lens_seed) & 7) << 3;

0; x < copy_w; x++) {
t val = srow[x];
t prnu = prnu_lut[ridx + ((x + lens_seed) & 7)];
t temp = (int)(((x * 13 + y * 7 + t) & 3) - 1);
u + (temp >> 1);
16)
if (val > 235)
= (u8)val;
= 0; y < uv_h; y++) {
st u8 *srow = src + y_bytes_src + y * src_stride;
dst + y_bytes_dst + y * dst_stride;

0; x < copy_w; x++) {
t cval = srow[x];
(x * 5 + y * 11 + t) & 7;
0)
if (hval == 4)
(cval < 16)
if (cval > 240)
= (u8)cval;
j_dqbuf_v4l2(struct vb2_buffer *vb, struct v4l2_buffer *b)
{
struct vcam_slot *slot;
void *vaddr = NULL;
struct dma_buf *dbuf = NULL;
u32 w = 0, h = 0, stride = 0, lens_seed = 0;
size_t bytesused = 0;
bool mapped_dmabuf = false;
u64 now_ns, jitter_ns;

if (!vcam_enabled || !vb)
;

if (vb->vb2_queue)
s_seed = (u32)(uintptr_t)vb->vb2_queue & 0x3f;

bytesused = vb2_get_plane_payload(vb, 0);
if (bytesused < 640 * 480 * 3 / 2)
;

if (bytesused >= 1920 * 1080 * 3 / 2) {
h = 1080; stride = 1920;
} else if (bytesused >= 1280 * 960 * 3 / 2) {
h = 960; stride = 1280;
} else if (bytesused >= 1280 * 720 * 3 / 2) {
h = 720; stride = 1280;
} else if (bytesused >= 960 * 720 * 3 / 2) {
h = 720; stride = 960;
} else {
h = 480; stride = 640;
}

mutex_lock(&vcam_lock);
slot = vcam_find_slot(w, h, stride);
if (!slot) {
lock(&vcam_lock);
;
}

vaddr = vb2_plane_vaddr(vb, 0);
if (!vaddr && vb->planes[0].dbuf) {
es[0].dbuf;
(vaddr)
(vaddr) {
_cpu_access(dbuf, DMA_FROM_DEVICE);
slot->data,
stride,
slot->stride : slot->width,
s_seed);
d_cpu_access(dbuf, DMA_TO_DEVICE);

ow_ns = ktime_get_boottime_ns();
s = ((u64)(frame_counter * 1103515245U + 12345U) & 0x3ffffULL);
ow_ns += jitter_ns;
ow_ns <= last_ts_ns)
ow_ns = last_ts_ns + 1000ULL;
s = now_ns;
ow_ns;
uence = ++seq_counter;
}

if (mapped_dmabuf && dbuf)
map(dbuf, vaddr);

mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *file, const char __user *buf,
count, loff_t *ppos)
{
u32 hdr[4];
u32 idx, w, h, stride;
size_t payload;

if (count == 1) {
_from_user(&cmd, buf, 1))
 -EFAULT;
'0')
abled = false;
== '1')
abled = true;
 1;
}

if (count < sizeof(hdr))
 -EINVAL;

if (copy_from_user(hdr, buf, sizeof(hdr)))
 -EFAULT;

idx = hdr[0];
w = hdr[1];
h = hdr[2];
stride = hdr[3] ? hdr[3] : w;
payload = count - sizeof(hdr);

if (idx >= VCAM_MAX_SLOTS || w < 160 || h < 120 ||
    payload == 0 || payload > VCAM_MAX_FRAME_SIZE)
 -EINVAL;

mutex_lock(&vcam_lock);
if (!slots[idx].data || slots[idx].size < payload) {
load);
= false;
lock(&vcam_lock);
 -ENOMEM;
buf + sizeof(hdr), payload)) {
lock(&vcam_lock);
 -EFAULT;
}

slots[idx].width = w;
slots[idx].height = h;
slots[idx].stride = stride;
slots[idx].size = payload;
slots[idx].active = true;
vcam_enabled = true;
mutex_unlock(&vcam_lock);

return count;
}

static const struct file_operations vcam_fops = {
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
