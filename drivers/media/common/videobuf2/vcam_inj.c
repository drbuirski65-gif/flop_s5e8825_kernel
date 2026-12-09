// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <linux/atomic.h>

#define VCAM_MAX_SLOTS 8
#define VCAM_MAX_FRAME (6 * 1024 * 1024)
#define VCAM_MAGIC     0x4d414356U /* "VCAM" */

struct vcam_pkt_hdr {
u32 magic;
u32 slot;
u32 total_bytes;
u32 y_bytes;
};

struct vcam_slot {
bool active;
u32 total_bytes;
u32 y_bytes;
u8 *buf;
};

static DEFINE_MUTEX(vcam_lock);
static struct vcam_slot slots[VCAM_MAX_SLOTS];
static atomic64_t injected_frames = ATOMIC64_INIT(0);
static atomic_t req_planes = ATOMIC_INIT(0);
static atomic_t req_p0 = ATOMIC_INIT(0);
static atomic_t req_p1 = ATOMIC_INIT(0);

static int vcam_open(struct inode *inode, struct file *file)
{
return 0;
}

static int vcam_release(struct inode *inode, struct file *file)
{
int i;

mutex_lock(&vcam_lock);
for (i = 0; i < VCAM_MAX_SLOTS; i++)
= false;
mutex_unlock(&vcam_lock);
return 0;
}

static ssize_t vcam_read(struct file *file, char __user *buf,
size_t count, loff_t *ppos)
{
char status[256];
int len, active_cnt = 0, i;

mutex_lock(&vcam_lock);
for (i = 0; i < VCAM_MAX_SLOTS; i++) {
(slots[i].active)
t++;
}
len = scnprintf(status, sizeof(status),
slots=%d injected=%lld req_planes=%d req_p0=%d req_p1=%d\n",
t > 0 ? 1 : 0, active_cnt,
g long)atomic64_read(&injected_frames),
_planes),
_p0),
_p1));
mutex_unlock(&vcam_lock);

return simple_read_from_buffer(buf, count, ppos, status, len);
}

static ssize_t vcam_write(struct file *file, const char __user *buf,
 size_t count, loff_t *ppos)
{
struct vcam_pkt_hdr hdr;
struct vcam_slot *s;
size_t payload;

if (count <= sizeof(hdr))
 -EINVAL;
if (copy_from_user(&hdr, buf, sizeof(hdr)))
 -EFAULT;
if (hdr.magic != VCAM_MAGIC || hdr.slot >= VCAM_MAX_SLOTS)
 -EINVAL;

payload = count - sizeof(hdr);
if (hdr.total_bytes == 0 || hdr.total_bytes > VCAM_MAX_FRAME ||
    payload < hdr.total_bytes || hdr.y_bytes > hdr.total_bytes)
 -EINVAL;

mutex_lock(&vcam_lock);
s = &slots[hdr.slot];
if (!s->buf) {
= vmalloc(VCAM_MAX_FRAME);
(!s->buf) {
lock(&vcam_lock);
 -ENOMEM;
(copy_from_user(s->buf, buf + sizeof(hdr), hdr.total_bytes)) {
lock(&vcam_lock);
 -EFAULT;
}
s->total_bytes = hdr.total_bytes;
s->y_bytes = hdr.y_bytes ? hdr.y_bytes : hdr.total_bytes;
s->active = true;
mutex_unlock(&vcam_lock);

return count;
}

static struct vcam_slot *vcam_find_slot(u32 target_bytes, bool match_y)
{
int i;

for (i = 0; i < VCAM_MAX_SLOTS; i++) {
ref;

(!slots[i].active || !slots[i].buf)
tinue;
= match_y ? slots[i].y_bytes : slots[i].total_bytes;
(target_bytes >= ref && target_bytes <= ref + 65536)
 &slots[i];
}
return NULL;
}

static int vcam_copy_to_dmabuf(int fd, u32 offset, const u8 *src, u32 len)
{
struct dma_buf *dmabuf;
void *vaddr;

if (fd < 0 || !src || !len)
 -EINVAL;

dmabuf = dma_buf_get(fd);
if (IS_ERR(dmabuf))
 PTR_ERR(dmabuf);

if ((size_t)offset + (size_t)len > dmabuf->size) {
 -EINVAL;
}

vaddr = dma_buf_vmap(dmabuf);
if (IS_ERR_OR_NULL(vaddr)) {
 -ENOMEM;
}

dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
memcpy((u8 *)vaddr + offset, src, len);
dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);

dma_buf_vunmap(dmabuf, vaddr);
dma_buf_put(dmabuf);
return 0;
}

void vcam_inj_dqbuf_v4l2(struct v4l2_buffer *b);
void vcam_inj_dqbuf_v4l2(struct v4l2_buffer *b)
{
struct vcam_slot *s;

if (!b || b->memory != V4L2_MEMORY_DMABUF)
;

mutex_lock(&vcam_lock);

if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
    b->m.planes && b->length >= 1) {
v4l2_plane *p0 = &b->m.planes[0];
sz0 = p0->bytesused ? p0->bytesused : p0->length;
sz1 = 0;

(b->length >= 2) {
v4l2_plane *p1 = &b->m.planes[1];
= p1->bytesused ? p1->bytesused : p1->length;
_planes, (int)b->length);
_p0, (int)sz0);
_p1, (int)sz1);

(b->length == 1) {
= vcam_find_slot(sz0, false);
(s && vcam_copy_to_dmabuf(p0->m.fd, p0->data_offset,
    s->buf, s->total_bytes) == 0)
c(&injected_frames);
else {
v4l2_plane *p1 = &b->m.planes[1];
= vcam_find_slot(sz0, true);
(s && s->total_bytes > s->y_bytes) {
uv_len = s->total_bytes - s->y_bytes;
(vcam_copy_to_dmabuf(p0->m.fd, p0->data_offset,
s->y_bytes) == 0 &&
   vcam_copy_to_dmabuf(p1->m.fd, p1->data_offset,
+ s->y_bytes,
) == 0)
c(&injected_frames);
else if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
sz = b->bytesused ? b->bytesused : b->length;
_planes, 1);
_p0, (int)sz);
_p1, 0);

= vcam_find_slot(sz, false);
(s && vcam_copy_to_dmabuf(b->m.fd, 0,
    s->buf, s->total_bytes) == 0)
c(&injected_frames);
}

mutex_unlock(&vcam_lock);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static const struct file_operations vcam_fops = {
.owner   = THIS_MODULE,
.open    = vcam_open,
.release = vcam_release,
.read    = vcam_read,
.write   = vcam_write,
};

static struct miscdevice vcam_misc = {
.minor = MISC_DYNAMIC_MINOR,
.name  = "vcam_inj",
.fops  = &vcam_fops,
.mode  = 0600,
};

static int __init vcam_inj_init(void)
{
return misc_register(&vcam_misc);
}
late_initcall(vcam_inj_init);
