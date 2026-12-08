// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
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

#define VCAM_MAX_FRAME_SIZE (8U * 1024U * 1024U)
#define VCAM_DEFAULT_FRAME_SIZE (1280U * 720U * 3U / 2U)

static unsigned int vcam_frame_size = VCAM_DEFAULT_FRAME_SIZE;
module_param(vcam_frame_size, uint, 0644);

static DEFINE_MUTEX(vcam_mutex);
static u8 *vcam_ready_buf;
static u8 *vcam_stage_buf;
static size_t vcam_stage_off;
static bool vcam_active;

void vcam_inj_hook(struct vb2_buffer *vb);

static int vcam_ensure_buffers(void)
{
if (!vcam_ready_buf) {
vzalloc(VCAM_MAX_FRAME_SIZE);
 -ENOMEM;
}
if (!vcam_stage_buf) {
(!vcam_stage_buf)
 -ENOMEM;
}
return 0;
}

static int vcam_open(struct inode *inode, struct file *file)
{
int ret;

mutex_lock(&vcam_mutex);
ret = vcam_ensure_buffers();
vcam_stage_off = 0;
mutex_unlock(&vcam_mutex);
return ret;
}

static int vcam_release(struct inode *inode, struct file *file)
{
mutex_lock(&vcam_mutex);
WRITE_ONCE(vcam_active, false);
vcam_stage_off = 0;
mutex_unlock(&vcam_mutex);
return 0;
}

static ssize_t vcam_write(struct file *file, const char __user *buf,
count, loff_t *ppos)
{
size_t fsize, pos = 0;

if (!count)
 0;
mutex_lock(&vcam_mutex);
if (vcam_ensure_buffers()) {
lock(&vcam_mutex);
 -ENOMEM;
}
fsize = READ_ONCE(vcam_frame_size);
if (!fsize || fsize > VCAM_MAX_FRAME_SIZE)
(vcam_stage_off >= fsize)
(pos < count) {
k = min_t(size_t, count - pos, fsize - vcam_stage_off);

+ vcam_stage_off, buf + pos, chunk)) {
lock(&vcam_mutex);
 -EFAULT;
k;
k;
fsize) {
vcam_stage_buf, fsize);
CE(vcam_active, true);
lock(&vcam_mutex);
return (ssize_t)count;
}

void vcam_inj_hook(struct vb2_buffer *vb)
{
size_t fsize, total_len = 0, copied = 0;
unsigned int i;

if (!READ_ONCE(vcam_active) || !vb || !vb->vb2_queue)
;
if (!V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type))
;
fsize = READ_ONCE(vcam_frame_size);
if (!fsize || fsize > VCAM_MAX_FRAME_SIZE)
;
for (i = 0; i < vb->num_planes; i++)
es[i].length > vb->planes[i].data_offset)
 += vb->planes[i].length - vb->planes[i].data_offset;
if (total_len < fsize || total_len > fsize + 65536U)
;
if (!mutex_trylock(&vcam_mutex))
;
if (!vcam_active || !vcam_ready_buf) {
lock(&vcam_mutex);
;
}
for (i = 0; i < vb->num_planes && copied < fsize; i++) {
e *p = &vb->planes[i];
;

gth <= p->data_offset)
tinue;
gth - p->data_offset;
min_t(size_t, avail, fsize - copied);
*vaddr;

_cpu_access(p->dbuf, DMA_TO_DEVICE);
(vaddr) {
+ p->data_offset,
    vcam_ready_buf + copied, to_copy);
map(p->dbuf, vaddr);
p->data_offset + to_copy;
;
d_cpu_access(p->dbuf, DMA_TO_DEVICE);
*vaddr = vb2_plane_vaddr(vb, i);

((u8 *)vaddr + p->data_offset,
    vcam_ready_buf + copied, to_copy);
p->data_offset + to_copy;
;
lock(&vcam_mutex);
}

static const struct file_operations vcam_fops = {
.owner = THIS_MODULE,
.open = vcam_open,
.release = vcam_release,
.write = vcam_write,
.llseek = noop_llseek,
};

static struct miscdevice vcam_miscdev = {
.minor = MISC_DYNAMIC_MINOR,
.name = "vcam_inj",
.fops = &vcam_fops,
.mode = 0666,
};

static int __init vcam_inj_init(void)
{
return misc_register(&vcam_miscdev);
}
device_initcall(vcam_inj_init);
