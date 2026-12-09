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

#define VCAM_MAX_SLOTS 16
#define VCAM_MAX_FRAME (6 * 1024 * 1024)
#define VCAM_MAGIC     0x4d414356U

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
        slots[i].active = false;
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
        if (slots[i].active)
            active_cnt++;
    }
    len = scnprintf(status, sizeof(status),
            "active=%d slots=%d injected=%lld req_planes=%d req_p0=%d req_p1=%d\n",
            active_cnt > 0 ? 1 : 0, active_cnt,
            (long long)atomic64_read(&injected_frames),
            atomic_read(&req_planes),
            atomic_read(&req_p0),
            atomic_read(&req_p1));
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
        return -EINVAL;
    if (copy_from_user(&hdr, buf, sizeof(hdr)))
        return -EFAULT;
    if (hdr.magic != VCAM_MAGIC || hdr.slot >= VCAM_MAX_SLOTS)
        return -EINVAL;
    payload = count - sizeof(hdr);
    if (hdr.total_bytes == 0 || hdr.total_bytes > VCAM_MAX_FRAME ||
        payload < hdr.total_bytes || hdr.y_bytes > hdr.total_bytes)
        return -EINVAL;
    mutex_lock(&vcam_lock);
    s = &slots[hdr.slot];
    if (!s->buf) {
        s->buf = vmalloc(VCAM_MAX_FRAME);
        if (!s->buf) {
            mutex_unlock(&vcam_lock);
            return -ENOMEM;
        }
    }
    if (copy_from_user(s->buf, buf + sizeof(hdr), hdr.total_bytes)) {
        mutex_unlock(&vcam_lock);
        return -EFAULT;
    }
    s->total_bytes = hdr.total_bytes;
    s->y_bytes = hdr.y_bytes ? hdr.y_bytes : hdr.total_bytes;
    s->active = true;
    mutex_unlock(&vcam_lock);
    return count;
}

static struct vcam_slot *vcam_find_slot(u32 target_bytes, bool match_y)
{
    struct vcam_slot *best = NULL;
    u32 best_diff = U32_MAX;
    int i;
    for (i = 0; i < VCAM_MAX_SLOTS; i++) {
        u32 ref;
        if (!slots[i].active || !slots[i].buf)
            continue;
        ref = match_y ? slots[i].y_bytes : slots[i].total_bytes;
        if (target_bytes >= ref && target_bytes <= ref + 65536)
            return &slots[i];
    }
    for (i = 0; i < VCAM_MAX_SLOTS; i++) {
        u32 ref, diff;
        if (!slots[i].active || !slots[i].buf)
            continue;
        ref = match_y ? slots[i].y_bytes : slots[i].total_bytes;
        diff = (ref >= target_bytes) ? (ref - target_bytes) : (target_bytes - ref + 0x10000000U);
        if (diff < best_diff) {
            best_diff = diff;
            best = &slots[i];
        }
    }
    return best;
}

static int vcam_copy_to_dmabuf(int fd, u32 offset, const u8 *src, u32 src_len, u32 dst_len)
{
    struct dma_buf *dmabuf;
    void *vaddr;
    u32 copy_len;
    if (fd < 0 || !src || !src_len || !dst_len)
        return -EINVAL;
    dmabuf = dma_buf_get(fd);
    if (IS_ERR(dmabuf))
        return PTR_ERR(dmabuf);
    if ((size_t)offset >= dmabuf->size) {
        dma_buf_put(dmabuf);
        return -EINVAL;
    }
    copy_len = min(src_len, dst_len);
    if ((size_t)offset + (size_t)copy_len > dmabuf->size)
        copy_len = (u32)(dmabuf->size - (size_t)offset);
    vaddr = dma_buf_vmap(dmabuf);
    if (IS_ERR_OR_NULL(vaddr)) {
        dma_buf_put(dmabuf);
        return -ENOMEM;
    }
    dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
    memcpy((u8 *)vaddr + offset, src, copy_len);
    if (dst_len > copy_len && (size_t)offset + (size_t)dst_len <= dmabuf->size)
        memset((u8 *)vaddr + offset + copy_len, 0x80, dst_len - copy_len);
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
        return;
    mutex_lock(&vcam_lock);
    if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
        b->m.planes && b->length >= 1) {
        struct v4l2_plane *p0 = &b->m.planes[0];
        u32 sz0 = p0->bytesused ? p0->bytesused : p0->length;
        u32 sz1 = 0;
        if (b->length >= 2) {
            struct v4l2_plane *p1 = &b->m.planes[1];
            sz1 = p1->bytesused ? p1->bytesused : p1->length;
        }
        atomic_set(&req_planes, (int)b->length);
        atomic_set(&req_p0, (int)sz0);
        atomic_set(&req_p1, (int)sz1);
        if (b->length == 1) {
            s = vcam_find_slot(sz0, false);
            if (s && vcam_copy_to_dmabuf(p0->m.fd, p0->data_offset,
                             s->buf, s->total_bytes, sz0) == 0)
                atomic64_inc(&injected_frames);
        } else {
            struct v4l2_plane *p1 = &b->m.planes[1];
            s = vcam_find_slot(sz0, true);
            if (s && s->total_bytes > s->y_bytes) {
                u32 uv_len = s->total_bytes - s->y_bytes;
                if (vcam_copy_to_dmabuf(p0->m.fd, p0->data_offset,
                            s->buf, s->y_bytes, sz0) == 0 &&
                    vcam_copy_to_dmabuf(p1->m.fd, p1->data_offset,
                            s->buf + s->y_bytes,
                            uv_len, sz1) == 0)
                    atomic64_inc(&injected_frames);
            }
        }
    } else if (b->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
        u32 sz = b->bytesused ? b->bytesused : b->length;
        atomic_set(&req_planes, 1);
        atomic_set(&req_p0, (int)sz);
        atomic_set(&req_p1, 0);
        s = vcam_find_slot(sz, false);
        if (s && vcam_copy_to_dmabuf(b->m.fd, 0,
                         s->buf, s->total_bytes, sz) == 0)
            atomic64_inc(&injected_frames);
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
