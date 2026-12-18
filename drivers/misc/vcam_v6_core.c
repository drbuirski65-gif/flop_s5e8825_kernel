#include <linux/moduleparam.h>
#include <asm/cacheflush.h>
// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/uaccess.h>
#include <linux/sysfs.h>
#include <linux/kobject.h>
#include <linux/atomic.h>
#include <linux/string.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/vcam_v6.h>

struct vcam_map_ctx {
    void *vaddr;
};

static void *vcam_dbuf_vmap(struct dma_buf *dbuf, struct vcam_map_ctx *ctx)
{
    ctx->vaddr = NULL;
    if (!dbuf) {
        return NULL;
    }
    ctx->vaddr = dma_buf_vmap(dbuf);
    if (IS_ERR_OR_NULL(ctx->vaddr)) {
        ctx->vaddr = NULL;
        return NULL;
    }
    return ctx->vaddr;
}

static void vcam_dbuf_vunmap(struct dma_buf *dbuf, struct vcam_map_ctx *ctx)
{
    if (dbuf && ctx->vaddr) {
        dma_buf_vunmap(dbuf, ctx->vaddr);
        ctx->vaddr = NULL;
    }
}

atomic_t vcam_v6_mode = ATOMIC_INIT(VCAM_MODE_OFF);
EXPORT_SYMBOL_GPL(vcam_v6_mode);

static void *vcam_ring_base;
static atomic_t vcam_active_slot = ATOMIC_INIT(-1);
static atomic_t vcam_sensor_blend = ATOMIC_INIT(0);
static atomic_t vcam_keep_top_rows = ATOMIC_INIT(0);
static atomic_t vcam_keep_bot_rows = ATOMIC_INIT(0);

static atomic64_t stat_pushed = ATOMIC64_INIT(0);
static atomic64_t stat_isp_ok = ATOMIC64_INIT(0);
static atomic64_t stat_v4l2_ok = ATOMIC64_INIT(0);
static atomic64_t stat_skips_size = ATOMIC64_INIT(0);
static atomic64_t stat_skips_mode = ATOMIC64_INIT(0);
static atomic64_t stat_skips_null = ATOMIC64_INIT(0);

static atomic_t isp_w = ATOMIC_INIT(0);
static atomic_t isp_h = ATOMIC_INIT(0);
static atomic_t isp_stride = ATOMIC_INIT(0);
static atomic_t isp_fourcc = ATOMIC_INIT(0);
static atomic_t isp_buf_sz = ATOMIC_INIT(0);
static atomic_t isp_has_kv = ATOMIC_INIT(0);

static atomic_t v4l2_planes = ATOMIC_INIT(0);
static atomic_t v4l2_p0_sz = ATOMIC_INIT(0);
static atomic_t v4l2_p1_sz = ATOMIC_INIT(0);
static atomic_t v4l2_layout = ATOMIC_INIT(0);
static atomic_t matched_w = ATOMIC_INIT(0);
static atomic_t matched_h = ATOMIC_INIT(0);
static atomic_t matched_lvl = ATOMIC_INIT(-1);

static struct kobject *vcam_kobj;

static inline u8 *vcam_slot_ptr(int slot)
{
    return (u8 *)vcam_ring_base + ((size_t)slot * VCAM_V6_SLOT_SIZE);
}

void vcam_v6_record_isp_geom(u32 w, u32 h, u32 stride,
                             u32 fourcc, size_t buf_sz, int has_kvaddr)
{
    atomic_set(&isp_w, (int)w);
    atomic_set(&isp_h, (int)h);
    atomic_set(&isp_stride, (int)stride);
    atomic_set(&isp_fourcc, (int)fourcc);
    atomic_set(&isp_buf_sz, (int)buf_sz);
    atomic_set(&isp_has_kv, has_kvaddr ? 1 : 0);
}
EXPORT_SYMBOL_GPL(vcam_v6_record_isp_geom);

static bool vcam_level_bounds_ok(const struct vcam_v6_level *lv)
{
    u64 end_off;

    if (!lv->valid || lv->payload_len == 0 || lv->data_off < VCAM_V6_HDR_PAD) {
        return false;
    }
    end_off = (u64)lv->data_off + (u64)lv->payload_len;
    return end_off <= VCAM_V6_SLOT_SIZE;
}

static void copy_row_with_sensor_noise(u8 *dst, const u8 *src,
                                       size_t len, int blend)
{
    size_t i;
    int prev;

    if (blend <= 0 || len < 2) {
        memcpy(dst, src, len);
        return;
    }
    prev = (int)dst[0];
    dst[0] = src[0];
    for (i = 1; i < len; i++) {
        int cur = (int)dst[i];
        int diff = (cur - prev) >> 2;
        int val;

        prev = cur;
        if (diff > blend) {
            diff = blend;
        } else if (diff < -blend) {
            diff = -blend;
        }
        val = (int)src[i] + diff;
        if (val < 0) {
            val = 0;
        } else if (val > 255) {
            val = 255;
        }
        dst[i] = (u8)val;
    }
}

static void copy_2d_rows_raw(u8 *dst, size_t dst_sz, u32 dst_stride,
                             const u8 *src, size_t src_sz, u32 src_stride,
                             u32 rows, u32 keep_top, u32 keep_bot, int blend)
{
    u32 r;
    u32 end_row;
    u32 copy_w = min_t(u32, dst_stride, src_stride);

    if (keep_top >= rows) {
        return;
    }
    end_row = (keep_bot < rows) ? (rows - keep_bot) : 0;
    if (end_row <= keep_top) {
        return;
    }
    for (r = keep_top; r < end_row; r++) {
        size_t doff = (size_t)r * dst_stride;
        size_t soff = (size_t)r * src_stride;

        if (doff + copy_w > dst_sz || soff + copy_w > src_sz) {
            break;
        }
        copy_row_with_sensor_noise(dst + doff, src + soff, copy_w, blend);
    }
}

static int pick_isp_level(const struct vcam_v6_slot_hdr *hdr,
                          size_t buf_size, u32 active_w, u32 active_h)
{
    u32 i;
    u32 n = min_t(u32, hdr->num_levels, VCAM_V6_MAX_LEVELS);
    int best = -1;
    size_t best_diff = (size_t)-1;

    for (i = 0; i < n; i++) {
        const struct vcam_v6_level *lv = &hdr->levels[i];

        if (!vcam_level_bounds_ok(lv) || lv->mode != VCAM_MODE_ISP) {
            continue;
        }
        if (active_w > 0 && active_h > 0 &&
            lv->width == active_w && lv->height == active_h) {
            return (int)i;
        }
        if (lv->payload_len <= buf_size) {
            size_t diff = buf_size - lv->payload_len;

            if (diff < best_diff) {
                best_diff = diff;
                best = (int)i;
            }
        }
    }
    return best;
}

int vcam_v6_inject_csi_raw(void *kvaddr, dma_addr_t dvaddr,
                           struct device *dev, size_t buf_size,
                           u32 active_w, u32 active_h,
                           u32 active_stride, u32 active_fourcc)
{
    int slot;
    int lvl_idx;
    int blend;
    u32 keep_top;
    u32 keep_bot;
    u8 *slot_base;
    const struct vcam_v6_slot_hdr *hdr;
    const struct vcam_v6_level *lv;
    const u8 *src;

    vcam_v6_record_isp_geom(active_w, active_h, active_stride,
                            active_fourcc, buf_size, kvaddr != NULL);
    if (atomic_read(&vcam_v6_mode) != VCAM_MODE_ISP) {
        return -EAGAIN;
    }
    if (!vcam_ring_base || !kvaddr || buf_size == 0) {
        atomic64_inc(&stat_skips_null);
        return -EINVAL;
    }
    slot = atomic_read(&vcam_active_slot);
    if (slot < 0 || slot >= (int)VCAM_V6_NUM_SLOTS) {
        return -ENODATA;
    }
    smp_rmb();
    slot_base = vcam_slot_ptr(slot);
    hdr = (const struct vcam_v6_slot_hdr *)slot_base;
    if (hdr->magic != VCAM_V6_MAGIC || hdr->version != VCAM_V6_VERSION) {
        return -EINVAL;
    }
    if (hdr->mode != VCAM_MODE_ISP) {
        atomic64_inc(&stat_skips_mode);
        return -EAGAIN;
    }
    lvl_idx = pick_isp_level(hdr, buf_size, active_w, active_h);
    if (lvl_idx < 0) {
        atomic64_inc(&stat_skips_size);
        return -ENOSPC;
    }
    lv = &hdr->levels[lvl_idx];
    src = slot_base + lv->data_off;
    blend = atomic_read(&vcam_sensor_blend);
    if (blend == 0 && hdr->noise_strength > 0) {
        blend = min_t(int, (int)hdr->noise_strength, 32);
    }
    keep_top = (u32)atomic_read(&vcam_keep_top_rows);
    keep_bot = (u32)atomic_read(&vcam_keep_bot_rows);

    if (active_stride > 0 && lv->stride > 0 && active_h > 0 && lv->height > 0 &&
        (active_stride != lv->stride || keep_top > 0 || keep_bot > 0)) {
        u32 rows = min_t(u32, active_h, lv->height);

        copy_2d_rows_raw((u8 *)kvaddr, buf_size, active_stride,
                         src, lv->payload_len, lv->stride,
                         rows, keep_top, keep_bot, blend);
    } else {
        if (lv->payload_len > buf_size) {
            atomic64_inc(&stat_skips_size);
            return -ENOSPC;
        }
        copy_row_with_sensor_noise((u8 *)kvaddr, src, lv->payload_len, blend);
    }
    wmb();
    if (dev && dvaddr) {
    	dma_sync_single_for_device(dev, dvaddr, buf_size, DMA_TO_DEVICE);
    } else {
    	__flush_dcache_area(kvaddr, buf_size);
    }
    atomic_set(&matched_w, (int)lv->width);
    atomic_set(&matched_h, (int)lv->height);
    atomic_set(&matched_lvl, lvl_idx);
    atomic64_inc(&stat_isp_ok);
    return 0;
}
EXPORT_SYMBOL_GPL(vcam_v6_inject_csi_raw);
int vcam_v6_p2_flags = 11;
EXPORT_SYMBOL_GPL(vcam_v6_p2_flags);
module_param_named(p2_flags, vcam_v6_p2_flags, int, 0644);
int vcam_v6_meta_enable = 1;
EXPORT_SYMBOL_GPL(vcam_v6_meta_enable);
module_param_named(meta_override, vcam_v6_meta_enable, int, 0644);
int vcam_v6_meta_iso = 160;
EXPORT_SYMBOL_GPL(vcam_v6_meta_iso);
module_param_named(meta_iso, vcam_v6_meta_iso, int, 0644);
int vcam_v6_meta_exp_us = 16667;
EXPORT_SYMBOL_GPL(vcam_v6_meta_exp_us);
module_param_named(meta_exp_us, vcam_v6_meta_exp_us, int, 0644);

static int pick_vb2_level(const struct vcam_v6_slot_hdr *hdr,
                          bool is_2plane, size_t p0_sz, size_t p1_sz)
{
    u32 i;
    u32 n = min_t(u32, hdr->num_levels, VCAM_V6_MAX_LEVELS);
    int best = -1;
    size_t best_diff = (size_t)-1;

    for (i = 0; i < n; i++) {
        const struct vcam_v6_level *lv = &hdr->levels[i];

        if (!vcam_level_bounds_ok(lv) || lv->mode != VCAM_MODE_V4L2) {
            continue;
        }
        if (!lv->y_len || !lv->uv_len ||
            (u64)lv->y_len + (u64)lv->uv_len > lv->payload_len) {
            continue;
        }
        if (is_2plane) {
            if (p0_sz >= lv->y_len && p1_sz >= lv->uv_len) {
                size_t diff = (p0_sz - lv->y_len) + (p1_sz - lv->uv_len);

                if (diff < best_diff) {
                    best_diff = diff;
                    best = (int)i;
                }
            }
        } else if (p0_sz >= lv->payload_len) {
            size_t diff = p0_sz - lv->payload_len;

            if (diff < best_diff) {
                best_diff = diff;
                best = (int)i;
            }
        }
    }
    return best;
}

void vcam_v6_inject_vb2_planes(unsigned int num_planes,
                               struct dma_buf *db0, size_t p0_sz, void *p0_vaddr,
                               struct dma_buf *db1, size_t p1_sz, void *p1_vaddr)
{
    int mode;
    int slot;
    int lvl_idx;
    u8 *slot_base;
    const struct vcam_v6_slot_hdr *hdr;
    const struct vcam_v6_level *lv;
    const u8 *src_y;
    const u8 *src_uv;
    struct vcam_map_ctx m0;
    struct vcam_map_ctx m1;
    void *v0 = NULL;
    void *v1 = NULL;
    bool is_2plane_buf;

    if (num_planes == 0) {
        return;
    }
    mode = atomic_read(&vcam_v6_mode);
    if (mode == VCAM_MODE_ISP) {
        return;
    }
    if (p0_sz >= 65536U) {
        atomic_set(&v4l2_planes, (int)num_planes);
        atomic_set(&v4l2_p0_sz, (int)p0_sz);
        atomic_set(&v4l2_p1_sz, (int)p1_sz);
    }
    if (mode != VCAM_MODE_V4L2 || !vcam_ring_base) {
        return;
    }
    slot = atomic_read(&vcam_active_slot);
    if (slot < 0 || slot >= (int)VCAM_V6_NUM_SLOTS) {
        return;
    }
    smp_rmb();
    slot_base = vcam_slot_ptr(slot);
    hdr = (const struct vcam_v6_slot_hdr *)slot_base;
    if (hdr->magic != VCAM_V6_MAGIC || hdr->version != VCAM_V6_VERSION) {
        return;
    }
    if (hdr->mode != VCAM_MODE_V4L2) {
        atomic64_inc(&stat_skips_mode);
        return;
    }
    is_2plane_buf = (num_planes >= 2 && p1_sz >= 32768U && p1_sz >= (p0_sz >> 2));
    lvl_idx = pick_vb2_level(hdr, is_2plane_buf, p0_sz, p1_sz);
    if (lvl_idx < 0) {
        atomic64_inc(&stat_skips_size);
        return;
    }
    lv = &hdr->levels[lvl_idx];
    src_y = slot_base + lv->data_off;
    src_uv = src_y + lv->y_len;

    if (is_2plane_buf) {
        if (db0) {
            dma_buf_begin_cpu_access(db0, DMA_BIDIRECTIONAL);
            v0 = vcam_dbuf_vmap(db0, &m0);
        } else {
            v0 = p0_vaddr;
        }
        if (db1) {
            dma_buf_begin_cpu_access(db1, DMA_BIDIRECTIONAL);
            v1 = vcam_dbuf_vmap(db1, &m1);
        } else {
            v1 = p1_vaddr;
        }
        if (v0 && v1) {
            memcpy(v0, src_y, lv->y_len);
            memcpy(v1, src_uv, lv->uv_len);
            atomic_set(&v4l2_layout, 2);
            atomic_set(&matched_w, (int)lv->width);
            atomic_set(&matched_h, (int)lv->height);
            atomic_set(&matched_lvl, lvl_idx);
            atomic64_inc(&stat_v4l2_ok);
        } else {
            atomic64_inc(&stat_skips_null);
        }
        if (db1) {
            vcam_dbuf_vunmap(db1, &m1);
            dma_buf_end_cpu_access(db1, DMA_BIDIRECTIONAL);
        }
        if (db0) {
            vcam_dbuf_vunmap(db0, &m0);
            dma_buf_end_cpu_access(db0, DMA_BIDIRECTIONAL);
        }
    } else {
        if (db0) {
            dma_buf_begin_cpu_access(db0, DMA_BIDIRECTIONAL);
            v0 = vcam_dbuf_vmap(db0, &m0);
        } else {
            v0 = p0_vaddr;
        }
        if (v0) {
            memcpy(v0, src_y, lv->payload_len);
            atomic_set(&v4l2_layout, 1);
            atomic_set(&matched_w, (int)lv->width);
            atomic_set(&matched_h, (int)lv->height);
            atomic_set(&matched_lvl, lvl_idx);
            atomic64_inc(&stat_v4l2_ok);
        } else {
            atomic64_inc(&stat_skips_null);
        }
        if (db0) {
            vcam_dbuf_vunmap(db0, &m0);
            dma_buf_end_cpu_access(db0, DMA_BIDIRECTIONAL);
        }
    }
}
EXPORT_SYMBOL_GPL(vcam_v6_inject_vb2_planes);

static int vcam_v6_mmap(struct file *filp, struct vm_area_struct *vma)
{
    unsigned long size = vma->vm_end - vma->vm_start;

    if (!vcam_ring_base) {
        return -ENOMEM;
    }
    if (size > VCAM_V6_RING_TOTAL) {
        return -EINVAL;
    }
    return remap_vmalloc_range(vma, vcam_ring_base, vma->vm_pgoff);
}

static ssize_t vcam_v6_write(struct file *filp, const char __user *buf,
                             size_t count, loff_t *ppos)
{
    u32 slot = 0;

    if (count < sizeof(u32)) {
        return -EINVAL;
    }
    if (copy_from_user(&slot, buf, sizeof(u32))) {
        return -EFAULT;
    }
    if (slot >= VCAM_V6_NUM_SLOTS) {
        return -EINVAL;
    }
    smp_wmb();
    atomic_set(&vcam_active_slot, (int)slot);
    atomic64_inc(&stat_pushed);
    return sizeof(u32);
}

static const struct file_operations vcam_v6_fops = {
    .owner = THIS_MODULE,
    .mmap  = vcam_v6_mmap,
    .write = vcam_v6_write,
};

static struct miscdevice vcam_v6_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = "vcam_v6",
    .fops  = &vcam_v6_fops,
    .mode  = 0600,
};

static ssize_t vcam_mode_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&vcam_v6_mode));
}

static ssize_t vcam_mode_store(struct kobject *kobj, struct kobj_attribute *attr,
                               const char *buf, size_t count)
{
    int val = 0;

    if (kstrtoint(buf, 10, &val) || val < VCAM_MODE_OFF || val > VCAM_MODE_V4L2) {
        return -EINVAL;
    }
    atomic_set(&vcam_v6_mode, val);
    return count;
}

static ssize_t vcam_blend_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&vcam_sensor_blend));
}

static ssize_t vcam_blend_store(struct kobject *kobj, struct kobj_attribute *attr,
                                const char *buf, size_t count)
{
    int val = 0;

    if (kstrtoint(buf, 10, &val) || val < 0 || val > 32) {
        return -EINVAL;
    }
    atomic_set(&vcam_sensor_blend, val);
    return count;
}

static ssize_t vcam_keep_top_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&vcam_keep_top_rows));
}

static ssize_t vcam_keep_top_store(struct kobject *kobj, struct kobj_attribute *attr,
                                   const char *buf, size_t count)
{
    int val = 0;

    if (kstrtoint(buf, 10, &val) || val < 0 || val > 128) {
        return -EINVAL;
    }
    atomic_set(&vcam_keep_top_rows, val);
    return count;
}

static ssize_t vcam_keep_bot_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    return scnprintf(buf, PAGE_SIZE, "%d\n", atomic_read(&vcam_keep_bot_rows));
}

static ssize_t vcam_keep_bot_store(struct kobject *kobj, struct kobj_attribute *attr,
                                   const char *buf, size_t count)
{
    int val = 0;

    if (kstrtoint(buf, 10, &val) || val < 0 || val > 128) {
        return -EINVAL;
    }
    atomic_set(&vcam_keep_bot_rows, val);
    return count;
}

static ssize_t vcam_status_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
    u32 fc = (u32)atomic_read(&isp_fourcc);
    char fc_str[5] = {
        (char)(fc & 0xff), (char)((fc >> 8) & 0xff),
        (char)((fc >> 16) & 0xff), (char)((fc >> 24) & 0xff), '\0'
    };

    if (fc == 0) {
        strscpy(fc_str, "NONE", sizeof(fc_str));
    }
    return scnprintf(buf, PAGE_SIZE,
        "version=%u (v6.3.1-isp0-p2)\nactive_mode=%d\nactive_slot=%d\n"
        "sensor_blend=%d\nkeep_rows=%d/%d\nres=%dx%d\n"
        "matched_pyramid=%dx%d (level=%d)\nisp_stride=%d\n"
        "isp_fourcc=%s (0x%08x)\nisp_buf_bytes=%d\nisp_has_kvaddr=%d\n"
        "v4l2_planes=%d\nv4l2_plane0_bytes=%d\nv4l2_plane1_bytes=%d\n"
        "v4l2_layout=%d\nframes_pushed=%lld\nisp_injected=%lld\n"
        "v4l2_injected=%lld\nsize_mismatch_skips=%lld\n"
        "mode_mismatch_skips=%lld\nnull_map_skips=%lld\n",
        VCAM_V6_VERSION, atomic_read(&vcam_v6_mode), atomic_read(&vcam_active_slot),
        atomic_read(&vcam_sensor_blend), atomic_read(&vcam_keep_top_rows),
        atomic_read(&vcam_keep_bot_rows), atomic_read(&isp_w), atomic_read(&isp_h),
        atomic_read(&matched_w), atomic_read(&matched_h), atomic_read(&matched_lvl),
        atomic_read(&isp_stride), fc_str, fc, atomic_read(&isp_buf_sz),
        atomic_read(&isp_has_kv), atomic_read(&v4l2_planes), atomic_read(&v4l2_p0_sz),
        atomic_read(&v4l2_p1_sz), atomic_read(&v4l2_layout),
        (long long)atomic64_read(&stat_pushed), (long long)atomic64_read(&stat_isp_ok),
        (long long)atomic64_read(&stat_v4l2_ok), (long long)atomic64_read(&stat_skips_size),
        (long long)atomic64_read(&stat_skips_mode), (long long)atomic64_read(&stat_skips_null));
}

static ssize_t vcam_reset_store(struct kobject *kobj, struct kobj_attribute *attr,
                                const char *buf, size_t count)
{
    atomic_set(&vcam_active_slot, -1);
    atomic_set(&matched_w, 0);
    atomic_set(&matched_h, 0);
    atomic_set(&matched_lvl, -1);
    atomic64_set(&stat_pushed, 0);
    atomic64_set(&stat_isp_ok, 0);
    atomic64_set(&stat_v4l2_ok, 0);
    atomic64_set(&stat_skips_size, 0);
    atomic64_set(&stat_skips_mode, 0);
    atomic64_set(&stat_skips_null, 0);
    return count;
}

static struct kobj_attribute attr_mode = __ATTR(mode, 0600, vcam_mode_show, vcam_mode_store);
static struct kobj_attribute attr_blend = __ATTR(sensor_blend, 0600, vcam_blend_show, vcam_blend_store);
static struct kobj_attribute attr_keep_top = __ATTR(keep_top_rows, 0600, vcam_keep_top_show, vcam_keep_top_store);
static struct kobj_attribute attr_keep_bot = __ATTR(keep_bot_rows, 0600, vcam_keep_bot_show, vcam_keep_bot_store);
static struct kobj_attribute attr_status = __ATTR(status, 0400, vcam_status_show, NULL);
static struct kobj_attribute attr_reset = __ATTR(reset, 0200, NULL, vcam_reset_store);

static struct attribute *vcam_attrs[] = {
    &attr_mode.attr, &attr_blend.attr, &attr_keep_top.attr,
    &attr_keep_bot.attr, &attr_status.attr, &attr_reset.attr, NULL,
};
static struct attribute_group vcam_attr_group = { .attrs = vcam_attrs };

static int __init vcam_v6_init(void)
{
    int ret;

    vcam_ring_base = vmalloc_user(VCAM_V6_RING_TOTAL);
    if (!vcam_ring_base) {
        return -ENOMEM;
    }
    ret = misc_register(&vcam_v6_misc);
    if (ret) {
        vfree(vcam_ring_base);
        vcam_ring_base = NULL;
        return ret;
    }
    vcam_kobj = kobject_create_and_add("vcam_v6", kernel_kobj);
    if (vcam_kobj) {
        if (sysfs_create_group(vcam_kobj, &vcam_attr_group)) {
            kobject_put(vcam_kobj);
            vcam_kobj = NULL;
        }
    }
    return 0;
}

static void __exit vcam_v6_exit(void)
{
    if (vcam_kobj) {
        sysfs_remove_group(vcam_kobj, &vcam_attr_group);
        kobject_put(vcam_kobj);
    }
    misc_deregister(&vcam_v6_misc);
    if (vcam_ring_base) {
        vfree(vcam_ring_base);
        vcam_ring_base = NULL;
    }
}

module_init(vcam_v6_init);
module_exit(vcam_v6_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("VCAM v6.1 Stealth Pyramid + Sensor Blend Core");
