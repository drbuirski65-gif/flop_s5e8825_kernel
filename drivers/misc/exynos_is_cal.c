#include <linux/moduleparam.h>
#include <asm/cacheflush.h>
// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/anon_inodes.h>
#include <linux/cred.h>
#include <linux/uidgid.h>
#include <linux/uaccess.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/uaccess.h>
#include <linux/sysfs.h>
#include <linux/kobject.h>
#include <linux/atomic.h>
#include <linux/string.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/exynos_is_cal.h>
#include <linux/spinlock.h>
#include <linux/slab.h>
#include <linux/ktime.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <linux/wait.h>
#include <linux/poll.h>

struct s5e8825_cal_map_ctx {
    void *vaddr;
};

static void *s5e8825_cal_dbuf_vmap(struct dma_buf *dbuf, struct s5e8825_cal_map_ctx *ctx)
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

static void s5e8825_cal_dbuf_vunmap(struct dma_buf *dbuf, struct s5e8825_cal_map_ctx *ctx)
{
    if (dbuf && ctx->vaddr) {
        dma_buf_vunmap(dbuf, ctx->vaddr);
        ctx->vaddr = NULL;
    }
}

atomic_t is_cal_mode = ATOMIC_INIT(S5E8825_CAL_MODE_OFF);
EXPORT_SYMBOL_GPL(is_cal_mode);

static void *is_cal_ring_base;
static atomic_t s5e8825_cal_active_slot = ATOMIC_INIT(-1);
static atomic_t is_cal_sensor_blend = ATOMIC_INIT(0);
static atomic_t is_cal_keep_top = ATOMIC_INIT(0);
static atomic_t is_cal_keep_bot = ATOMIC_INIT(0);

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
static atomic_t is_cal_live_luma = ATOMIC_INIT(0);
static atomic_t matched_lvl = ATOMIC_INIT(-1);


static inline u8 *is_cal_slot_ptr(int slot)
{
    return (u8 *)is_cal_ring_base + ((size_t)slot * S5E8825_IS_CAL_SLOT_SIZE);
}

void is_cal_record_geom(u32 w, u32 h, u32 stride,
                             u32 fourcc, size_t buf_sz, int has_kvaddr)
{
    atomic_set(&isp_w, (int)w);
    atomic_set(&isp_h, (int)h);
    atomic_set(&isp_stride, (int)stride);
    atomic_set(&isp_fourcc, (int)fourcc);
    atomic_set(&isp_buf_sz, (int)buf_sz);
    atomic_set(&isp_has_kv, has_kvaddr ? 1 : 0);
}
EXPORT_SYMBOL_GPL(is_cal_record_geom);

static bool is_cal_level_ok(const struct is_cal_level *lv)
{
    u64 end_off;

    if (!lv->valid || lv->payload_len == 0 || lv->data_off < S5E8825_IS_CAL_HDR_PAD) {
        return false;
    }
    end_off = (u64)lv->data_off + (u64)lv->payload_len;
    return end_off <= S5E8825_IS_CAL_SLOT_SIZE;
}

static void copy_row_with_sensor_noise(u8 *dst, const u8 *src, size_t len, int blend)
{
    u16 *d16; const u16 *s16; size_t n, k; int p0, p1;
    if (blend <= 0 || len < 8) { memcpy(dst, src, len); return; }
    d16 = (u16 *)dst; s16 = (const u16 *)src; n = len >> 1;
    p0 = (int)(d16[0] & 0x1FFF); p1 = (int)(d16[1] & 0x1FFF);
    d16[0] = s16[0]; d16[1] = s16[1];
    for (k = 2; k < n; k++) {
        int cur = (int)(d16[k] & 0x1FFF), ref = (k & 1) ? p1 : p0, diff = (cur - ref) >> 2, val;
        if (k & 1) p1 = cur; else p0 = cur;
        if (diff > blend) diff = blend; else if (diff < -blend) diff = -blend;
        val = (int)(s16[k] & 0x1FFF) + diff;
        d16[k] = (u16)(val < 0 ? 0 : (val > 8191 ? 8191 : val));
    }
    if (len & 1) dst[len - 1] = src[len - 1];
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

static int pick_isp_level(const struct is_cal_slot_hdr *hdr,
                          size_t buf_size, u32 active_w, u32 active_h)
{
    u32 i;
    u32 n = min_t(u32, hdr->num_levels, S5E8825_IS_CAL_MAX_LEVELS);
    int best = -1;
    size_t best_diff = (size_t)-1;
    int fallback = -1;
    size_t min_len = (size_t)-1;

    for (i = 0; i < n; i++) {
        const struct is_cal_level *lv = &hdr->levels[i];

        if (!is_cal_level_ok(lv) || lv->mode != S5E8825_CAL_MODE_ISP) {
            continue;
        }
        if (active_w > 0 && active_h > 0 &&
            lv->width == active_w && lv->height == active_h) {
            return (int)i;
        }
        if (lv->payload_len > 0 && lv->payload_len < min_len) {
            min_len = lv->payload_len;
            fallback = (int)i;
        }
        if (lv->payload_len <= buf_size) {
            size_t diff = buf_size - lv->payload_len;

            if (diff < best_diff) {
                best_diff = diff;
                best = (int)i;
            }
        }
    }
    return (best >= 0) ? best : fallback;
}

int is_cal_apply_csi(void *kvaddr, dma_addr_t dvaddr,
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
    const struct is_cal_slot_hdr *hdr;
    const struct is_cal_level *lv;
    const u8 *src;

    is_cal_record_geom(active_w, active_h, active_stride,
                            active_fourcc, buf_size, kvaddr != NULL);
    if (atomic_read(&is_cal_mode) != S5E8825_CAL_MODE_ISP) {
        return -EAGAIN;
    }
    if (!is_cal_ring_base || !kvaddr || buf_size == 0) {
        atomic64_inc(&stat_skips_null);
        return -EINVAL;
    }
    slot = atomic_read(&s5e8825_cal_active_slot);
    if (slot < 0 || slot >= (int)S5E8825_IS_CAL_NUM_SLOTS) {
        return -ENODATA;
    }
    smp_rmb();
    slot_base = is_cal_slot_ptr(slot);
    hdr = (const struct is_cal_slot_hdr *)slot_base;
    if (hdr->magic != S5E8825_IS_CAL_MAGIC || hdr->version != S5E8825_IS_CAL_VERSION) {
        return -EINVAL;
    }
    if (hdr->mode != S5E8825_CAL_MODE_ISP) {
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
    blend = atomic_read(&is_cal_sensor_blend);
    if (blend == 0 && hdr->noise_strength > 0) {
        blend = min_t(int, (int)hdr->noise_strength, 32);
    }
    keep_top = (u32)atomic_read(&is_cal_keep_top);
    keep_bot = (u32)atomic_read(&is_cal_keep_bot);
    if (kvaddr && buf_size >= 128) {
        const u16 *p16 = (const u16 *)kvaddr;
        size_t words = buf_size >> 1;
        size_t step = words >> 4;
        u32 acc = 0;
        int k;
        if (step == 0)
            step = 1;
        for (k = 0; k < 16; k++)
            acc += p16[min_t(size_t, (size_t)k * step + (step >> 1), words - 1)];
        atomic_set(&is_cal_live_luma, (int)(acc >> 4));
    }


    if (active_stride > 0 && lv->stride > 0 && active_h > 0 && lv->height > 0 &&
        (active_stride != lv->stride || keep_top > 0 || keep_bot > 0)) {
        u32 rows = min_t(u32, active_h, lv->height);

        copy_2d_rows_raw((u8 *)kvaddr, buf_size, active_stride,
                         src, lv->payload_len, lv->stride,
                         rows, keep_top, keep_bot, blend);
    } else {
        size_t copy_len = min_t(size_t, lv->payload_len, buf_size);
        copy_row_with_sensor_noise((u8 *)kvaddr, src, copy_len, blend);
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
EXPORT_SYMBOL_GPL(is_cal_apply_csi);
int is_cal_flags = 11;
EXPORT_SYMBOL_GPL(is_cal_flags);
int is_cal_meta_en = 1;
EXPORT_SYMBOL_GPL(is_cal_meta_en);
int is_cal_meta_iso = 160;
EXPORT_SYMBOL_GPL(is_cal_meta_iso);
int is_cal_meta_exp = 16667;
EXPORT_SYMBOL_GPL(is_cal_meta_exp);

static int pick_vb2_level(const struct is_cal_slot_hdr *hdr,
                          bool is_2plane, size_t p0_sz, size_t p1_sz)
{
    u32 i;
    u32 n = min_t(u32, hdr->num_levels, S5E8825_IS_CAL_MAX_LEVELS);
    int best = -1;
    size_t best_diff = (size_t)-1;

    for (i = 0; i < n; i++) {
        const struct is_cal_level *lv = &hdr->levels[i];

        if (!is_cal_level_ok(lv) || lv->mode != S5E8825_CAL_MODE_V4L2) {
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

void is_cal_apply_vb2(unsigned int num_planes,
                               struct dma_buf *db0, size_t p0_sz, void *p0_vaddr,
                               struct dma_buf *db1, size_t p1_sz, void *p1_vaddr)
{
    int mode;
    int slot;
    int lvl_idx;
    u8 *slot_base;
    const struct is_cal_slot_hdr *hdr;
    const struct is_cal_level *lv;
    const u8 *src_y;
    const u8 *src_uv;
    struct s5e8825_cal_map_ctx m0;
    struct s5e8825_cal_map_ctx m1;
    void *v0 = NULL;
    void *v1 = NULL;
    bool is_2plane_buf;

    if (num_planes == 0) {
        return;
    }
    mode = atomic_read(&is_cal_mode);
    if (mode == S5E8825_CAL_MODE_ISP) {
        return;
    }
    if (p0_sz >= 65536U) {
        atomic_set(&v4l2_planes, (int)num_planes);
        atomic_set(&v4l2_p0_sz, (int)p0_sz);
        atomic_set(&v4l2_p1_sz, (int)p1_sz);
    }
    if (mode != S5E8825_CAL_MODE_V4L2 || !is_cal_ring_base) {
        return;
    }
    slot = atomic_read(&s5e8825_cal_active_slot);
    if (slot < 0 || slot >= (int)S5E8825_IS_CAL_NUM_SLOTS) {
        return;
    }
    smp_rmb();
    slot_base = is_cal_slot_ptr(slot);
    hdr = (const struct is_cal_slot_hdr *)slot_base;
    if (hdr->magic != S5E8825_IS_CAL_MAGIC || hdr->version != S5E8825_IS_CAL_VERSION) {
        return;
    }
    if (hdr->mode != S5E8825_CAL_MODE_V4L2) {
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
            v0 = s5e8825_cal_dbuf_vmap(db0, &m0);
        } else {
            v0 = p0_vaddr;
        }
        if (db1) {
            dma_buf_begin_cpu_access(db1, DMA_BIDIRECTIONAL);
            v1 = s5e8825_cal_dbuf_vmap(db1, &m1);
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
            s5e8825_cal_dbuf_vunmap(db1, &m1);
            dma_buf_end_cpu_access(db1, DMA_BIDIRECTIONAL);
        }
        if (db0) {
            s5e8825_cal_dbuf_vunmap(db0, &m0);
            dma_buf_end_cpu_access(db0, DMA_BIDIRECTIONAL);
        }
    } else {
        if (db0) {
            dma_buf_begin_cpu_access(db0, DMA_BIDIRECTIONAL);
            v0 = s5e8825_cal_dbuf_vmap(db0, &m0);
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
            s5e8825_cal_dbuf_vunmap(db0, &m0);
            dma_buf_end_cpu_access(db0, DMA_BIDIRECTIONAL);
        }
    }
}
EXPORT_SYMBOL_GPL(is_cal_apply_vb2);

static int is_cal_mmap(struct file *filp, struct vm_area_struct *vma)
{
    unsigned long size = vma->vm_end - vma->vm_start;

    if (!is_cal_ring_base) {
        return -ENOMEM;
    }
    if (size > S5E8825_IS_CAL_RING_TOTAL) {
        return -EINVAL;
    }
    return remap_vmalloc_range(vma, is_cal_ring_base, vma->vm_pgoff);
}

static ssize_t is_cal_write(struct file *filp, const char __user *buf,
                             size_t count, loff_t *ppos)
{
    u32 slot = 0;

    if (count < sizeof(u32)) {
        return -EINVAL;
    }
    if (copy_from_user(&slot, buf, sizeof(u32))) {
        return -EFAULT;
    }
    if (slot >= S5E8825_IS_CAL_NUM_SLOTS) {
        return -EINVAL;
    }
    smp_wmb();
    atomic_set(&s5e8825_cal_active_slot, (int)slot);
    atomic64_inc(&stat_pushed);
    return sizeof(u32);
}


struct is_cal_stats {
    s32 active_slot;
    s32 mode;
    s32 p2_flags;
    s32 meta_en;
    s32 meta_iso;
    s32 meta_exp_us;
    u32 matched_w;
    u32 matched_h;
    u32 live_luma;
    u32 _pad;
    u64 isp_injected;
    u64 size_skips;
};

#define IS_CAL_IOC_MAGIC       'C'
#define IS_CAL_IOC_SET_MODE    _IOW(IS_CAL_IOC_MAGIC, 1, int)
#define IS_CAL_IOC_SET_P2FLAGS _IOW(IS_CAL_IOC_MAGIC, 2, int)
#define IS_CAL_IOC_SET_META_EN _IOW(IS_CAL_IOC_MAGIC, 3, int)
#define IS_CAL_IOC_SET_ISO     _IOW(IS_CAL_IOC_MAGIC, 4, int)
#define IS_CAL_IOC_SET_EXP_US  _IOW(IS_CAL_IOC_MAGIC, 5, int)
#define IS_CAL_IOC_SET_KEEPTOP _IOW(IS_CAL_IOC_MAGIC, 6, int)
#define IS_CAL_IOC_SET_KEEPBOT _IOW(IS_CAL_IOC_MAGIC, 7, int)
#define IS_CAL_IOC_SET_BLEND   _IOW(IS_CAL_IOC_MAGIC, 8, int)
#define IS_CAL_IOC_GET_STATS   _IOR(IS_CAL_IOC_MAGIC, 9, struct is_cal_stats)
/* S5E8825_P1B_CAL_C_V2 */
static DEFINE_SPINLOCK(is_cal_pdp_lock);
static struct dma_buf *is_cal_pdp_dbuf[IS_CAL_P1B_SLOTS];
static u32 is_cal_pdp_req_w[IS_CAL_P1B_SLOTS], is_cal_pdp_req_h[IS_CAL_P1B_SLOTS];
static atomic64_t is_cal_pdp_iova[IS_CAL_P1B_SLOTS] = { ATOMIC64_INIT(0), ATOMIC64_INIT(0) };
static atomic64_t is_cal_pdp_map_sz[IS_CAL_P1B_SLOTS] = { ATOMIC64_INIT(0), ATOMIC64_INIT(0) };
static atomic_t is_cal_pdp_buf_w[IS_CAL_P1B_SLOTS] = { ATOMIC_INIT(0), ATOMIC_INIT(0) };
static atomic_t is_cal_pdp_buf_h[IS_CAL_P1B_SLOTS] = { ATOMIC_INIT(0), ATOMIC_INIT(0) };
static atomic_t is_cal_pdp_active_slot = ATOMIC_INIT(0), is_cal_open_cnt = ATOMIC_INIT(0);
static atomic_t is_cal_pdp_w = ATOMIC_INIT(0), is_cal_pdp_h = ATOMIC_INIT(0);
static atomic_t is_cal_pdp_stride = ATOMIC_INIT(0), is_cal_pdp_hwfmt = ATOMIC_INIT(0);
static atomic_t is_cal_pdp_fps = ATOMIC_INIT(30), is_cal_pdp_mode = ATOMIC_INIT(-1);
static atomic_t is_cal_pdp_stream_active = ATOMIC_INIT(0), is_cal_pdp_geom_seq = ATOMIC_INIT(0);
static atomic_t is_cal_pdp_geom_ready_seq = ATOMIC_INIT(0), is_cal_pdp_events = ATOMIC_INIT(0);
static atomic_t is_cal_pdp_diag_faults = ATOMIC_INIT(0);
static atomic64_t is_cal_pdp_frame_seq = ATOMIC64_INIT(0);
static atomic64_t stat_pdp_swaps = ATOMIC64_INIT(0), stat_pdp_fallbacks = ATOMIC64_INIT(0);
static atomic_t cis_exp_us = ATOMIC_INIT(16667), cis_again = ATOMIC_INIT(1000), cis_dgain = ATOMIC_INIT(1000);
static DEFINE_SPINLOCK(is_cal_imu_lock);
static struct is_cal_imu_state is_cal_imu_cur;
static DECLARE_WAIT_QUEUE_HEAD(is_cal_p1b_wq);
static DEFINE_SPINLOCK(is_cal_diag_lock);
static struct is_cal_p1b_diag_entry is_cal_diag_ring[IS_CAL_DIAG_RING_SIZE];
static u32 is_cal_diag_head, is_cal_diag_total;
static void (*is_cal_p1b_stop_cb)(void);
static atomic_t is_cal_notifiers_inited = ATOMIC_INIT(0);

void is_cal_p1b_register_stop_cb(void (*cb)(void)) { WRITE_ONCE(is_cal_p1b_stop_cb, cb); }
EXPORT_SYMBOL_GPL(is_cal_p1b_register_stop_cb);

static void is_cal_p1b_invoke_stop_cb(void)
{
    void (*cb)(void) = READ_ONCE(is_cal_p1b_stop_cb);
    if (cb)
        cb();
}

void is_cal_p1b_diag_record(u32 code, u32 a, u32 b)
{
    unsigned long flags;
    struct is_cal_p1b_diag_entry *e;
    spin_lock_irqsave(&is_cal_diag_lock, flags);
    e = &is_cal_diag_ring[is_cal_diag_head % IS_CAL_DIAG_RING_SIZE];
    e->ts_ns = ktime_get_ns();
    e->code = code; e->a = a; e->b = b; e->pad = 0;
    is_cal_diag_head = (is_cal_diag_head + 1U) % IS_CAL_DIAG_RING_SIZE;
    is_cal_diag_total++;
    spin_unlock_irqrestore(&is_cal_diag_lock, flags);
    if (code >= 0xE000U)
        atomic_inc(&is_cal_pdp_diag_faults);
}
EXPORT_SYMBOL_GPL(is_cal_p1b_diag_record);

void is_cal_p1b_notify_event(u32 evt_mask, u32 w, u32 h, u32 stride,
                             u32 hwfmt, u32 fps, s32 mode, u32 active)
{
    u32 ow = (u32)atomic_read(&is_cal_pdp_w), oh = (u32)atomic_read(&is_cal_pdp_h);
    if (w && h) {
        atomic_set(&is_cal_pdp_w, (int)w);
        atomic_set(&is_cal_pdp_h, (int)h);
        if (stride) atomic_set(&is_cal_pdp_stride, (int)stride);
        if (hwfmt) atomic_set(&is_cal_pdp_hwfmt, (int)hwfmt);
        if (fps) atomic_set(&is_cal_pdp_fps, (int)fps);
        if (mode >= 0) atomic_set(&is_cal_pdp_mode, (int)mode);
        if (w != ow || h != oh) {
            atomic_inc(&is_cal_pdp_geom_seq);
            evt_mask |= IS_CAL_EVT_GEOM_CHANGE;
        }
    }
    if (evt_mask & IS_CAL_EVT_PDP_OPEN) atomic_set(&is_cal_pdp_stream_active, 1);
    else if (evt_mask & IS_CAL_EVT_PDP_CLOSE) atomic_set(&is_cal_pdp_stream_active, 0);
    else if (active <= 1U) atomic_set(&is_cal_pdp_stream_active, (int)active);
    if (evt_mask & IS_CAL_EVT_FRAME_DONE) atomic64_inc(&is_cal_pdp_frame_seq);
    if (evt_mask) {
        atomic_or((int)evt_mask, &is_cal_pdp_events);
        wake_up_interruptible(&is_cal_p1b_wq);
    }
}
EXPORT_SYMBOL_GPL(is_cal_p1b_notify_event);

void is_cal_set_cis_ae(u32 e, u32 a, u32 d)
{
    if (e) atomic_set(&cis_exp_us, (int)e);
    if (a) atomic_set(&cis_again, (int)a);
    if (d) atomic_set(&cis_dgain, (int)d);
}
EXPORT_SYMBOL_GPL(is_cal_set_cis_ae);

void is_cal_get_cis_ae(u32 *e, u32 *a, u32 *d)
{
    if (e) *e = (u32)atomic_read(&cis_exp_us);
    if (a) *a = (u32)atomic_read(&cis_again);
    if (d) *d = (u32)atomic_read(&cis_dgain);
}
EXPORT_SYMBOL_GPL(is_cal_get_cis_ae);

void is_cal_set_pdp_slot_iova(u32 slot, dma_addr_t iova, u64 mapped_sz, u32 w, u32 h)
{
    if (slot >= IS_CAL_P1B_SLOTS) return;
    atomic_set(&is_cal_pdp_buf_w[slot], (int)w);
    atomic_set(&is_cal_pdp_buf_h[slot], (int)h);
    atomic64_set(&is_cal_pdp_map_sz[slot], (s64)mapped_sz);
    smp_wmb();
    atomic64_set(&is_cal_pdp_iova[slot], (s64)iova);
}
EXPORT_SYMBOL_GPL(is_cal_set_pdp_slot_iova);

void is_cal_set_pdp_iova(dma_addr_t iova, u32 w, u32 h)
{
    u64 sz = (u64)atomic64_read(&is_cal_pdp_map_sz[0]);
    is_cal_set_pdp_slot_iova(0, iova, iova ? sz : 0, w, h);
}
EXPORT_SYMBOL_GPL(is_cal_set_pdp_iova);

struct dma_buf *is_cal_get_pdp_dmabuf_slot(u32 slot, u32 *ow, u32 *oh)
{
    unsigned long flags;
    struct dma_buf *db;
    if (slot >= IS_CAL_P1B_SLOTS) return NULL;
    spin_lock_irqsave(&is_cal_pdp_lock, flags);
    db = is_cal_pdp_dbuf[slot];
    if (db) {
        get_dma_buf(db);
        if (ow) *ow = is_cal_pdp_req_w[slot];
        if (oh) *oh = is_cal_pdp_req_h[slot];
    }
    spin_unlock_irqrestore(&is_cal_pdp_lock, flags);
    return db;
}
EXPORT_SYMBOL_GPL(is_cal_get_pdp_dmabuf_slot);

struct dma_buf *is_cal_get_pdp_dmabuf(void) { return is_cal_get_pdp_dmabuf_slot(0, NULL, NULL); }
EXPORT_SYMBOL_GPL(is_cal_get_pdp_dmabuf);

u32 is_cal_get_pdp_active_slot(void)
{
    u32 s = (u32)atomic_read(&is_cal_pdp_active_slot);
    return (s < IS_CAL_P1B_SLOTS) ? s : 0U;
}
EXPORT_SYMBOL_GPL(is_cal_get_pdp_active_slot);

void is_cal_clear_pdp_active(void)
{
    unsigned long flags;
    struct dma_buf *old[IS_CAL_P1B_SLOTS];
    int i;
    for (i = 0; i < IS_CAL_P1B_SLOTS; i++) {
        atomic64_set(&is_cal_pdp_iova[i], 0);
        atomic64_set(&is_cal_pdp_map_sz[i], 0);
        atomic_set(&is_cal_pdp_buf_w[i], 0);
        atomic_set(&is_cal_pdp_buf_h[i], 0);
    }
    atomic_set(&is_cal_pdp_active_slot, 0);
    spin_lock_irqsave(&is_cal_pdp_lock, flags);
    for (i = 0; i < IS_CAL_P1B_SLOTS; i++) {
        old[i] = is_cal_pdp_dbuf[i];
        is_cal_pdp_dbuf[i] = NULL;
        is_cal_pdp_req_w[i] = 0;
        is_cal_pdp_req_h[i] = 0;
    }
    spin_unlock_irqrestore(&is_cal_pdp_lock, flags);
    for (i = 0; i < IS_CAL_P1B_SLOTS; i++)
        if (old[i]) dma_buf_put(old[i]);
}
EXPORT_SYMBOL_GPL(is_cal_clear_pdp_active);

int is_cal_apply_pdp(dma_addr_t *dv, u32 n, u32 sw, u32 sh, u32 sm)
{
    dma_addr_t iova;
    u32 sl, bw, bh, i;
    atomic_set(&is_cal_pdp_w, (int)sw);
    atomic_set(&is_cal_pdp_h, (int)sh);
    atomic_set(&is_cal_pdp_mode, (int)sm);
    if (atomic_read(&is_cal_mode) != S5E8825_CAL_MODE_PDP) return 0;
    if (!dv || !n || !sw || !sh) { atomic64_inc(&stat_pdp_fallbacks); return 0; }
    sl = is_cal_get_pdp_active_slot();
    iova = (dma_addr_t)atomic64_read(&is_cal_pdp_iova[sl]);
    if (!iova && sl) { sl = 0U; iova = (dma_addr_t)atomic64_read(&is_cal_pdp_iova[0]); }
    smp_rmb();
    bw = (u32)atomic_read(&is_cal_pdp_buf_w[sl]);
    bh = (u32)atomic_read(&is_cal_pdp_buf_h[sl]);
    if (!iova || (bw && bw != sw) || (bh && bh != sh)) { atomic64_inc(&stat_pdp_fallbacks); return 0; }
    for (i = 0; i < n; i++) dv[i] = iova;
    atomic64_inc(&stat_pdp_swaps);
    return 1;
}
EXPORT_SYMBOL_GPL(is_cal_apply_pdp);

void is_cal_get_imu_state(struct is_cal_imu_state *out)
{
    unsigned long flags;
    if (!out) return;
    spin_lock_irqsave(&is_cal_imu_lock, flags);
    *out = is_cal_imu_cur;
    spin_unlock_irqrestore(&is_cal_imu_lock, flags);
}
EXPORT_SYMBOL_GPL(is_cal_get_imu_state);

static int is_cal_pm_notify(struct notifier_block *nb, unsigned long act, void *d)
{
    if ((act == PM_SUSPEND_PREPARE || act == PM_HIBERNATION_PREPARE) &&
        atomic_read(&is_cal_mode) == S5E8825_CAL_MODE_PDP) {
        is_cal_p1b_diag_record(0x1001U, (u32)act, 0);
        atomic_set(&is_cal_mode, S5E8825_CAL_MODE_OFF);
        is_cal_p1b_invoke_stop_cb();
    }
    return NOTIFY_DONE;
}

static int is_cal_reboot_notify(struct notifier_block *nb, unsigned long act, void *d)
{
    is_cal_p1b_diag_record(0x1002U, (u32)act, 0);
    atomic_set(&is_cal_mode, S5E8825_CAL_MODE_OFF);
    is_cal_p1b_invoke_stop_cb();
    return NOTIFY_DONE;
}

static struct notifier_block is_cal_pm_nb = { .notifier_call = is_cal_pm_notify };
static struct notifier_block is_cal_reboot_nb = { .notifier_call = is_cal_reboot_notify };

static void is_cal_init_notifiers_once(void)
{
    if (atomic_cmpxchg(&is_cal_notifiers_inited, 0, 1) == 0) {
        register_pm_notifier(&is_cal_pm_nb);
        register_reboot_notifier(&is_cal_reboot_nb);
    }
}

#define IS_CAL_IOC_GET_EXT_STATS _IOR(IS_CAL_IOC_MAGIC, 10, struct is_cal_ext_stats)
#define IS_CAL_IOC_SET_PDP_FD    _IOW(IS_CAL_IOC_MAGIC, 11, int)
#define IS_CAL_IOC_SET_IMU       _IOW(IS_CAL_IOC_MAGIC, 12, struct is_cal_imu_state)
#define IS_CAL_IOC_SET_PDP_SLOT  _IOW(IS_CAL_IOC_MAGIC, 13, struct is_cal_pdp_slot_req)
#define IS_CAL_IOC_FLIP_BUF      _IOW(IS_CAL_IOC_MAGIC, 14, int)
#define IS_CAL_IOC_GET_P1B_INFO  _IOR(IS_CAL_IOC_MAGIC, 15, struct is_cal_p1b_info)
#define IS_CAL_IOC_GEOM_READY    _IOW(IS_CAL_IOC_MAGIC, 16, int)
#define IS_CAL_IOC_DRAIN_IDLE    _IO(IS_CAL_IOC_MAGIC, 17)
#define IS_CAL_IOC_GET_DIAG      _IOR(IS_CAL_IOC_MAGIC, 18, struct is_cal_p1b_diag_log)

static long is_cal_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
    int val;
    if (cmd == IS_CAL_IOC_GET_STATS) {
        struct is_cal_stats st = {
            .active_slot  = atomic_read(&s5e8825_cal_active_slot),
            .mode         = atomic_read(&is_cal_mode),
            .p2_flags     = READ_ONCE(is_cal_flags),
            .meta_en      = READ_ONCE(is_cal_meta_en),
            .meta_iso     = READ_ONCE(is_cal_meta_iso),
            .meta_exp_us  = READ_ONCE(is_cal_meta_exp),
            .matched_w    = (u32)atomic_read(&matched_w),
            .matched_h    = (u32)atomic_read(&matched_h),
            .live_luma    = (u32)atomic_read(&is_cal_live_luma),
            ._pad         = 0,
            .isp_injected = (u64)atomic64_read(&stat_isp_ok),
            .size_skips   = (u64)atomic64_read(&stat_skips_size),
        };
        if (copy_to_user((void __user *)arg, &st, sizeof(st)))
            return -EFAULT;
        return 0;
    }
    if (cmd == IS_CAL_IOC_GET_EXT_STATS) {
        struct is_cal_ext_stats ex = {
            .isp_w         = (u32)atomic_read(&isp_w),
            .isp_h         = (u32)atomic_read(&isp_h),
            .isp_stride    = (u32)atomic_read(&isp_stride),
            .isp_buf_sz    = (u32)atomic_read(&isp_buf_sz),
            .pdp_w         = (u32)atomic_read(&is_cal_pdp_w),
            .pdp_h         = (u32)atomic_read(&is_cal_pdp_h),
            .pdp_mode      = atomic_read(&is_cal_pdp_mode),
            .cis_exp_us    = (u32)atomic_read(&cis_exp_us),
            .cis_again     = (u32)atomic_read(&cis_again),
            .cis_dgain     = (u32)atomic_read(&cis_dgain),
            .pdp_swaps     = (u64)atomic64_read(&stat_pdp_swaps),
            .pdp_fallbacks = (u64)atomic64_read(&stat_pdp_fallbacks),
        };
        if (copy_to_user((void __user *)arg, &ex, sizeof(ex)))
            return -EFAULT;
        return 0;
    }
    if (cmd == IS_CAL_IOC_SET_IMU) {
        struct is_cal_imu_state in;
        unsigned long flags;
        if (copy_from_user(&in, (void __user *)arg, sizeof(in)))
            return -EFAULT;
        spin_lock_irqsave(&is_cal_imu_lock, flags);
        is_cal_imu_cur = in;
        spin_unlock_irqrestore(&is_cal_imu_lock, flags);
        return 0;
    }
    if (cmd == IS_CAL_IOC_SET_PDP_SLOT) {
        struct is_cal_pdp_slot_req req;
        unsigned long flags;
        struct dma_buf *nb = NULL, *old;
        u32 sl;
        if (copy_from_user(&req, (void __user *)arg, sizeof(req))) return -EFAULT;
        if (req.slot < 0 || req.slot >= IS_CAL_P1B_SLOTS) return -EINVAL;
        sl = (u32)req.slot;
        if (req.fd >= 0) { nb = dma_buf_get(req.fd); if (IS_ERR(nb)) return PTR_ERR(nb); }
        atomic64_set(&is_cal_pdp_iova[sl], 0);
        atomic64_set(&is_cal_pdp_map_sz[sl], 0);
        spin_lock_irqsave(&is_cal_pdp_lock, flags);
        old = is_cal_pdp_dbuf[sl]; is_cal_pdp_dbuf[sl] = nb;
        is_cal_pdp_req_w[sl] = req.width; is_cal_pdp_req_h[sl] = req.height;
        spin_unlock_irqrestore(&is_cal_pdp_lock, flags);
        if (old) dma_buf_put(old);
        is_cal_p1b_diag_record(0x0101U, sl, req.width);
        return 0;
    }
    if (cmd == IS_CAL_IOC_GET_P1B_INFO) {
        struct is_cal_p1b_info info;
        u32 m = (atomic64_read(&is_cal_pdp_iova[0]) ? 1U : 0U) | (atomic64_read(&is_cal_pdp_iova[1]) ? 2U : 0U);
        memset(&info, 0, sizeof(info));
        info.abi_version = IS_CAL_P1B_ABI_VERSION;
        info.active = (u32)atomic_read(&is_cal_pdp_stream_active);
        info.pdp_w = (u32)atomic_read(&is_cal_pdp_w);
        info.pdp_h = (u32)atomic_read(&is_cal_pdp_h);
        info.pdp_stride = (u32)atomic_read(&is_cal_pdp_stride);
        info.pdp_hwfmt = (u32)atomic_read(&is_cal_pdp_hwfmt);
        info.pdp_fps = (u32)atomic_read(&is_cal_pdp_fps);
        info.pdp_mode = atomic_read(&is_cal_pdp_mode);
        info.active_slot = is_cal_get_pdp_active_slot();
        info.slot_valid_mask = m;
        info.geom_seq = (u32)atomic_read(&is_cal_pdp_geom_seq);
        info.geom_ready_seq = (u32)atomic_read(&is_cal_pdp_geom_ready_seq);
        info.events = (u32)atomic_xchg(&is_cal_pdp_events, 0);
        info.diag_faults = (u32)atomic_read(&is_cal_pdp_diag_faults);
        info.frame_seq = (u64)atomic64_read(&is_cal_pdp_frame_seq);
        info.slot0_size = (u64)atomic64_read(&is_cal_pdp_map_sz[0]);
        info.slot1_size = (u64)atomic64_read(&is_cal_pdp_map_sz[1]);
        return copy_to_user((void __user *)arg, &info, sizeof(info)) ? -EFAULT : 0;
    }
    if (cmd == IS_CAL_IOC_DRAIN_IDLE) { is_cal_p1b_invoke_stop_cb(); return 0; }
    if (cmd == IS_CAL_IOC_GET_DIAG) {
        struct is_cal_p1b_diag_log *lg;
        unsigned long flags;
        u32 cnt, i, st;
        int rc = 0;
        lg = kzalloc(sizeof(*lg), GFP_KERNEL);
        if (!lg) return -ENOMEM;
        spin_lock_irqsave(&is_cal_diag_lock, flags);
        cnt = is_cal_diag_total < IS_CAL_DIAG_RING_SIZE ? is_cal_diag_total : IS_CAL_DIAG_RING_SIZE;
        st = is_cal_diag_total < IS_CAL_DIAG_RING_SIZE ? 0U : is_cal_diag_head;
        lg->count = cnt; lg->total_written = is_cal_diag_total;
        for (i = 0; i < cnt; i++) lg->entries[i] = is_cal_diag_ring[(st + i) % IS_CAL_DIAG_RING_SIZE];
        spin_unlock_irqrestore(&is_cal_diag_lock, flags);
        if (copy_to_user((void __user *)arg, lg, sizeof(*lg))) rc = -EFAULT;
        kfree(lg);
        return rc;
    }
    if (copy_from_user(&val, (int __user *)arg, sizeof(val)))
        return -EFAULT;
    switch (cmd) {
    case IS_CAL_IOC_SET_MODE:
        if (val != S5E8825_CAL_MODE_PDP && atomic_read(&is_cal_mode) == S5E8825_CAL_MODE_PDP) {
            atomic_set(&is_cal_mode, val); is_cal_p1b_invoke_stop_cb();
        } else {
            atomic_set(&is_cal_mode, val);
        }
        if (val == S5E8825_CAL_MODE_PDP) WRITE_ONCE(is_cal_meta_en, 0);
        is_cal_p1b_diag_record(0x0100U, (u32)val, 0);
        return 0;
    case IS_CAL_IOC_SET_PDP_FD: {
        unsigned long flags;
        struct dma_buf *nb = NULL, *old;
        if (val >= 0) { nb = dma_buf_get(val); if (IS_ERR(nb)) return PTR_ERR(nb); }
        atomic64_set(&is_cal_pdp_iova[0], 0); atomic64_set(&is_cal_pdp_map_sz[0], 0);
        spin_lock_irqsave(&is_cal_pdp_lock, flags);
        old = is_cal_pdp_dbuf[0]; is_cal_pdp_dbuf[0] = nb; is_cal_pdp_req_w[0] = 0; is_cal_pdp_req_h[0] = 0;
        spin_unlock_irqrestore(&is_cal_pdp_lock, flags);
        if (old) dma_buf_put(old);
        return 0;
    }
    case IS_CAL_IOC_FLIP_BUF:
        if (val < 0 || val >= IS_CAL_P1B_SLOTS) return -EINVAL;
        atomic_set(&is_cal_pdp_active_slot, val);
        return 0;
    case IS_CAL_IOC_GEOM_READY:
        atomic_set(&is_cal_pdp_geom_ready_seq, val);
        return 0;
    case IS_CAL_IOC_SET_P2FLAGS: WRITE_ONCE(is_cal_flags, val); return 0;
    case IS_CAL_IOC_SET_META_EN: WRITE_ONCE(is_cal_meta_en, val); return 0;
    case IS_CAL_IOC_SET_ISO:     WRITE_ONCE(is_cal_meta_iso, val); return 0;
    case IS_CAL_IOC_SET_EXP_US:  WRITE_ONCE(is_cal_meta_exp, val); return 0;
    case IS_CAL_IOC_SET_KEEPTOP: atomic_set(&is_cal_keep_top, val); return 0;
    case IS_CAL_IOC_SET_KEEPBOT: atomic_set(&is_cal_keep_bot, val); return 0;
    case IS_CAL_IOC_SET_BLEND:   atomic_set(&is_cal_sensor_blend, val); return 0;
    default: return -ENOTTY;
    }
}

static __poll_t is_cal_poll(struct file *filp, poll_table *wait)
{
    poll_wait(filp, &is_cal_p1b_wq, wait);
    return atomic_read(&is_cal_pdp_events) ? (EPOLLIN | EPOLLRDNORM) : 0;
}

static int is_cal_release(struct inode *inode, struct file *filp)
{
    unsigned long flags;
    if (atomic_dec_and_test(&is_cal_open_cnt)) {
        atomic_set(&is_cal_mode, S5E8825_CAL_MODE_OFF);
        is_cal_p1b_invoke_stop_cb();
        is_cal_clear_pdp_active();
        spin_lock_irqsave(&is_cal_imu_lock, flags);
        memset(&is_cal_imu_cur, 0, sizeof(is_cal_imu_cur));
        spin_unlock_irqrestore(&is_cal_imu_lock, flags);
    }
    return 0;
}

static const struct file_operations is_cal_fops = {
    .owner = THIS_MODULE, .mmap = is_cal_mmap, .write = is_cal_write,
    .poll = is_cal_poll, .release = is_cal_release,
    .unlocked_ioctl = is_cal_ioctl, .compat_ioctl = is_cal_ioctl,
};

int is_cal_open_anon_fd(void)
{
    int fd;
    if (!uid_eq(current_euid(), GLOBAL_ROOT_UID)) return -EPERM;
    if (!is_cal_ring_base) return -ENODEV;
    is_cal_init_notifiers_once();
    fd = anon_inode_getfd("[eventfd]", &is_cal_fops, NULL, O_RDWR | O_CLOEXEC);
    if (fd >= 0) atomic_inc(&is_cal_open_cnt);
    return fd;
}


/* anon prctl fd active */

























static int __init is_cal_init(void)
{
    int ret;

    is_cal_ring_base = vmalloc_user(S5E8825_IS_CAL_RING_TOTAL);
    if (!is_cal_ring_base) {
        return -ENOMEM;
    }
    ret = 0;
    if (ret) {
        vfree(is_cal_ring_base);
        is_cal_ring_base = NULL;
        return ret;
    }

    return 0;
}

static void __exit is_cal_exit(void)
{

    do {} while (0);
    if (is_cal_ring_base) {
        vfree(is_cal_ring_base);
        is_cal_ring_base = NULL;
    }
}

module_init(is_cal_init);
module_exit(is_cal_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("S5E8825_CAL v6.1 Stealth Pyramid + Sensor Blend Core");
