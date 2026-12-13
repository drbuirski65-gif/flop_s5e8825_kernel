// SPDX-License-Identifier: GPL-2.0
/*
 * vcam_inj v5.3 - Exynos 1280 Universal All-Stream Virtual Camera Engine
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/rcupdate.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <linux/cred.h>
#include <linux/preempt.h>
#include <linux/irqflags.h>
#include <linux/math64.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include "vcam_inj.h"

#define VCAM_ABI_VER 53U
#define VCAM_CTRL_MAGIC 0x56434D32U
#define VCAM_FRAME_MAGIC 0x56434635U
#define VCAM_PRNU_MAGIC 0x554E5250U
#define VCAM_DSNU_MAGIC 0x554E5344U

#define VCAM_CMD_CTRL 1U
#define VCAM_CMD_KILL 2U
#define VCAM_CMD_DEBUG 3U
#define VCAM_CMD_PAUSE 4U

#define VCAM_F_STATIC (1U << 0)
#define VCAM_F_BT709 (1U << 1)
#define VCAM_F_AMBIENT (1U << 2)
#define VCAM_F_NV21 (1U << 3)

#define VCAM_CF_HFLIP (1U << 0)
#define VCAM_CF_VIGNETTE (1U << 1)
#define VCAM_CF_BAND50 (1U << 2)
#define VCAM_CF_SHARP (1U << 3)
#define VCAM_CF_NV21 (1U << 4)
#define VCAM_CF_ROT90 (1U << 5)
#define VCAM_CF_ROT180 (1U << 6)
#define VCAM_CF_ROT270 (1U << 7)

#define VCAM_SLOTS 3
#define VCAM_MAX_STREAMS 32
#define VCAM_MAX_DIM 4608U
#define VCAM_MIN_DIM 64U
#define VCAM_MAX_PAYLOAD (32U * 1024U * 1024U)
#define VCAM_LOG_SLOTS 24

struct vcam_ctrl_pkt {
    u32 magic, cmd, zoom_q8;
    s32 pan_x_q8, pan_y_q8, bright;
    u32 cflags, reserved;
} __packed;

struct vcam_frame_hdr {
    u32 magic, width, height, flags, stream_gen, reserved[3];
} __packed;

struct vcam_cal_hdr {
    u32 magic;
    u16 w, h;
    u32 scale_q, extra;
} __packed;

struct vcam_cal_map {
    u32 w, h, scale_q, extra;
    s8 *data;
    struct rcu_head rcu;
};

struct vcam_slot {
    u8 *nv12;
    size_t cap;
    u32 w, h, flags, gen;
    atomic_t readers;
};

struct vcam_stream_ent {
    struct vb2_queue *q;
    u32 w, h, stride, pixfmt, num_planes;
    u32 hits, skips;
    u8 active, fade;
    unsigned long last_jiffies;
};

struct vcam_dim { u32 w, h; };
static const struct vcam_dim vcam_dims[] = {
    {4128, 3096}, {4128, 2322}, {4000, 3000}, {3840, 2160},
    {2560, 1440}, {2400, 1080}, {1920, 1080}, {1600, 1200},
    {1440, 1080}, {1280, 960},  {1280, 720},  {1080, 2400},
    {1080, 1920}, {1080, 1440}, {1080, 1080}, {960, 720},
    {960, 540},   {848, 480},   {800, 600},   {720, 1280},
    {720, 960},   {720, 720},   {720, 576},   {720, 480},
    {640, 480},   {640, 360},   {480, 640},   {480, 360},
    {512, 384},   {320, 240},
};

static struct vcam_slot vcam_slots[VCAM_SLOTS];
static struct vcam_stream_ent vcam_streams[VCAM_MAX_STREAMS];
static DEFINE_SPINLOCK(vcam_stm_lock);
static DEFINE_MUTEX(vcam_wr_mtx);

static struct vcam_cal_map __rcu *vcam_prnu_map;
static struct vcam_cal_map __rcu *vcam_dsnu_map;

static atomic_t vcam_ready = ATOMIC_INIT(0);
static atomic_t vcam_active = ATOMIC_INIT(0);
static atomic_t vcam_paused = ATOMIC_INIT(0);
static atomic_t vcam_active_slot = ATOMIC_INIT(-1);
static atomic_t vcam_fade = ATOMIC_INIT(0);
static atomic64_t vcam_dq_hits = ATOMIC64_INIT(0);
static atomic64_t vcam_dq_skips = ATOMIC64_INIT(0);

static u32 vcam_zoom_tgt = 256, vcam_zoom_cur = 256, vcam_cflags = 0, vcam_dbg = 0;
static s32 vcam_pan_x = 0, vcam_pan_y = 0, vcam_bright = 0;
static u32 vcam_last_w = 0, vcam_last_h = 0, vcam_last_gen = 0;
static u64 vcam_last_ts = 0, vcam_fps_t0 = 0, vcam_render_us = 0;
static u32 vcam_fps_cnt = 0, vcam_fps_val = 0;

static char vcam_ring[VCAM_LOG_SLOTS][96];
static u32 vcam_ring_idx;

static void vcam_ring_log(const char *fmt, ...)
{
    va_list ap;
    unsigned long flags;
    u32 slot;

    spin_lock_irqsave(&vcam_stm_lock, flags);
    slot = vcam_ring_idx++ % VCAM_LOG_SLOTS;
    va_start(ap, fmt);
    vsnprintf(vcam_ring[slot], sizeof(vcam_ring[slot]), fmt, ap);
    va_end(ap);
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
}

bool vcam_inj_is_active(void)
{
    return atomic_read(&vcam_active) && !atomic_read(&vcam_paused);
}
EXPORT_SYMBOL_GPL(vcam_inj_is_active);

static void vcam_cal_free_rcu(struct rcu_head *head)
{
    struct vcam_cal_map *m = container_of(head, struct vcam_cal_map, rcu);

    vfree(m->data);
    kfree(m);
}

static void vcam_reclaim_fn(struct work_struct *w)
{
    int i;

    mutex_lock(&vcam_wr_mtx);
    if (!atomic_read(&vcam_active)) {
        for (i = 0; i < VCAM_SLOTS; i++) {
            if (vcam_slots[i].nv12 && !atomic_read(&vcam_slots[i].readers)) {
                vfree(vcam_slots[i].nv12);
                vcam_slots[i].nv12 = NULL;
                vcam_slots[i].cap = 0;
            }
        }
    }
    mutex_unlock(&vcam_wr_mtx);
}
static DECLARE_DELAYED_WORK(vcam_reclaim_wk, vcam_reclaim_fn);

static inline u32 vcam_hash(u32 x)
{
    x ^= x >> 16; x *= 0x7feb352dU;
    x ^= x >> 15; x *= 0x846ca68bU;
    return x ^ (x >> 16);
}

static inline u8 vcam_clamp_y(int v, bool bt709)
{
    int lo = bt709 ? 0 : 16;
    int hi = bt709 ? 255 : 235;
    return (u8)(v < lo ? lo : (v > hi ? hi : v));
}

void vcam_inj_track_fmt(struct vb2_queue *q, u32 w, u32 h,
                        u32 stride, u32 pixfmt, u32 num_planes)
{
    unsigned long flags;
    int i, empty = -1, oldest = 0;

    if (!q || w < VCAM_MIN_DIM || h < VCAM_MIN_DIM ||
        w > VCAM_MAX_DIM || h > VCAM_MAX_DIM)
        return;
    if (stride < w)
        stride = w;

    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (vcam_streams[i].q == q) {
            vcam_streams[i].w = w;
            vcam_streams[i].h = h;
            vcam_streams[i].stride = stride;
            vcam_streams[i].pixfmt = pixfmt;
            vcam_streams[i].num_planes = num_planes;
            vcam_streams[i].active = 1;
            vcam_streams[i].fade = 6;
            vcam_streams[i].last_jiffies = jiffies;
            spin_unlock_irqrestore(&vcam_stm_lock, flags);
            return;
        }
        if (!vcam_streams[i].q && empty < 0)
            empty = i;
        if (time_before(vcam_streams[i].last_jiffies,
                        vcam_streams[oldest].last_jiffies))
            oldest = i;
    }
    i = (empty >= 0) ? empty : oldest;
    memset(&vcam_streams[i], 0, sizeof(vcam_streams[i]));
    vcam_streams[i].q = q;
    vcam_streams[i].w = w;
    vcam_streams[i].h = h;
    vcam_streams[i].stride = stride;
    vcam_streams[i].pixfmt = pixfmt;
    vcam_streams[i].num_planes = num_planes;
    vcam_streams[i].active = 1;
    vcam_streams[i].fade = 6;
    vcam_streams[i].last_jiffies = jiffies;
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
}
EXPORT_SYMBOL_GPL(vcam_inj_track_fmt);

void vcam_inj_queue_off(struct vb2_queue *q)
{
    unsigned long flags;
    int i;

    if (!q)
        return;
    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (vcam_streams[i].q == q) {
            vcam_streams[i].active = 0;
            vcam_streams[i].fade = 0;
            break;
        }
    }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
}
EXPORT_SYMBOL_GPL(vcam_inj_queue_off);

static bool vcam_lookup_stream(struct vb2_queue *q, u32 *ow, u32 *oh,
                               u32 *ostride, u32 *opixfmt, u8 *ofade)
{
    unsigned long flags;
    int i;
    bool found = false;

    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (vcam_streams[i].q == q && vcam_streams[i].w >= VCAM_MIN_DIM) {
            *ow = vcam_streams[i].w;
            *oh = vcam_streams[i].h;
            *ostride = vcam_streams[i].stride;
            *opixfmt = vcam_streams[i].pixfmt;
            *ofade = vcam_streams[i].fade;
            if (vcam_streams[i].fade > 0)
                vcam_streams[i].fade--;
            vcam_streams[i].active = 1;
            vcam_streams[i].last_jiffies = jiffies;
            found = true;
            break;
        }
    }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
    return found;
}

static void vcam_bump_stream_stat(struct vb2_queue *q, bool hit)
{
    unsigned long flags;
    int i;

    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (vcam_streams[i].q == q) {
            if (hit)
                vcam_streams[i].hits++;
            else
                vcam_streams[i].skips++;
            break;
        }
    }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
}

static bool vcam_infer_dim(struct vb2_buffer *vb, u32 *ow, u32 *oh, u32 *ostride)
{
    static const u32 aligns[] = { 16, 32, 64, 128 };
    size_t p0 = vb->planes[0].bytesused ? vb->planes[0].bytesused : vb->planes[0].length;
    size_t p1 = (vb->num_planes >= 2) ?
                (vb->planes[1].bytesused ? vb->planes[1].bytesused : vb->planes[1].length) : 0;
    int i, a;

    if (!p0)
        return false;

    for (i = 0; i < ARRAY_SIZE(vcam_dims); i++) {
        u32 w = vcam_dims[i].w, h = vcam_dims[i].h;

        if (vb->num_planes == 1) {
            if (p0 == (size_t)w * h * 3 / 2 ||
                p0 == PAGE_ALIGN((size_t)w * h * 3 / 2)) {
                *ow = w; *oh = h; *ostride = w;
                return true;
            }
        } else {
            if (p0 == (size_t)w * h || p0 == PAGE_ALIGN((size_t)w * h)) {
                if (!p1 || p1 >= (size_t)w * h / 2) {
                    *ow = w; *oh = h; *ostride = w;
                    return true;
                }
            }
            for (a = 0; a < ARRAY_SIZE(aligns); a++) {
                u32 st = ALIGN(w, aligns[a]);
                u32 ha = ALIGN(h, 16);

                if (p0 == (size_t)st * h ||
                    p0 == (size_t)st * ha ||
                    p0 == PAGE_ALIGN((size_t)st * h) ||
                    p0 == PAGE_ALIGN((size_t)st * ha)) {
                    *ow = w; *oh = h; *ostride = st;
                    return true;
                }
            }
        }
    }
    return false;
}

static inline u8 vcam_bilerp(const u8 *src, u32 sw, u32 sh, u32 stride,
                             u32 fx, u32 fy)
{
    u32 x0 = fx >> 8, y0 = fy >> 8;
    u32 wx = fx & 0xff, wy = fy & 0xff;
    u32 x1 = (x0 + 1 < sw) ? x0 + 1 : x0;
    u32 y1 = (y0 + 1 < sh) ? y0 + 1 : y0;
    const u8 *r0 = src + (size_t)y0 * stride;
    const u8 *r1 = src + (size_t)y1 * stride;
    u32 top = r0[x0] * (256 - wx) + r0[x1] * wx;
    u32 bot = r1[x0] * (256 - wx) + r1[x1] * wx;

    return (u8)((top * (256 - wy) + bot * wy + 32768) >> 16);
}

static void vcam_render_nv(const struct vcam_slot *s, u8 *dy, u8 *duv, u8 *dv,
                           u32 dw, u32 dh, u32 dst_stride, u32 dst_uv_stride,
                           u32 nplanes, u32 frame_id, u8 fade, bool is_nv21,
                           bool is_yv12)
{
    u32 sw = s->w, sh = s->h;
    const u8 *sy = s->nv12;
    const u8 *suv = s->nv12 + (size_t)sw * sh;
    u32 cflags = READ_ONCE(vcam_cflags);
    u32 zoom = READ_ONCE(vcam_zoom_cur);
    s32 pan_x = READ_ONCE(vcam_pan_x);
    s32 pan_y = READ_ONCE(vcam_pan_y);
    s32 bright = READ_ONCE(vcam_bright);
    bool hflip = !!(cflags & VCAM_CF_HFLIP);
    bool vig = !!(cflags & VCAM_CF_VIGNETTE);
    bool band50 = !!(cflags & VCAM_CF_BAND50);
    bool sharp = !!(cflags & VCAM_CF_SHARP);
    bool bt709 = !!(s->flags & VCAM_F_BT709);
    u32 eff_dw = dw, eff_dh = dh;
    u32 crop_w, crop_h, win_w, win_h;
    s32 base_x, base_y;
    u32 x, y;
    struct vcam_cal_map *prnu, *dsnu;
    int ae_drift;

    if (cflags & (VCAM_CF_ROT90 | VCAM_CF_ROT270)) {
        eff_dw = dh;
        eff_dh = dw;
    }

    if ((u64)sw * eff_dh > (u64)eff_dw * sh) {
        crop_h = sh;
        crop_w = (u32)div_u64((u64)sh * eff_dw, eff_dh);
    } else if ((u64)sw * eff_dh < (u64)eff_dw * sh) {
        crop_w = sw;
        crop_h = (u32)div_u64((u64)sw * eff_dh, eff_dw);
    } else {
        crop_w = sw;
        crop_h = sh;
    }
    if (crop_w < 16) crop_w = 16;
    if (crop_h < 16) crop_h = 16;

    if (zoom < 192) zoom = 192;
    if (zoom > 1024) zoom = 1024;
    win_w = (crop_w * 256U) / zoom;
    win_h = (crop_h * 256U) / zoom;
    if (win_w > sw) win_w = sw;
    if (win_h > sh) win_h = sh;
    if (win_w < 16) win_w = 16;
    if (win_h < 16) win_h = 16;

    base_x = (s32)(sw - win_w) / 2 + (pan_x * (s32)win_w) / 512;
    base_y = (s32)(sh - win_h) / 2 + (pan_y * (s32)win_h) / 512;
    if (base_x < 0) base_x = 0;
    if (base_y < 0) base_y = 0;
    if (base_x + (s32)win_w > (s32)sw) base_x = (s32)(sw - win_w);
    if (base_y + (s32)win_h > (s32)sh) base_y = (s32)(sh - win_h);

    ae_drift = ((int)((frame_id % 180U)) - 90);
    if (ae_drift < 0) ae_drift = -ae_drift;
    ae_drift = (ae_drift - 45) / 22;

    rcu_read_lock();
    prnu = rcu_dereference(vcam_prnu_map);
    dsnu = rcu_dereference(vcam_dsnu_map);

    for (y = 0; y < dh; y++) {
        u8 *row = dy + (size_t)y * dst_stride;
        u32 rseed = vcam_hash(frame_id * 1315423911U ^ y);
        int band = band50 ? (((int)((y + frame_id * 3) & 31) - 16) >> 3) : 0;

        for (x = 0; x < dw; x++) {
            u32 lx = x, ly = y, fx, fy;
            int val, noise;

            if (cflags & VCAM_CF_ROT90) {
                lx = y; ly = dw - 1 - x;
            } else if (cflags & VCAM_CF_ROT180) {
                lx = dw - 1 - x; ly = dh - 1 - y;
            } else if (cflags & VCAM_CF_ROT270) {
                lx = dh - 1 - y; ly = x;
            }
            if (hflip)
                lx = eff_dw - 1 - lx;

            fx = ((u32)base_x << 8) + (u32)div_u64((u64)lx * (win_w << 8), eff_dw);
            fy = ((u32)base_y << 8) + (u32)div_u64((u64)ly * (win_h << 8), eff_dh);
            val = (int)vcam_bilerp(sy, sw, sh, sw, fx, fy);

            if (sharp && x > 0 && x + 1 < dw) {
                int d = val - (int)row[x - 1];
                if (d > 6 || d < -6)
                    val += d >> 3;
            }
            if (prnu && prnu->data && prnu->w > 0 && prnu->h > 0) {
                u32 px = (lx * prnu->w) / eff_dw;
                u32 py = (ly * prnu->h) / eff_dh;
                s8 g = prnu->data[(size_t)py * prnu->w + px];
                val += (val * (int)g) >> 10;
            }
            if (dsnu && dsnu->data && dsnu->w > 0 && dsnu->h > 0) {
                u32 px = (lx * dsnu->w) / eff_dw;
                u32 py = (ly * dsnu->h) / eff_dh;
                val += (int)dsnu->data[(size_t)py * dsnu->w + px] >> 2;
            }
            if (vig && zoom < 384) {
                int dx = (int)lx - (int)(eff_dw >> 1);
                int dy_c = (int)ly - (int)(eff_dh >> 1);
                int r2 = (dx * dx) / (int)(eff_dw + 1) + (dy_c * dy_c) / (int)(eff_dh + 1);
                val -= r2 >> 5;
            }

            rseed ^= rseed << 13; rseed ^= rseed >> 17; rseed ^= rseed << 5;
            noise = (int)(rseed & 3U) - 1;
            val += bright + ae_drift + band + noise;

            if (fade > 0 && fade <= 6)
                val = ((int)row[x] * fade + val * (6 - fade)) / 6;
            row[x] = vcam_clamp_y(val, bt709);
        }
    }

    for (y = 0; y < (dh >> 1); y++) {
        u8 *crow = duv + (size_t)y * dst_uv_stride;
        u8 *vrow = dv ? (dv + (size_t)y * (dst_uv_stride >> 1)) : NULL;

        for (x = 0; x < (dw >> 1); x++) {
            u32 lx = x << 1, ly = y << 1, sx, sy_c, idx;
            u8 u_val, v_val;

            if (cflags & VCAM_CF_ROT90) {
                lx = y << 1; ly = dw - 2 - (x << 1);
            } else if (cflags & VCAM_CF_ROT180) {
                lx = dw - 2 - (x << 1); ly = dh - 2 - (y << 1);
            } else if (cflags & VCAM_CF_ROT270) {
                lx = dh - 2 - (y << 1); ly = x << 1;
            }
            if (hflip)
                lx = eff_dw - 2 - lx;

            sx = (u32)base_x + (u32)div_u64((u64)lx * win_w, eff_dw);
            sy_c = (u32)base_y + (u32)div_u64((u64)ly * win_h, eff_dh);
            if (sx >= sw) sx = sw - 1;
            if (sy_c >= sh) sy_c = sh - 1;

            idx = (sy_c >> 1) * sw + (sx & ~1U);
            u_val = suv[idx];
            v_val = suv[idx + 1];

            if (nplanes == 3 && vrow) {
                crow[x] = is_yv12 ? v_val : u_val;
                vrow[x] = is_yv12 ? u_val : v_val;
            } else {
                crow[(x << 1)] = is_nv21 ? v_val : u_val;
                crow[(x << 1) + 1] = is_nv21 ? u_val : v_val;
            }
        }
    }
    rcu_read_unlock();
}

static bool vcam_is_excluded_queue(struct vb2_queue *q)
{
    const char *nm;

    if (!q || !q->dev)
        return false;
    nm = dev_name(q->dev);
    if (!nm)
        return false;
    if (strstr(nm, "mfc") || strstr(nm, "jpeg") || strstr(nm, "orb"))
        return true;
    return false;
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb)
{
    struct vb2_queue *q;
    int slot_idx;
    struct vcam_slot *s;
    u32 dw = 0, dh = 0, stride = 0, pixfmt = 0;
    u8 fade = 0;
    bool is_nv21, is_yv12;
    u32 img_planes, p;
    u8 *vaddr[3] = { NULL, NULL, NULL };
    void *vmap_ptr[3] = { NULL, NULL, NULL };
    struct dma_buf *dbuf[3] = { NULL, NULL, NULL };
    size_t plen[3] = { 0, 0, 0 };
    u64 t0;

    if (!vb || !vb->vb2_queue)
        return;
    q = vb->vb2_queue;
    if (!V4L2_TYPE_IS_CAPTURE(q->type) || vb->state == VB2_BUF_STATE_ERROR)
        return;
    if (!atomic_read(&vcam_active) || atomic_read(&vcam_paused))
        return;
    if (vcam_is_excluded_queue(q))
        return;

    slot_idx = atomic_read(&vcam_active_slot);
    if (slot_idx < 0 || slot_idx >= VCAM_SLOTS)
        return;
    s = &vcam_slots[slot_idx];
    atomic_inc(&s->readers);
    smp_mb__after_atomic();
    if (!s->nv12 || !s->w || !s->h) {
        atomic_dec(&s->readers);
        return;
    }

    if (!vcam_lookup_stream(q, &dw, &dh, &stride, &pixfmt, &fade)) {
        if (!vcam_infer_dim(vb, &dw, &dh, &stride)) {
            atomic64_inc(&vcam_dq_skips);
            vcam_bump_stream_stat(q, false);
            vcam_ring_log("skip q=%p pl=%u sz0=%u",
                          q, vb->num_planes, vb->planes[0].bytesused);
            atomic_dec(&s->readers);
            return;
        }
        fade = (u8)atomic_read(&vcam_fade);
        if (fade > 0)
            atomic_dec(&vcam_fade);
    }

    dw &= ~1U;
    dh &= ~1U;
    if (dw < VCAM_MIN_DIM || dh < VCAM_MIN_DIM) {
        atomic_dec(&s->readers);
        return;
    }
    if (stride < dw)
        stride = dw;

    img_planes = vb->num_planes;
    if (img_planes > 3)
        img_planes = 3;
    if (img_planes == 3) {
        size_t p2sz = vb->planes[2].bytesused ?
                      vb->planes[2].bytesused : vb->planes[2].length;
        if (p2sz < ((size_t)dw * dh) / 8)
            img_planes = 2;
    }

    is_nv21 = !!(READ_ONCE(vcam_cflags) & VCAM_CF_NV21) ||
              !!(s->flags & VCAM_F_NV21) ||
              pixfmt == V4L2_PIX_FMT_NV21 ||
              pixfmt == V4L2_PIX_FMT_NV21M;
    is_yv12 = (pixfmt == V4L2_PIX_FMT_YVU420 ||
               pixfmt == V4L2_PIX_FMT_YVU420M);

    for (p = 0; p < img_planes; p++) {
        size_t off = vb->planes[p].data_offset;
        plen[p] = vb->planes[p].length;
        if (off >= plen[p])
            goto out_unmap;
        plen[p] -= off;

        vaddr[p] = vb2_plane_vaddr(vb, p);
        if (!vaddr[p] && vb->planes[p].dbuf) {
            if (in_atomic() || irqs_disabled())
                goto out_unmap;
            dbuf[p] = vb->planes[p].dbuf;
            dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
            vmap_ptr[p] = dma_buf_vmap(dbuf[p]);
            if (!IS_ERR_OR_NULL(vmap_ptr[p])) {
                vaddr[p] = (u8 *)vmap_ptr[p];
            } else {
                vmap_ptr[p] = NULL;
                dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
                dbuf[p] = NULL;
                goto out_unmap;
            }
        }
        if (!vaddr[p])
            goto out_unmap;
        vaddr[p] += off;
    }

    if (img_planes == 1) {
        if (plen[0] < (size_t)stride * dh * 3 / 2)
            goto out_unmap;
    } else if (img_planes == 2) {
        if (plen[0] < (size_t)stride * dh ||
            plen[1] < (size_t)stride * (dh >> 1))
            goto out_unmap;
    } else {
        if (plen[0] < (size_t)stride * dh ||
            plen[1] < (size_t)(stride >> 1) * (dh >> 1) ||
            plen[2] < (size_t)(stride >> 1) * (dh >> 1))
            goto out_unmap;
    }

    t0 = ktime_get_ns();
    if (img_planes == 1)
        vcam_render_nv(s, vaddr[0], vaddr[0] + (size_t)stride * dh, NULL,
                       dw, dh, stride, stride, 1, s->gen, fade, is_nv21, false);
    else if (img_planes == 2)
        vcam_render_nv(s, vaddr[0], vaddr[1], NULL,
                       dw, dh, stride, stride, 2, s->gen, fade, is_nv21, false);
    else
        vcam_render_nv(s, vaddr[0], vaddr[1], vaddr[2],
                       dw, dh, stride, stride, 3, s->gen, fade, is_nv21, is_yv12);
    WRITE_ONCE(vcam_render_us, (ktime_get_ns() - t0) >> 10);

    atomic64_inc(&vcam_dq_hits);
    vcam_bump_stream_stat(q, true);
    if (READ_ONCE(vcam_dbg))
        vcam_ring_log("hit q=%p %ux%u fmt=0x%x", q, dw, dh, pixfmt);

out_unmap:
    for (p = 0; p < img_planes; p++) {
        if (vmap_ptr[p] && dbuf[p])
            dma_buf_vunmap(dbuf[p], vmap_ptr[p]);
        if (dbuf[p])
            dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
    }
    atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static int vcam_open(struct inode *ino, struct file *f)
{
    if (!uid_eq(current_euid(), GLOBAL_ROOT_UID))
        return -ENOENT;
    return 0;
}

static ssize_t vcam_read(struct file *f, char __user *buf, size_t cnt, loff_t *ppos)
{
    char kbuf[1024];
    unsigned long flags;
    int len = 0, i, st_cnt = 0;
    struct vcam_cal_map *prnu, *dsnu;

    if (*ppos > 0)
        return 0;

    rcu_read_lock();
    prnu = rcu_dereference(vcam_prnu_map);
    dsnu = rcu_dereference(vcam_dsnu_map);
    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (vcam_streams[i].q && vcam_streams[i].active)
            st_cnt++;
    }
    len += scnprintf(kbuf + len, sizeof(kbuf) - len,
                     "abi=%u active=%d paused=%d streams=%d hits=%lld skips=%lld fps=%u us=%llu prnu=%d dsnu=%d zoom=%u cflags=0x%x last=%ux%u\n",
                     VCAM_ABI_VER, atomic_read(&vcam_active),
                     atomic_read(&vcam_paused), st_cnt,
                     (long long)atomic64_read(&vcam_dq_hits),
                     (long long)atomic64_read(&vcam_dq_skips),
                     READ_ONCE(vcam_fps_val), READ_ONCE(vcam_render_us),
                     prnu ? 1 : 0, dsnu ? 1 : 0,
                     READ_ONCE(vcam_zoom_cur), READ_ONCE(vcam_cflags),
                     READ_ONCE(vcam_last_w), READ_ONCE(vcam_last_h));
    for (i = 0; i < VCAM_MAX_STREAMS && len < (int)sizeof(kbuf) - 96; i++) {
        if (vcam_streams[i].q) {
            len += scnprintf(kbuf + len, sizeof(kbuf) - len,
                             "s[%d]: %ux%u st=%u fmt=0x%x act=%u hits=%u skips=%u\n",
                             i, vcam_streams[i].w, vcam_streams[i].h,
                             vcam_streams[i].stride, vcam_streams[i].pixfmt,
                             vcam_streams[i].active, vcam_streams[i].hits,
                             vcam_streams[i].skips);
        }
    }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
    rcu_read_unlock();

    if (cnt < (size_t)len)
        len = (int)cnt;
    if (copy_to_user(buf, kbuf, len))
        return -EFAULT;
    *ppos += len;
    return len;
}

static ssize_t vcam_write(struct file *f, const char __user *buf, size_t cnt, loff_t *ppos)
{
    u32 magic;

    if (cnt < sizeof(u32))
        return -EINVAL;
    if (copy_from_user(&magic, buf, sizeof(u32)))
        return -EFAULT;

    if (magic == VCAM_CTRL_MAGIC) {
        struct vcam_ctrl_pkt c;

        if (cnt < sizeof(c))
            return -EINVAL;
        if (copy_from_user(&c, buf, sizeof(c)))
            return -EFAULT;

        if (c.cmd == VCAM_CMD_KILL) {
            int i;

            atomic_set(&vcam_active, 0);
            atomic_set(&vcam_paused, 0);
            atomic_set(&vcam_active_slot, -1);
            mutex_lock(&vcam_wr_mtx);
            for (i = 0; i < VCAM_SLOTS; i++) {
                if (vcam_slots[i].nv12 && !atomic_read(&vcam_slots[i].readers))
                    memzero_explicit(vcam_slots[i].nv12, vcam_slots[i].cap);
            }
            mutex_unlock(&vcam_wr_mtx);
            schedule_delayed_work(&vcam_reclaim_wk, msecs_to_jiffies(2000));
        } else if (c.cmd == VCAM_CMD_PAUSE) {
            atomic_set(&vcam_paused, c.reserved ? 1 : 0);
        } else if (c.cmd == VCAM_CMD_DEBUG) {
            WRITE_ONCE(vcam_dbg, c.reserved);
        } else if (c.cmd == VCAM_CMD_CTRL) {
            if (c.zoom_q8 >= 192 && c.zoom_q8 <= 1024) {
                WRITE_ONCE(vcam_zoom_tgt, c.zoom_q8);
                WRITE_ONCE(vcam_zoom_cur, c.zoom_q8);
            }
            WRITE_ONCE(vcam_pan_x, clamp_t(s32, c.pan_x_q8, -256, 256));
            WRITE_ONCE(vcam_pan_y, clamp_t(s32, c.pan_y_q8, -256, 256));
            WRITE_ONCE(vcam_bright, clamp_t(s32, c.bright, -64, 64));
            WRITE_ONCE(vcam_cflags, c.cflags);
        }
        return (ssize_t)cnt;
    }

    if (magic == VCAM_PRNU_MAGIC || magic == VCAM_DSNU_MAGIC) {
        struct vcam_cal_hdr ch;
        size_t sz;
        struct vcam_cal_map *nm, *old;

        if (cnt < sizeof(ch))
            return -EINVAL;
        if (copy_from_user(&ch, buf, sizeof(ch)))
            return -EFAULT;
        if (!ch.w || !ch.h || ch.w > 4608 || ch.h > 4608)
            return -EINVAL;
        sz = (size_t)ch.w * ch.h;
        if (cnt < sizeof(ch) + sz)
            return -EINVAL;

        nm = kzalloc(sizeof(*nm), GFP_KERNEL);
        if (!nm)
            return -ENOMEM;
        nm->data = vmalloc(sz);
        if (!nm->data) {
            kfree(nm);
            return -ENOMEM;
        }
        if (copy_from_user(nm->data, buf + sizeof(ch), sz)) {
            vfree(nm->data);
            kfree(nm);
            return -EFAULT;
        }
        nm->w = ch.w; nm->h = ch.h;
        nm->scale_q = ch.scale_q; nm->extra = ch.extra;

        mutex_lock(&vcam_wr_mtx);
        if (magic == VCAM_PRNU_MAGIC) {
            old = rcu_dereference_protected(vcam_prnu_map, lockdep_is_held(&vcam_wr_mtx));
            rcu_assign_pointer(vcam_prnu_map, nm);
        } else {
            old = rcu_dereference_protected(vcam_dsnu_map, lockdep_is_held(&vcam_wr_mtx));
            rcu_assign_pointer(vcam_dsnu_map, nm);
        }
        mutex_unlock(&vcam_wr_mtx);
        if (old)
            call_rcu(&old->rcu, vcam_cal_free_rcu);
        return (ssize_t)cnt;
    }

    if (magic == VCAM_FRAME_MAGIC) {
        struct vcam_frame_hdr h;
        size_t pay;
        int cur, nxt, i;
        struct vcam_slot *s;
        u64 now;

        if (cnt < sizeof(h))
            return -EINVAL;
        if (copy_from_user(&h, buf, sizeof(h)))
            return -EFAULT;
        if (h.width < VCAM_MIN_DIM || h.height < VCAM_MIN_DIM ||
            h.width > VCAM_MAX_DIM || h.height > VCAM_MAX_DIM)
            return -EINVAL;
        pay = (size_t)h.width * h.height * 3 / 2;
        if (pay > VCAM_MAX_PAYLOAD || cnt < sizeof(h) + pay)
            return -EINVAL;

        mutex_lock(&vcam_wr_mtx);
        cur = atomic_read(&vcam_active_slot);
        nxt = (cur + 1) % VCAM_SLOTS;
        for (i = 0; i < VCAM_SLOTS; i++) {
            int cand = (nxt + i) % VCAM_SLOTS;
            if (cand != cur && !atomic_read(&vcam_slots[cand].readers)) {
                nxt = cand;
                break;
            }
        }
        s = &vcam_slots[nxt];
        if (s->cap < pay) {
            u8 *nb = vmalloc(pay);
            if (!nb) {
                mutex_unlock(&vcam_wr_mtx);
                return -ENOMEM;
            }
            vfree(s->nv12);
            s->nv12 = nb;
            s->cap = pay;
        }
        if (copy_from_user(s->nv12, buf + sizeof(h), pay)) {
            mutex_unlock(&vcam_wr_mtx);
            return -EFAULT;
        }
        s->w = h.width; s->h = h.height;
        s->flags = h.flags; s->gen = h.stream_gen;
        smp_wmb();
        atomic_set(&vcam_active_slot, nxt);
        atomic_set(&vcam_active, 1);
        atomic_set(&vcam_paused, 0);
        mutex_unlock(&vcam_wr_mtx);

        WRITE_ONCE(vcam_last_w, h.width);
        WRITE_ONCE(vcam_last_h, h.height);
        WRITE_ONCE(vcam_last_gen, h.stream_gen);
        now = ktime_get_ns();
        WRITE_ONCE(vcam_last_ts, now);
        if (!vcam_fps_t0)
            vcam_fps_t0 = now;
        vcam_fps_cnt++;
        if (now - vcam_fps_t0 >= 1000000000ULL) {
            WRITE_ONCE(vcam_fps_val, vcam_fps_cnt);
            vcam_fps_cnt = 0;
            vcam_fps_t0 = now;
        }
        return (ssize_t)cnt;
    }

    return -EINVAL;
}

static int vcam_release(struct inode *ino, struct file *f)
{
    if (!atomic_read(&vcam_active))
        schedule_delayed_work(&vcam_reclaim_wk, msecs_to_jiffies(60000));
    return 0;
}

static const struct file_operations vcam_fops = {
    .owner = THIS_MODULE,
    .open = vcam_open,
    .read = vcam_read,
    .write = vcam_write,
    .release = vcam_release,
    .llseek = noop_llseek,
};

static struct miscdevice vcam_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "vcam_inj",
    .fops = &vcam_fops,
    .mode = 0600,
};

static int __init vcam_inj_init(void)
{
    int ret = misc_register(&vcam_misc);
    if (!ret)
        atomic_set(&vcam_ready, 1);
    return ret;
}
late_initcall(vcam_inj_init);
