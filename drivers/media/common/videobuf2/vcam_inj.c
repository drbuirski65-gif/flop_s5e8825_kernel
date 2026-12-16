// SPDX-License-Identifier: GPL-2.0
/*
 * vcam_inj v5.5 - Exynos 1280 Universal All-Stream Virtual Camera Engine
 */
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/dma-resv.h>
#include <linux/jiffies.h>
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
#include <linux/poll.h>
#include <linux/wait.h>
#include <linux/sched.h>
#ifndef V4L2_PIX_FMT_NV12N
#define V4L2_PIX_FMT_NV12N v4l2_fourcc('N','N','1','2')
#endif
#ifndef V4L2_PIX_FMT_P010
#define V4L2_PIX_FMT_P010 v4l2_fourcc('P','0','1','0')
#endif
#ifndef V4L2_PIX_FMT_YUYV
#define V4L2_PIX_FMT_YUYV v4l2_fourcc('Y','U','Y','V')
#endif
#ifndef V4L2_PIX_FMT_UYVY
#define V4L2_PIX_FMT_UYVY v4l2_fourcc('U','Y','V','Y')
#endif
#ifndef V4L2_PIX_FMT_YVYU
#define V4L2_PIX_FMT_YVYU v4l2_fourcc('Y','V','Y','U')
#endif
#ifndef V4L2_PIX_FMT_VYUY
#define V4L2_PIX_FMT_VYUY v4l2_fourcc('V','Y','U','Y')
#endif
#ifndef V4L2_PIX_FMT_RGB24
#define V4L2_PIX_FMT_RGB24 v4l2_fourcc('R','G','B','3')
#endif
#ifndef V4L2_PIX_FMT_BGR24
#define V4L2_PIX_FMT_BGR24 v4l2_fourcc('B','G','R','3')
#endif
#ifndef V4L2_PIX_FMT_RGBA32
#define V4L2_PIX_FMT_RGBA32 v4l2_fourcc('A','B','2','4')
#endif
#ifndef V4L2_PIX_FMT_BGRA32
#define V4L2_PIX_FMT_BGRA32 v4l2_fourcc('R','A','2','4')
#endif
#ifndef V4L2_PIX_FMT_ABGR32
#define V4L2_PIX_FMT_ABGR32 v4l2_fourcc('A','R','2','4')
#endif
#ifndef V4L2_PIX_FMT_XBGR32
#define V4L2_PIX_FMT_XBGR32 v4l2_fourcc('X','R','2','4')
#endif
#ifndef V4L2_PIX_FMT_GREY
#define V4L2_PIX_FMT_GREY v4l2_fourcc('G','R','E','Y')
#endif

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
#define VCAM_CF_FIT (1U << 8)
#define VCAM_CF_AUTOROT (1U << 9)
#define VCAM_CF_VFLIP (1U << 10)
#define VCAM_CF_LIVENESS (1U << 11)
#define VCAM_CF_HOLD_LAST (1U << 12)
#define VCAM_CF_FORCE_8B (1U << 13)

#define VCAM_SLOTS 3
#define VCAM_MAX_STREAMS 64
#define VCAM_MAX_DIM 8192U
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

static DECLARE_WAIT_QUEUE_HEAD(vcam_waitq);
static atomic_t vcam_req_seq = ATOMIC_INIT(1);
static atomic64_t vcam_sk_off = ATOMIC64_INIT(0), vcam_sk_atomic = ATOMIC64_INIT(0);
static atomic64_t vcam_sk_vmap = ATOMIC64_INIT(0), vcam_sk_null = ATOMIC64_INIT(0), vcam_sk_len = ATOMIC64_INIT(0);
static atomic64_t vcam_sk_prot = ATOMIC64_INIT(0), vcam_sk_fence = ATOMIC64_INIT(0);

static bool vcam_is_protected_dbuf(struct dma_buf *db)
{
	const char *name;
	if (!db)
		return false;
	if (!db->ops || !db->ops->vmap)
		return true;
	name = db->exp_name;
	if (name && (strstr(name, "secure") || strstr(name, "prot") ||
		     strstr(name, "vstream") || strstr(name, "tee")))
		return true;
	return false;
}

static inline u8 vcam_clamp_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : (u8)v); }
static bool vcam_is_packed_or_rgb_fmt(u32 f) {
    return f==V4L2_PIX_FMT_YUYV||f==V4L2_PIX_FMT_UYVY||f==V4L2_PIX_FMT_YVYU||f==V4L2_PIX_FMT_VYUY||
           f==V4L2_PIX_FMT_RGB24||f==V4L2_PIX_FMT_BGR24||f==V4L2_PIX_FMT_RGBA32||f==V4L2_PIX_FMT_BGRA32||
           f==V4L2_PIX_FMT_ABGR32||f==V4L2_PIX_FMT_XBGR32||f==V4L2_PIX_FMT_GREY;
}
static u32 vcam_min_bpp(u32 f) {
    if (f==V4L2_PIX_FMT_RGBA32||f==V4L2_PIX_FMT_BGRA32||f==V4L2_PIX_FMT_ABGR32||f==V4L2_PIX_FMT_XBGR32) return 4;
    if (f==V4L2_PIX_FMT_RGB24||f==V4L2_PIX_FMT_BGR24) return 3;
    if (f==V4L2_PIX_FMT_P010||f==V4L2_PIX_FMT_YUYV||f==V4L2_PIX_FMT_UYVY||f==V4L2_PIX_FMT_YVYU||f==V4L2_PIX_FMT_VYUY) return 2;
    return 1;
}
static const char *vcam_ratio_str(u32 w, u32 h) {
    u32 r; if (!w || !h) return "NONE";
    r = (w * 100U) / h;
    if (r>=95&&r<=105) return "1:1"; if (r>=172&&r<=183) return "16:9";
    if (r>=52&&r<=60) return "9:16"; if (r>=128&&r<=138) return "4:3";
    if (r>=71&&r<=79) return "3:4";  if (r>=200||r<=50) return "FULL";
    return "CUST";
}
static bool vcam_is_non_yuv_fmt(u32 f)
{
    if (!f)
        return false;
    return f == 0x20493859 || /* Y8I  */
           f == 0x43434270 || /* pBCC */
           f == 0x30314742 || /* BG10 */
           f == 0x30314247 || /* GB10 */
           f == 0x30314752 || /* RG10 */
           f == 0x30314142 || /* BA10 */
           f == 0x4745504a || /* JPEG */
           f == 0x47504a4d || /* MJPG */
           (f & 0xff) == 'p'; /* packed Bayer */
}

static bool vcam_should_log_skip(void)
{
    static atomic_t burst = ATOMIC_INIT(8);
    static unsigned long last_jiff;
    unsigned long now = jiffies;

    if (atomic_read(&burst) > 0 && atomic_dec_return(&burst) >= 0) {
        WRITE_ONCE(last_jiff, now);
        return true;
    }
    if (time_after(now, READ_ONCE(last_jiff) + HZ)) {
        WRITE_ONCE(last_jiff, now);
        return true;
    }
    return false;
}

void vcam_inj_track_fmt(struct vb2_queue *q, u32 w, u32 h,
                        u32 stride, u32 pixfmt, u32 num_planes)
{
    unsigned long flags;
    int i, empty = -1, stale_raw = -1, oldest = 0;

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
        if (vcam_streams[i].q && !vcam_streams[i].active &&
            vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt) && stale_raw < 0)
            stale_raw = i;
        if (time_before(vcam_streams[i].last_jiffies,
                        vcam_streams[oldest].last_jiffies))
            oldest = i;
    }
    i = (empty >= 0) ? empty : (stale_raw >= 0 ? stale_raw : oldest);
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
    if (!vcam_is_non_yuv_fmt(pixfmt)) { atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq); }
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
    atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq);
}
EXPORT_SYMBOL_GPL(vcam_inj_queue_off);

void vcam_inj_queue_release(struct vb2_queue *q)
{
    unsigned long flags; int i;
    if (!q) return;
    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++)
        if (vcam_streams[i].q == q) { memset(&vcam_streams[i], 0, sizeof(vcam_streams[i])); break; }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
    atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq);
}
EXPORT_SYMBOL_GPL(vcam_inj_queue_release);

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


/* === vcam_inj v5.5.2 live runtime parameters (Termux /data/adb/vcam/vcam_tune) === */
static int vcam_strict = 1;
module_param(vcam_strict, int, 0644);
static int vcam_all_streams = 1;
module_param(vcam_all_streams, int, 0644);
static int vcam_swap_uv = 0;
module_param(vcam_swap_uv, int, 0644);
static int vcam_stride_align = 0;
module_param(vcam_stride_align, int, 0644);
static int vcam_uv_align = 0;
module_param(vcam_uv_align, int, 0644);
static int vcam_force_fmt = 0;
module_param(vcam_force_fmt, int, 0644);
static int vcam_allow_meta2p = 1;
module_param(vcam_allow_meta2p, int, 0644);
static int vcam_fence_ms = 15;
module_param(vcam_fence_ms, int, 0644);
static int vcam_debug = 1;
module_param(vcam_debug, int, 0644);

static bool vcam_infer_dim_orig(struct vb2_buffer *vb, u32 *ow, u32 *oh, u32 *ostride)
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

        if (vb->num_planes == 1 || (vb->num_planes == 2 && p1 < (size_t)w * h / 2)) {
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

static bool vcam_infer_dim(struct vb2_buffer *vb, u32 *ow, u32 *oh, u32 *ostride)
{
	bool ok = vcam_infer_dim_orig(vb, ow, oh, ostride);
	size_t p0 = (vb && vb->num_planes > 0) ? vb->planes[0].length : 0;
	size_t p1 = (vb && vb->num_planes > 1) ? vb->planes[1].length : 0;
	size_t p2 = (vb && vb->num_planes > 2) ? vb->planes[2].length : 0;

	if (!ok && vb) {
		if (vb->num_planes >= 2 &&
		    p0 >= 2073600 && p0 <= 2457600 &&
		    p1 >= 1036800 && p1 <= 1310720 &&
		    p2 < 65536) {
			*ow = 1920;
			*oh = 1080;
			*ostride = 1920;
			ok = true;
		} else if (vcam_allow_meta2p && vb->num_planes >= 1 &&
			   p0 >= 3110400 && p0 <= 3686400 &&
			   (vb->num_planes == 1 || p1 < 1036800)) {
			*ow = 1920;
			*oh = 1080;
			*ostride = 1920;
			ok = true;
		} else if (vcam_allow_meta2p && vb->num_planes >= 1 &&
			   p0 >= 345600 && p0 <= 491520 &&
			   (vb->num_planes == 1 || p1 < 115200)) {
			*ow = 640;
			*oh = 360;
			*ostride = 640;
			ok = true;
		}
	}

	if (ok && vcam_stride_align >= 16 && vcam_stride_align <= 512 &&
	    (vcam_stride_align & (vcam_stride_align - 1)) == 0 && *ow > 0)
		*ostride = ALIGN(*ow, (u32)vcam_stride_align);

	if (vcam_debug && vb)
		printk_ratelimited(KERN_INFO
			"vcam_inj v5.5.4: dim dev=%s ok=%d np=%u p0=%zu p1=%zu p2=%zu -> %ux%u st=%u\n",
			(vb->vb2_queue && vb->vb2_queue->dev) ? dev_name(vb->vb2_queue->dev) : "?",
			ok ? 1 : 0, vb->num_planes, p0, p1, p2,
			ok ? *ow : 0, ok ? *oh : 0, ok ? *ostride : 0);

	return ok;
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
    u32 dw, u32 dh, u32 dst_stride, u32 dst_uv_stride, u32 nplanes,
    u32 frame_id, u8 fade, bool is_nv21, bool is_yv12)
{
    u32 sw = s->w, sh = s->h, cflags = READ_ONCE(vcam_cflags);
    const u8 *sy = s->nv12, *suv = s->nv12 + (size_t)sw * sh;
    u32 rot = cflags & (VCAM_CF_ROT90 | VCAM_CF_ROT180 | VCAM_CF_ROT270);
    u32 zoom = READ_ONCE(vcam_zoom_cur), eff_dw = dw, eff_dh = dh;
    s32 pan_x = READ_ONCE(vcam_pan_x), pan_y = READ_ONCE(vcam_pan_y), bright = READ_ONCE(vcam_bright);
    bool hflip = !!(cflags & VCAM_CF_HFLIP), vflip = !!(cflags & VCAM_CF_VFLIP), fit = !!(cflags & VCAM_CF_FIT);
    bool vig = !!(cflags & VCAM_CF_VIGNETTE), band50 = !!(cflags & VCAM_CF_BAND50), sharp = !!(cflags & VCAM_CF_SHARP);
    bool liveness = !!(cflags & VCAM_CF_LIVENESS), bt709 = !!(s->flags & VCAM_F_BT709), src_nv21 = !!(s->flags & VCAM_F_NV21);
    bool fast_nn;
    u32 crop_w, crop_h, win_w, win_h, box_w, box_h, pad_x = 0, pad_y = 0, step_x, step_y, x, y;
    s32 base_x, base_y;
    struct vcam_cal_map *prnu, *dsnu;
    u32 prnu_sx = 0, prnu_sy = 0, dsnu_sx = 0, dsnu_sy = 0;
    int ae_drift;

    if ((s->flags & VCAM_F_STATIC) || vcam_strict) fade = 0;
    if (!rot && (cflags & VCAM_CF_AUTOROT) && ((sw > sh) != (dw > dh))) rot = VCAM_CF_ROT90;
    if (rot & (VCAM_CF_ROT90 | VCAM_CF_ROT270)) { eff_dw = dh; eff_dh = dw; }
    if (zoom < 128) zoom = 128;
    if (zoom > 1024) zoom = 1024;

    if (!rot && !hflip && !vflip && !fit && !vig && !band50 && !sharp && !bright && !fade && !liveness &&
        zoom == 256 && !pan_x && !pan_y && sw == dw && sh == dh && nplanes <= 2 && src_nv21 == is_nv21) {
        rcu_read_lock(); prnu = rcu_dereference(vcam_prnu_map); dsnu = rcu_dereference(vcam_dsnu_map); rcu_read_unlock();
        if (!prnu && !dsnu) {
            for (y = 0; y < dh; y++) memcpy(dy + (size_t)y * dst_stride, sy + (size_t)y * sw, dw);
            for (y = 0; y < (dh >> 1); y++) memcpy(duv + (size_t)y * dst_uv_stride, suv + (size_t)y * sw, dw);
            return;
        }
    }

    box_w = eff_dw; box_h = eff_dh;
    if (fit) {
        if ((u64)sw * eff_dh > (u64)eff_dw * sh) { box_h = (u32)div_u64((u64)eff_dw * sh, sw); }
        else { box_w = (u32)div_u64((u64)eff_dh * sw, sh); }
        if (zoom < 256) { box_w = (box_w * zoom) >> 8; box_h = (box_h * zoom) >> 8; }
        box_w = clamp_t(u32, box_w & ~1U, 16, eff_dw); box_h = clamp_t(u32, box_h & ~1U, 16, eff_dh);
        pad_x = ((eff_dw - box_w) >> 1) & ~1U; pad_y = ((eff_dh - box_h) >> 1) & ~1U;
        win_w = (zoom > 256) ? clamp_t(u32, (sw * 256U) / zoom, 16, sw) : sw;
        win_h = (zoom > 256) ? clamp_t(u32, (sh * 256U) / zoom, 16, sh) : sh;
        base_x = clamp_t(s32, (s32)(sw - win_w) / 2 + (pan_x * (s32)win_w) / 512, 0, (s32)(sw - win_w));
        base_y = clamp_t(s32, (s32)(sh - win_h) / 2 + (pan_y * (s32)win_h) / 512, 0, (s32)(sh - win_h));
    } else {
        u32 want_w, want_h;
        if ((u64)sw * eff_dh > (u64)eff_dw * sh) { crop_h = sh; crop_w = (u32)div_u64((u64)sh * eff_dw, eff_dh); }
        else if ((u64)sw * eff_dh < (u64)eff_dw * sh) { crop_w = sw; crop_h = (u32)div_u64((u64)sw * eff_dh, eff_dw); }
        else { crop_w = sw; crop_h = sh; }
        if (crop_w < 16) crop_w = 16; if (crop_h < 16) crop_h = 16;
        want_w = max_t(u32, (crop_w * 256U) / zoom, 16);
        want_h = max_t(u32, (crop_h * 256U) / zoom, 16);
        win_w = clamp_t(u32, want_w, 16, sw);
        win_h = clamp_t(u32, want_h, 16, sh);
        if (want_w > sw) box_w = (u32)div_u64((u64)eff_dw * win_w, want_w);
        if (want_h > sh) box_h = (u32)div_u64((u64)eff_dh * win_h, want_h);
        box_w = clamp_t(u32, box_w & ~1U, 16, eff_dw);
        box_h = clamp_t(u32, box_h & ~1U, 16, eff_dh);
        pad_x = (u32)clamp_t(s32, (s32)(eff_dw - box_w) / 2 + (pan_x * (s32)(eff_dw - box_w)) / 512, 0, (s32)(eff_dw - box_w)) & ~1U;
        pad_y = (u32)clamp_t(s32, (s32)(eff_dh - box_h) / 2 + (pan_y * (s32)(eff_dh - box_h)) / 512, 0, (s32)(eff_dh - box_h)) & ~1U;
        base_x = clamp_t(s32, (s32)(sw - win_w) / 2 + (pan_x * (s32)win_w) / 512, 0, (s32)(sw - win_w));
        base_y = clamp_t(s32, (s32)(sh - win_h) / 2 + (pan_y * (s32)win_h) / 512, 0, (s32)(sh - win_h));
    }

    step_x = (u32)div_u64((u64)win_w << 16, box_w); step_y = (u32)div_u64((u64)win_h << 16, box_h);
    fast_nn = ((u64)dw * dh > 2073600ULL) || (READ_ONCE(vcam_render_us) > 25000ULL);
    ae_drift = ((int)((frame_id % 180U)) - 90); if (ae_drift < 0) ae_drift = -ae_drift;
    ae_drift = liveness ? ((ae_drift - 45) / 22) : 0;

    rcu_read_lock();
    prnu = rcu_dereference(vcam_prnu_map); dsnu = rcu_dereference(vcam_dsnu_map);
    if (prnu && prnu->data && prnu->w && prnu->h) { prnu_sx = (u32)div_u64((u64)prnu->w << 16, eff_dw); prnu_sy = (u32)div_u64((u64)prnu->h << 16, eff_dh); }
    if (dsnu && dsnu->data && dsnu->w && dsnu->h) { dsnu_sx = (u32)div_u64((u64)dsnu->w << 16, eff_dw); dsnu_sy = (u32)div_u64((u64)dsnu->h << 16, eff_dh); }

    for (y = 0; y < dh; y++) {
        u8 *row = dy + (size_t)y * dst_stride;
        u32 rseed = vcam_hash(frame_id * 1315423911U ^ y);
        int band = band50 ? (((int)((y + frame_id * 3) & 31) - 16) >> 3) : 0;
        if ((y & 63U) == 63U && !in_atomic() && !irqs_disabled()) { rcu_read_unlock(); cond_resched(); rcu_read_lock(); prnu = rcu_dereference(vcam_prnu_map); dsnu = rcu_dereference(vcam_dsnu_map); }
        for (x = 0; x < dw; x++) {
            u32 lx = x, ly = y, bx, by, fx16, fy16, sx0, sy0; int val, noise = 0;
            if (rot & VCAM_CF_ROT90) { lx = y; ly = dw - 1 - x; }
            else if (rot & VCAM_CF_ROT180) { lx = dw - 1 - x; ly = dh - 1 - y; }
            else if (rot & VCAM_CF_ROT270) { lx = dh - 1 - y; ly = x; }
            if (hflip) lx = eff_dw - 1 - lx;
            if (vflip) ly = eff_dh - 1 - ly;
            if (fit && (lx < pad_x || lx >= pad_x + box_w || ly < pad_y || ly >= pad_y + box_h)) { row[x] = 16; continue; }
            bx = (lx < pad_x) ? 0 : ((lx >= pad_x + box_w) ? (box_w - 1) : (lx - pad_x));
            by = (ly < pad_y) ? 0 : ((ly >= pad_y + box_h) ? (box_h - 1) : (ly - pad_y));
            fx16 = ((u32)base_x << 16) + (u32)((u64)bx * step_x);
            fy16 = ((u32)base_y << 16) + (u32)((u64)by * step_y);
            if (fast_nn) { sx0 = min(fx16 >> 16, sw - 1); sy0 = min(fy16 >> 16, sh - 1); val = (int)sy[(size_t)sy0 * sw + sx0]; }
            else { val = (int)vcam_bilerp(sy, sw, sh, sw, fx16 >> 8, fy16 >> 8); }
            if (sharp && x > 0 && x + 1 < dw) { int d = val - (int)row[x - 1]; if (d > 6 || d < -6) val += d >> 3; }
            if (prnu && prnu->data && prnu_sx) { u32 px = (u32)(((u64)lx * prnu_sx) >> 16), py = (u32)(((u64)ly * prnu_sy) >> 16); if (px < prnu->w && py < prnu->h) val += (val * (int)prnu->data[(size_t)py * prnu->w + px]) >> 10; }
            if (dsnu && dsnu->data && dsnu_sx) { u32 px = (u32)(((u64)lx * dsnu_sx) >> 16), py = (u32)(((u64)ly * dsnu_sy) >> 16); if (px < dsnu->w && py < dsnu->h) val += (int)dsnu->data[(size_t)py * dsnu->w + px] >> 2; }
            if (vig && zoom < 384) { int dx = (int)lx - (int)(eff_dw >> 1), dy_c = (int)ly - (int)(eff_dh >> 1); val -= ((dx * dx) / (int)(eff_dw + 1) + (dy_c * dy_c) / (int)(eff_dh + 1)) >> 5; }
            if (liveness) { rseed ^= rseed << 13; rseed ^= rseed >> 17; rseed ^= rseed << 5; noise = (int)(rseed & 3U) - 1; }
            val += bright + ae_drift + band + noise;
            if (fade > 0 && fade <= 6) val = ((int)row[x] * fade + val * (6 - fade)) / 6;
            row[x] = vcam_clamp_y(val, bt709);
        }
    }
    for (y = 0; y < (dh >> 1); y++) {
        u8 *crow = duv + (size_t)y * dst_uv_stride, *vrow = dv ? (dv + (size_t)y * dst_uv_stride) : NULL;
        if ((y & 63U) == 63U && !in_atomic() && !irqs_disabled()) { rcu_read_unlock(); cond_resched(); rcu_read_lock(); }
        for (x = 0; x < (dw >> 1); x++) {
            u32 lx = x << 1, ly = y << 1, bx, by, sx, sy_c, idx; u8 u_v, v_v;
            if (rot & VCAM_CF_ROT90) { lx = y << 1; ly = dw - 2 - (x << 1); }
            else if (rot & VCAM_CF_ROT180) { lx = dw - 2 - (x << 1); ly = dh - 2 - (y << 1); }
            else if (rot & VCAM_CF_ROT270) { lx = dh - 2 - (y << 1); ly = x << 1; }
            if (hflip) lx = eff_dw - 2 - lx;
            if (vflip) ly = eff_dh - 2 - ly;
            if (fit && (lx < pad_x || lx >= pad_x + box_w || ly < pad_y || ly >= pad_y + box_h)) { u_v = 128; v_v = 128; }
            else {
                bx = (lx < pad_x) ? 0 : ((lx >= pad_x + box_w) ? (box_w - 1) : (lx - pad_x));
                by = (ly < pad_y) ? 0 : ((ly >= pad_y + box_h) ? (box_h - 1) : (ly - pad_y));
                sx = min((u32)base_x + (u32)(((u64)bx * step_x) >> 16), sw - 1);
                sy_c = min((u32)base_y + (u32)(((u64)by * step_y) >> 16), sh - 1);
                idx = (sy_c >> 1) * sw + (sx & ~1U);
                u_v = src_nv21 ? suv[idx + 1] : suv[idx]; v_v = src_nv21 ? suv[idx] : suv[idx + 1];
            }
            if (nplanes == 3 && vrow) { crow[x] = is_yv12 ? v_v : u_v; vrow[x] = is_yv12 ? u_v : v_v; }
            else { crow[x << 1] = is_nv21 ? v_v : u_v; crow[(x << 1) + 1] = is_nv21 ? u_v : v_v; }
        }
    }
    rcu_read_unlock();
}

static void vcam_render_extra(const struct vcam_slot *s, u8 *p0, u8 *p1, u32 dw, u32 dh, u32 stride, u32 pixfmt)
{
    u32 sw = s->w, sh = s->h, cflags = READ_ONCE(vcam_cflags);
    const u8 *sy = s->nv12, *suv = s->nv12 + (size_t)sw * sh;
    u32 rot = cflags & (VCAM_CF_ROT90 | VCAM_CF_ROT180 | VCAM_CF_ROT270);
    bool hflip = !!(cflags & VCAM_CF_HFLIP), vflip = !!(cflags & VCAM_CF_VFLIP), src_nv21 = !!(s->flags & VCAM_F_NV21);
    u32 eff_dw = dw, eff_dh = dh, crop_w, crop_h, base_x, base_y, step_x, step_y, x, y;
    if (stride < dw * vcam_min_bpp(pixfmt)) return;
    if (!rot && (cflags & VCAM_CF_AUTOROT) && ((sw > sh) != (dw > dh))) rot = VCAM_CF_ROT90;
    if (rot & (VCAM_CF_ROT90 | VCAM_CF_ROT270)) { eff_dw = dh; eff_dh = dw; }
    if ((u64)sw * eff_dh > (u64)eff_dw * sh) { crop_h = sh; crop_w = max_t(u32, (u32)div_u64((u64)sh * eff_dw, eff_dh), 16); }
    else { crop_w = sw; crop_h = max_t(u32, (u32)div_u64((u64)sw * eff_dh, eff_dw), 16); }
    base_x = (sw - crop_w) >> 1; base_y = (sh - crop_h) >> 1;
    step_x = (u32)div_u64((u64)crop_w << 16, eff_dw); step_y = (u32)div_u64((u64)crop_h << 16, eff_dh);
    if (pixfmt == V4L2_PIX_FMT_P010) {
        for (y = 0; y < dh; y++) {
            u16 *yr = (u16 *)(p0 + (size_t)y * stride);
            if ((y & 63U) == 63U && !in_atomic() && !irqs_disabled()) cond_resched();
            for (x = 0; x < dw; x++) {
                u32 lx = x, ly = y, sx, sy0;
                if (rot & VCAM_CF_ROT90) { lx = y; ly = dw - 1 - x; } else if (rot & VCAM_CF_ROT180) { lx = dw - 1 - x; ly = dh - 1 - y; } else if (rot & VCAM_CF_ROT270) { lx = dh - 1 - y; ly = x; }
                if (hflip) lx = eff_dw - 1 - lx; if (vflip) ly = eff_dh - 1 - ly;
                sx = min(base_x + (u32)(((u64)lx * step_x) >> 16), sw - 1); sy0 = min(base_y + (u32)(((u64)ly * step_y) >> 16), sh - 1);
                yr[x] = (u16)sy[(size_t)sy0 * sw + sx] << 8;
            }
        }
        if (p1) for (y = 0; y < (dh >> 1); y++) {
            u16 *ur = (u16 *)(p1 + (size_t)y * stride);
            for (x = 0; x < (dw >> 1); x++) {
                u32 lx = x << 1, ly = y << 1, sx, sy0, idx; u8 uv, vv;
                if (rot & VCAM_CF_ROT90) { lx = y << 1; ly = dw - 2 - (x << 1); } else if (rot & VCAM_CF_ROT180) { lx = dw - 2 - (x << 1); ly = dh - 2 - (y << 1); } else if (rot & VCAM_CF_ROT270) { lx = dh - 2 - (y << 1); ly = x << 1; }
                if (hflip) lx = eff_dw - 2 - lx; if (vflip) ly = eff_dh - 2 - ly;
                sx = min(base_x + (u32)(((u64)lx * step_x) >> 16), sw - 1); sy0 = min(base_y + (u32)(((u64)ly * step_y) >> 16), sh - 1);
                idx = (sy0 >> 1) * sw + (sx & ~1U); uv = src_nv21 ? suv[idx + 1] : suv[idx]; vv = src_nv21 ? suv[idx] : suv[idx + 1];
                ur[x << 1] = (u16)uv << 8; ur[(x << 1) + 1] = (u16)vv << 8;
            }
        }
        return;
    }
    for (y = 0; y < dh; y++) {
        u8 *row = p0 + (size_t)y * stride;
        if ((y & 63U) == 63U && !in_atomic() && !irqs_disabled()) cond_resched();
        for (x = 0; x < dw; x++) {
            u32 lx = x, ly = y, sx, sy0, idx; u8 yv, uv, vv;
            if (rot & VCAM_CF_ROT90) { lx = y; ly = dw - 1 - x; } else if (rot & VCAM_CF_ROT180) { lx = dw - 1 - x; ly = dh - 1 - y; } else if (rot & VCAM_CF_ROT270) { lx = dh - 1 - y; ly = x; }
            if (hflip) lx = eff_dw - 1 - lx; if (vflip) ly = eff_dh - 1 - ly;
            sx = min(base_x + (u32)(((u64)lx * step_x) >> 16), sw - 1); sy0 = min(base_y + (u32)(((u64)ly * step_y) >> 16), sh - 1);
            yv = sy[(size_t)sy0 * sw + sx];
            if (pixfmt == V4L2_PIX_FMT_GREY) { row[x] = yv; continue; }
            idx = (sy0 >> 1) * sw + (sx & ~1U); uv = src_nv21 ? suv[idx + 1] : suv[idx]; vv = src_nv21 ? suv[idx] : suv[idx + 1];
            if (pixfmt==V4L2_PIX_FMT_YUYV||pixfmt==V4L2_PIX_FMT_UYVY||pixfmt==V4L2_PIX_FMT_YVYU||pixfmt==V4L2_PIX_FMT_VYUY) {
                u8 ch = (x & 1U) ? ((pixfmt==V4L2_PIX_FMT_YVYU||pixfmt==V4L2_PIX_FMT_VYUY)?uv:vv) : ((pixfmt==V4L2_PIX_FMT_YVYU||pixfmt==V4L2_PIX_FMT_VYUY)?vv:uv);
                if (pixfmt==V4L2_PIX_FMT_YUYV||pixfmt==V4L2_PIX_FMT_YVYU) { row[x<<1]=yv; row[(x<<1)+1]=ch; } else { row[x<<1]=ch; row[(x<<1)+1]=yv; }
            } else {
                int c0=(int)yv-16, d=(int)uv-128, e=(int)vv-128;
                u8 r=vcam_clamp_u8((298*c0+409*e+128)>>8), g=vcam_clamp_u8((298*c0-100*d-208*e+128)>>8), b=vcam_clamp_u8((298*c0+516*d+128)>>8);
                if (pixfmt==V4L2_PIX_FMT_RGB24) { row[x*3]=r; row[x*3+1]=g; row[x*3+2]=b; }
                else if (pixfmt==V4L2_PIX_FMT_BGR24) { row[x*3]=b; row[x*3+1]=g; row[x*3+2]=r; }
                else if (pixfmt==V4L2_PIX_FMT_RGBA32) { row[x*4]=r; row[x*4+1]=g; row[x*4+2]=b; row[x*4+3]=255; }
                else { row[x*4]=b; row[x*4+1]=g; row[x*4+2]=r; row[x*4+3]=255; }
            }
        }
    }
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


static __maybe_unused void vcam_fill_black_vb(struct vb2_buffer *vb, u32 w, u32 h)
{
	unsigned int p, np;
	size_t y_req, uv_req, p0, p1;
	bool single_or_meta;

	if (!vb || !w || !h || vb->num_planes == 0)
		return;
	np = vb->num_planes;
	if (np == 3 && vb->planes[2].length < 65536)
		np = 2;
	y_req = (size_t)w * (size_t)h;
	uv_req = y_req / 2;
	p0 = vb->planes[0].length;
	p1 = (np > 1) ? vb->planes[1].length : 0;
	single_or_meta = (np == 1) || (vcam_allow_meta2p && np == 2 && p1 < uv_req);

	for (p = 0; p < (single_or_meta ? 1U : min(np, 2U)); p++) {
		struct dma_buf *db = vb->planes[p].dbuf;
		size_t plen = vb->planes[p].length;
		size_t off = vb->planes[p].data_offset;
		size_t avail;
		void *v = NULL;
		u8 *base;

		if (IS_ERR_OR_NULL(db) || off >= plen)
			continue;
		if (db->exp_name && (strstr(db->exp_name, "secure") ||
		    strstr(db->exp_name, "tz") || strstr(db->exp_name, "prot")))
			continue;
		avail = plen - off;
		get_dma_buf(db);
		if (dma_buf_begin_cpu_access(db, DMA_BIDIRECTIONAL) != 0) {
			dma_buf_put(db);
			continue;
		}
		v = dma_buf_vmap(db);
		if (v) {
			base = (u8 *)v + off;
			if (single_or_meta) {
				size_t y_sz = min(avail, y_req);
				memset(base, 0x10, y_sz);
				if (avail > y_sz)
					memset(base + y_sz, 0x80, min(avail - y_sz, uv_req));
			} else if (p == 0) {
				memset(base, 0x10, min(avail, y_req));
			} else {
				memset(base, 0x80, min(avail, uv_req));
			}
			dma_buf_vunmap(db, v);
		}
		dma_buf_end_cpu_access(db, DMA_BIDIRECTIONAL);
		dma_buf_put(db);
	}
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
    if (slot_idx < 0 || slot_idx >= VCAM_SLOTS) {
        if (vcam_strict && !in_atomic() && !irqs_disabled()) {
            u32 bw = 0, bh = 0, bst = 0, bfmt = 0; u8 bf = 0;
            if (vcam_lookup_stream(q, &bw, &bh, &bst, &bfmt, &bf) || vcam_infer_dim(vb, &bw, &bh, &bst))
                vcam_fill_black_vb(vb, bw, bh);
        }
        return;
    }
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

    if (vcam_is_non_yuv_fmt(pixfmt)) {
        atomic_dec(&s->readers);
        return;
    }

    img_planes = vb->num_planes;
	if (img_planes == 3 && vb->planes[2].length < 65536)
		img_planes = 2;
    if (img_planes > 3)
        img_planes = 3;
    if (img_planes == 3) {
        size_t p2sz = vb->planes[2].bytesused ?
                      vb->planes[2].bytesused : vb->planes[2].length;
        if (pixfmt == V4L2_PIX_FMT_NV12M || pixfmt == V4L2_PIX_FMT_NV21M ||
            p2sz < ((size_t)dw * dh) / 4)
            img_planes = 2;
    }
    if (img_planes == 2) {
        size_t p0sz = vb->planes[0].length > vb->planes[0].data_offset ?
                      vb->planes[0].length - vb->planes[0].data_offset : 0;
        size_t p1sz = vb->planes[1].bytesused ?
                      vb->planes[1].bytesused : vb->planes[1].length;
        if (pixfmt == V4L2_PIX_FMT_NV12 || pixfmt == V4L2_PIX_FMT_NV21 ||
            (p1sz < (size_t)stride * (dh >> 1) &&
             p0sz >= (size_t)stride * dh * 3 / 2))
            img_planes = 1;
    }

    if (vcam_is_packed_or_rgb_fmt(pixfmt) || pixfmt == V4L2_PIX_FMT_NV12N) img_planes = 1;
    is_nv21 = (pixfmt == V4L2_PIX_FMT_NV21 || pixfmt == V4L2_PIX_FMT_NV21M) ^ !!(READ_ONCE(vcam_cflags) & VCAM_CF_NV21);
	if (vcam_swap_uv)
		is_nv21 = !is_nv21;
    is_yv12 = (pixfmt == V4L2_PIX_FMT_YVU420 ||
               pixfmt == V4L2_PIX_FMT_YVU420M);

    for (p = 0; p < img_planes; p++) {
        size_t off = vb->planes[p].data_offset;

        plen[p] = vb->planes[p].length;
        if (off >= plen[p]) {
            atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_off);
		vcam_bump_stream_stat(q, false);
            if (vcam_should_log_skip())
                vcam_ring_log("skip off %ux%u fmt=0x%x np=%u p=%u",
                              dw, dh, pixfmt, vb->num_planes, p);
            goto out_unmap;
        }
        plen[p] -= off;

        vaddr[p] = vb2_plane_vaddr(vb, p);
        if (vaddr[p]) {
            if (vb->planes[p].dbuf && !in_atomic() && !irqs_disabled()) {
                dbuf[p] = vb->planes[p].dbuf;
			get_dma_buf(dbuf[p]);
                dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
            }
        } else if (vb->planes[p].dbuf) {
            if (in_atomic() || irqs_disabled()) {
                atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_atomic);
		vcam_bump_stream_stat(q, false);
                if (vcam_should_log_skip())
                    vcam_ring_log("skip atomic %ux%u fmt=0x%x np=%u",
                                  dw, dh, pixfmt, vb->num_planes);
                goto out_unmap;
            }
            dbuf[p] = vb->planes[p].dbuf;
            if (vcam_is_protected_dbuf(dbuf[p])) {
            	dbuf[p] = NULL;
            	atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_prot);
            	vcam_bump_stream_stat(q, false);
            	goto out_unmap;
            }
            get_dma_buf(dbuf[p]);
            if (dbuf[p]->resv &&
                dma_resv_wait_timeout_rcu(dbuf[p]->resv, true, false,
            			      msecs_to_jiffies(vcam_fence_ms > 0 ? vcam_fence_ms : 15)) <= 0) {
            	dma_buf_put(dbuf[p]);
            	dbuf[p] = NULL;
            	atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_fence);
            	vcam_bump_stream_stat(q, false);
            	goto out_unmap;
            }
            dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
            vmap_ptr[p] = dma_buf_vmap(dbuf[p]);
            if (!IS_ERR_OR_NULL(vmap_ptr[p])) {
                vaddr[p] = (u8 *)vmap_ptr[p];
            } else {
                vmap_ptr[p] = NULL;
                dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
                dma_buf_put(dbuf[p]);
                dbuf[p] = NULL;
                atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_vmap);
		vcam_bump_stream_stat(q, false);
                if (vcam_should_log_skip())
                    vcam_ring_log("skip vmap %ux%u fmt=0x%x np=%u p=%u",
                                  dw, dh, pixfmt, vb->num_planes, p);
                goto out_unmap;
            }
        }
        if (!vaddr[p]) {
            atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_null);
		vcam_bump_stream_stat(q, false);
            if (vcam_should_log_skip())
                vcam_ring_log("skip null %ux%u fmt=0x%x np=%u p=%u",
                              dw, dh, pixfmt, vb->num_planes, p);
            goto out_unmap;
        }
        vaddr[p] += off;
    }

    if (img_planes == 1) {
        size_t req_p0 = vcam_is_packed_or_rgb_fmt(pixfmt) ? (size_t)stride * dh : (size_t)stride * dh * 3 / 2;
        if (stride < dw * vcam_min_bpp(pixfmt) || plen[0] < req_p0) {
            atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len);
		vcam_bump_stream_stat(q, false);
            if (vcam_should_log_skip())
                vcam_ring_log("skip len1 %ux%u st=%u fmt=0x%x np=%u p0=%zu",
                              dw, dh, stride, pixfmt, vb->num_planes, plen[0]);
            goto out_unmap;
        }
    } else if (img_planes == 2) {
        if (plen[0] < (size_t)stride * dh ||
            plen[1] < (size_t)stride * (dh >> 1)) {
            atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len);
		vcam_bump_stream_stat(q, false);
            if (vcam_should_log_skip())
                vcam_ring_log("skip len2 %ux%u st=%u fmt=0x%x np=%u p0=%zu p1=%zu",
                              dw, dh, stride, pixfmt, vb->num_planes, plen[0], plen[1]);
            goto out_unmap;
        }
    } else {
        if (plen[0] < (size_t)stride * dh ||
            plen[1] < (size_t)(stride >> 1) * (dh >> 1) ||
            plen[2] < (size_t)(stride >> 1) * (dh >> 1)) {
            atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len);
		vcam_bump_stream_stat(q, false);
            if (vcam_should_log_skip())
                vcam_ring_log("skip len3 %ux%u st=%u fmt=0x%x np=%u p0=%zu p1=%zu",
                              dw, dh, stride, pixfmt, vb->num_planes, plen[0], plen[1]);
            goto out_unmap;
        }
    }

    t0 = ktime_get_ns();
    if (vcam_is_packed_or_rgb_fmt(pixfmt) || pixfmt == V4L2_PIX_FMT_P010) {
        u8 *p1p = (img_planes >= 2) ? vaddr[1] : (vaddr[0] + (size_t)stride * dh);
        vcam_render_extra(s, vaddr[0], p1p, dw, dh, stride, pixfmt);
    } else if (img_planes == 1) {
        u32 uvh = (pixfmt == V4L2_PIX_FMT_NV12N && plen[0] >= (size_t)stride * ALIGN(dh, 16) * 3 / 2) ? ALIGN(dh, 16) : dh;
        if (vcam_uv_align >= 16 && vcam_uv_align <= 512 && !(vcam_uv_align & (vcam_uv_align - 1)) &&
            plen[0] >= (size_t)stride * ALIGN(dh, (u32)vcam_uv_align) * 3 / 2)
            uvh = ALIGN(dh, (u32)vcam_uv_align);
        vcam_render_nv(s, vaddr[0], vaddr[0] + (size_t)stride * uvh, NULL, dw, dh, stride, stride, 1, s->gen, fade, is_nv21, false);
    } else if (img_planes == 2) {
        vcam_render_nv(s, vaddr[0], vaddr[1], NULL, dw, dh, stride, stride, 2, s->gen, fade, is_nv21, false);
    } else {
        vcam_render_nv(s, vaddr[0], vaddr[1], vaddr[2], dw, dh, stride, stride >> 1, 3, s->gen, fade, is_nv21, is_yv12);
    }
    for (p = 0; p < img_planes; p++) if (!vb->planes[p].bytesused) vb->planes[p].bytesused = vb->planes[p].length;
    WRITE_ONCE(vcam_render_us, (ktime_get_ns() - t0) >> 10);

    atomic64_inc(&vcam_dq_hits);
    vcam_bump_stream_stat(q, true);
    if (READ_ONCE(vcam_dbg))
        vcam_ring_log("hit q=%p %ux%u fmt=0x%x", q, dw, dh, pixfmt);

out_unmap:
    for (p = 0; p < img_planes; p++) {
        if (vmap_ptr[p] && dbuf[p])
            dma_buf_vunmap(dbuf[p], vmap_ptr[p]);
        if (dbuf[p]) {
            dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
            dma_buf_put(dbuf[p]);
        }
    }
    atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static bool vcam_is_mcsc_vname(const char *s)
{
return s && (strstr(s, "M0") || strstr(s, "m0") || strstr(s, "M1") ||
     strstr(s, "m1") || strstr(s, "MCS") || strstr(s, "mcs"));
}

static bool vcam_infer_dim_sizes(size_t p0, size_t p1, size_t p2, u32 np,
 u32 *ow, u32 *oh, u32 *ostride)
{
static const struct { u32 w, h; } d[] = {
{4128,3096},{4128,2322},{4000,3000},{3840,2160},{3264,2448},
{2560,1440},{2400,1080},{2304,1728},{2048,1536},{1920,1440},
{1920,1080},{1600,1200},{1440,1080},{1280,960},{1280,720},
{1088,1088},{1080,2400},{1080,1920},{1080,1440},{1080,1080},
{960,720},{960,540},{848,480},{800,600},{720,1280},{720,960},
{720,720},{720,576},{720,480},{640,480},{640,360},{480,640},
{480,360},{320,240},
};
static const u32 al[] = { 16, 32, 64, 128 };
int i, a; bool ok = false;
if (!p0) return false;
for (i = 0; i < ARRAY_SIZE(d) && !ok; i++) {
u32 w = d[i].w, h = d[i].h, ha = ALIGN(h, 16);
if (np == 1 || (vcam_allow_meta2p && np == 2 && p1 < (size_t)w * h / 2)) {
if (p0 == (size_t)w*h*3/2 || p0 == PAGE_ALIGN((size_t)w*h*3/2)) { *ow=w; *oh=h; *ostride=w; ok=true; break; }
for (a = 0; a < ARRAY_SIZE(al); a++) {
u32 st = ALIGN(w, al[a]);
if (p0 == (size_t)st*h*3/2 || p0 == (size_t)st*ha*3/2 ||
    p0 == PAGE_ALIGN((size_t)st*h*3/2) || p0 == PAGE_ALIGN((size_t)st*ha*3/2)) {
*ow=w; *oh=h; *ostride=st; ok=true; break;
}
}
} else {
if ((p0 == (size_t)w*h || p0 == PAGE_ALIGN((size_t)w*h)) && (!p1 || p1 >= (size_t)w*h/2)) { *ow=w; *oh=h; *ostride=w; ok=true; break; }
for (a = 0; a < ARRAY_SIZE(al); a++) {
u32 st = ALIGN(w, al[a]);
if (p0 == (size_t)st*h || p0 == (size_t)st*ha ||
    p0 == PAGE_ALIGN((size_t)st*h) || p0 == PAGE_ALIGN((size_t)st*ha)) {
*ow=w; *oh=h; *ostride=st; ok=true; break;
}
}
}
}
if (!ok) {
if (np >= 2 && p0 >= 2073600 && p0 <= 2457600 && p1 >= 1036800 && p1 <= 1310720 && p2 < 65536) { *ow=1920; *oh=1080; *ostride=1920; ok=true; }
else if (vcam_allow_meta2p && np >= 1 && p0 >= 3110400 && p0 <= 3686400 && (np == 1 || p1 < 1036800)) { *ow=1920; *oh=1080; *ostride=1920; ok=true; }
else if (vcam_allow_meta2p && np >= 1 && p0 >= 345600 && p0 <= 491520 && (np == 1 || p1 < 115200)) { *ow=640; *oh=360; *ostride=640; ok=true; }
}
if (ok && vcam_stride_align >= 16 && vcam_stride_align <= 512 && !(vcam_stride_align & (vcam_stride_align - 1)) && *ow > 0)
*ostride = ALIGN(*ow, (u32)vcam_stride_align);
return ok;
}

void vcam_inj_dqbuf_dbufs(const char *vname, u32 vid, struct dma_buf **dbufs,
  const u32 *sizes, u32 num_planes)
{
int slot_idx; struct vcam_slot *s;
u32 dw = 0, dh = 0, stride = 0, img_planes, p;
size_t p0, p1, p2, plen[3] = { 0, 0, 0 };
struct dma_buf *dbuf[3] = { NULL, NULL, NULL };
void *vmap_ptr[3] = { NULL, NULL, NULL };
u8 *vaddr[3] = { NULL, NULL, NULL };
bool ok, is_nv21; u64 t0;

if (!dbufs || !sizes || !num_planes || !atomic_read(&vcam_active) || atomic_read(&vcam_paused)) return;
if (!vcam_force_fmt && !vcam_is_mcsc_vname(vname)) return;
if (in_atomic() || irqs_disabled()) { atomic64_inc(&vcam_sk_atomic); return; }
slot_idx = atomic_read(&vcam_active_slot);
if (slot_idx < 0 || slot_idx >= VCAM_SLOTS) return;
s = &vcam_slots[slot_idx];
atomic_inc(&s->readers); smp_mb__after_atomic();
if (!s->nv12 || !s->w || !s->h) { atomic_dec(&s->readers); return; }

p0 = sizes[0] ? (size_t)sizes[0] : (dbufs[0] ? dbufs[0]->size : 0);
p1 = (num_planes > 1) ? (sizes[1] ? (size_t)sizes[1] : (dbufs[1] ? dbufs[1]->size : 0)) : 0;
p2 = (num_planes > 2) ? (sizes[2] ? (size_t)sizes[2] : (dbufs[2] ? dbufs[2]->size : 0)) : 0;
ok = vcam_infer_dim_sizes(p0, p1, p2, num_planes, &dw, &dh, &stride);
if (vcam_debug)
printk_ratelimited(KERN_INFO "vcam_inj v5.5.4 LVN: %s vid=%u np=%u p0=%zu p1=%zu p2=%zu ok=%d -> %ux%u st=%u\n",
vname ? vname : "?", vid, num_planes, p0, p1, p2, ok ? 1 : 0, ok ? dw : 0, ok ? dh : 0, ok ? stride : 0);
if (!ok) { atomic64_inc(&vcam_dq_skips); atomic_dec(&s->readers); return; }

dw &= ~1U; dh &= ~1U; if (stride < dw) stride = dw;
img_planes = min_t(u32, num_planes, 3U);
if (img_planes == 3 && p2 < ((size_t)dw * dh) / 4) img_planes = 2;
if (img_planes == 2 && vcam_allow_meta2p && p1 < (size_t)stride * (dh >> 1) && p0 >= (size_t)stride * dh * 3 / 2) img_planes = 1;

for (p = 0; p < img_planes; p++) {
if (IS_ERR_OR_NULL(dbufs[p])) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_null); goto out_unmap; }
if (vcam_is_protected_dbuf(dbufs[p])) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_prot); goto out_unmap; }
dbuf[p] = dbufs[p]; get_dma_buf(dbuf[p]);
if (dbuf[p]->resv && dma_resv_wait_timeout_rcu(dbuf[p]->resv, true, false, msecs_to_jiffies(vcam_fence_ms > 0 ? vcam_fence_ms : 15)) <= 0) {
dma_buf_put(dbuf[p]); dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_fence); goto out_unmap;
}
dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
vmap_ptr[p] = dma_buf_vmap(dbuf[p]);
if (IS_ERR_OR_NULL(vmap_ptr[p])) {
vmap_ptr[p] = NULL; dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); dma_buf_put(dbuf[p]); dbuf[p] = NULL;
atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_vmap); goto out_unmap;
}
vaddr[p] = (u8 *)vmap_ptr[p]; plen[p] = dbuf[p]->size;
}

is_nv21 = !!(READ_ONCE(vcam_cflags) & VCAM_CF_NV21) ^ !!vcam_swap_uv;
t0 = ktime_get_ns();
if (img_planes == 1) {
u32 uvh = dh;
if (vcam_uv_align >= 16 && vcam_uv_align <= 512 && !(vcam_uv_align & (vcam_uv_align - 1)) &&
    plen[0] >= (size_t)stride * ALIGN(dh, (u32)vcam_uv_align) + (size_t)stride * (dh >> 1)) uvh = ALIGN(dh, (u32)vcam_uv_align);
else if ((dh & 15) && p0 >= (size_t)stride * ALIGN(dh, 16) * 3 / 2 &&
 plen[0] >= (size_t)stride * ALIGN(dh, 16) + (size_t)stride * (dh >> 1)) uvh = ALIGN(dh, 16);
if (plen[0] < (size_t)stride * uvh + (size_t)stride * (dh >> 1)) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len); goto out_unmap; }
vcam_render_nv(s, vaddr[0], vaddr[0] + (size_t)stride * uvh, NULL, dw, dh, stride, stride, 1, s->gen, 0, is_nv21, false);
} else if (img_planes == 2) {
if (plen[0] < (size_t)stride * dh || plen[1] < (size_t)stride * (dh >> 1)) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len); goto out_unmap; }
vcam_render_nv(s, vaddr[0], vaddr[1], NULL, dw, dh, stride, stride, 2, s->gen, 0, is_nv21, false);
} else {
if (plen[0] < (size_t)stride * dh || plen[1] < (size_t)(stride >> 1) * (dh >> 1) || plen[2] < (size_t)(stride >> 1) * (dh >> 1)) {
atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len); goto out_unmap;
}
vcam_render_nv(s, vaddr[0], vaddr[1], vaddr[2], dw, dh, stride, stride >> 1, 3, s->gen, 0, is_nv21, false);
}
WRITE_ONCE(vcam_render_us, (ktime_get_ns() - t0) >> 10);
atomic64_inc(&vcam_dq_hits);
out_unmap:
for (p = 0; p < img_planes; p++) {
if (vmap_ptr[p] && dbuf[p]) dma_buf_vunmap(dbuf[p], vmap_ptr[p]);
if (dbuf[p]) { dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); dma_buf_put(dbuf[p]); }
}
atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_dbufs);


static int vcam_open(struct inode *ino, struct file *f)
{
    if (!uid_eq(current_euid(), GLOBAL_ROOT_UID))
        return -ENOENT;
    return 0;
}

static ssize_t vcam_read(struct file *f, char __user *buf, size_t cnt, loff_t *ppos)
{
    char *kbuf;
    const int kbuf_sz = 4096;
    unsigned long flags;
    int len = 0, i, st_cnt = 0, raw_cnt = 0, pass;
    u32 req_w = 0, req_h = 0, req_fmt = 0, req_np = 0;
    u64 req_area = 0;
    struct vcam_cal_map *prnu, *dsnu;
    ssize_t ret;

    kbuf = kzalloc(kbuf_sz, GFP_KERNEL);
    if (!kbuf)
        return -ENOMEM;

    rcu_read_lock();
    prnu = rcu_dereference(vcam_prnu_map);
    dsnu = rcu_dereference(vcam_dsnu_map);
    spin_lock_irqsave(&vcam_stm_lock, flags);
    for (i = 0; i < VCAM_MAX_STREAMS; i++) {
        if (!vcam_streams[i].q)
            continue;
        if (vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt)) {
            raw_cnt++;
            continue;
        }
        if (vcam_streams[i].active) {
            u64 area = (u64)vcam_streams[i].w * vcam_streams[i].h;
            st_cnt++;
            if (area >= req_area) {
                req_area = area;
                req_w = vcam_streams[i].w;
                req_h = vcam_streams[i].h;
                req_fmt = vcam_streams[i].pixfmt;
                req_np = vcam_streams[i].num_planes;
            }
        }
    }
    len += scnprintf(kbuf + len, kbuf_sz - len,
                     "abi=%u active=%d paused=%d streams=%d raw=%d hits=%lld skips=%lld fps=%u us=%llu prnu=%d dsnu=%d zoom=%u cflags=0x%x last=%ux%u\n",
                     VCAM_ABI_VER, atomic_read(&vcam_active),
                     atomic_read(&vcam_paused), st_cnt, raw_cnt,
                     (long long)atomic64_read(&vcam_dq_hits),
                     (long long)atomic64_read(&vcam_dq_skips),
                     READ_ONCE(vcam_fps_val), READ_ONCE(vcam_render_us),
                     prnu ? 1 : 0, dsnu ? 1 : 0,
                     READ_ONCE(vcam_zoom_cur), READ_ONCE(vcam_cflags),
                     READ_ONCE(vcam_last_w), READ_ONCE(vcam_last_h));
    len += scnprintf(kbuf + len, kbuf_sz - len,
                     "req=%ux%u ratio=%s fmt=0x%x np=%u sk=%lld/%lld/%lld/%lld/%lld/%lld/%lld\n", req_w, req_h, vcam_ratio_str(req_w, req_h), req_fmt, req_np, (long long)atomic64_read(&vcam_sk_off), (long long)atomic64_read(&vcam_sk_atomic), (long long)atomic64_read(&vcam_sk_vmap), (long long)atomic64_read(&vcam_sk_null), (long long)atomic64_read(&vcam_sk_len), (long long)atomic64_read(&vcam_sk_prot), (long long)atomic64_read(&vcam_sk_fence));
    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < VCAM_MAX_STREAMS && len < kbuf_sz - 1024; i++) {
            if (!vcam_streams[i].q || vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt))
                continue;
            if ((pass == 0 && !vcam_streams[i].active) ||
                (pass == 1 && vcam_streams[i].active))
                continue;
            len += scnprintf(kbuf + len, kbuf_sz - len,
                             "s[%d]: %ux%u st=%u fmt=0x%x np=%u act=%u hits=%u skips=%u\n",
                             i, vcam_streams[i].w, vcam_streams[i].h,
                             vcam_streams[i].stride, vcam_streams[i].pixfmt,
                             vcam_streams[i].num_planes,
                             vcam_streams[i].active, vcam_streams[i].hits,
                             vcam_streams[i].skips);
        }
    }
    {
        u32 ridx = READ_ONCE(vcam_ring_idx);
        int n = ridx < 8 ? (int)ridx : 8;
        for (i = 0; i < n && len < kbuf_sz - 104; i++) {
            u32 slot = (ridx - 1 - i) % VCAM_LOG_SLOTS;
            if (vcam_ring[slot][0])
                len += scnprintf(kbuf + len, kbuf_sz - len,
                                 "log: %s\n", vcam_ring[slot]);
        }
    }
    spin_unlock_irqrestore(&vcam_stm_lock, flags);
    rcu_read_unlock();

    ret = simple_read_from_buffer(buf, cnt, ppos, kbuf, len);
    kfree(kbuf);
    return ret;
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
            if (c.zoom_q8 >= 128 && c.zoom_q8 <= 1024) {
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

static __poll_t vcam_poll(struct file *f, poll_table *wait)
{
    unsigned long cur = (unsigned long)atomic_read(&vcam_req_seq) + 1UL;
    poll_wait(f, &vcam_waitq, wait);
    if ((unsigned long)f->private_data != cur) { f->private_data = (void *)cur; return EPOLLIN | EPOLLRDNORM; }
    return 0;
}
static const struct file_operations vcam_fops = {
    .poll = vcam_poll,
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
