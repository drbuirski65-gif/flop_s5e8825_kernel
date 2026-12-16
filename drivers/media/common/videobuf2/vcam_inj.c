// SPDX-License-Identifier: GPL-2.0
/*
 * vcam_inj v5.5.5 - Exynos 1280 High-Speed Pyramid & Stealth Virtual Camera Engine
 */
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/dma-resv.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/rcupdate.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/timer.h>
#include <linux/suspend.h>
#include <linux/notifier.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <linux/cred.h>
#include <linux/preempt.h>
#include <linux/irqflags.h>
#include <linux/math64.h>
#include <linux/poll.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include "vcam_inj.h"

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

#define VCAM_ABI_VER       55U
#define VCAM_CTRL_MAGIC    0x56434D32U
#define VCAM_FRAME_MAGIC   0x56434635U
#define VCAM_PYRAMID_MAGIC 0x56435035U
#define VCAM_MMAP_MAGIC    0x56434D35U
#define VCAM_PRNU_MAGIC    0x554E5250U
#define VCAM_DSNU_MAGIC    0x554E5344U

#define VCAM_CMD_CTRL      1U
#define VCAM_CMD_KILL      2U
#define VCAM_CMD_DEBUG     3U
#define VCAM_CMD_PAUSE     4U
#define VCAM_CMD_COMMIT    5U
#define VCAM_CMD_KEEPALIVE 6U

#define VCAM_F_STATIC      (1U << 0)
#define VCAM_F_BT709       (1U << 1)
#define VCAM_F_AMBIENT     (1U << 2)
#define VCAM_F_NV21        (1U << 3)
#define VCAM_F_HAS_PYR     (1U << 4)

#define VCAM_CF_HFLIP      (1U << 0)
#define VCAM_CF_VIGNETTE   (1U << 1)
#define VCAM_CF_BAND50     (1U << 2)
#define VCAM_CF_SHARP      (1U << 3)
#define VCAM_CF_NV21       (1U << 4)
#define VCAM_CF_ROT90      (1U << 5)
#define VCAM_CF_ROT180     (1U << 6)
#define VCAM_CF_ROT270     (1U << 7)
#define VCAM_CF_FIT        (1U << 8)
#define VCAM_CF_AUTOROT    (1U << 9)
#define VCAM_CF_VFLIP      (1U << 10)
#define VCAM_CF_LIVENESS   (1U << 11)
#define VCAM_CF_HOLD_LAST  (1U << 12)
#define VCAM_CF_FORCE_8B   (1U << 13)
#define VCAM_CF_FLASH_CPL  (1U << 14)

#define VCAM_SLOTS         3
#define VCAM_MAX_STREAMS   64
#define VCAM_VMAP_CACHE_SZ 64
#define VCAM_MAX_DIM       8192U
#define VCAM_MIN_DIM       64U
#define VCAM_MAX_PAYLOAD   (32U * 1024U * 1024U)
#define VCAM_LOG_SLOTS     24

#define VCAM_PYR_1080_SZ   (1920U * 1080U * 3U / 2U)
#define VCAM_PYR_360W_SZ   (640U * 360U * 3U / 2U)
#define VCAM_PYR_360N_SZ   (480U * 360U * 3U / 2U)
#define VCAM_SLOT_BYTES    PAGE_ALIGN(VCAM_PYR_1080_SZ + VCAM_PYR_360W_SZ + VCAM_PYR_360N_SZ)
#define VCAM_MMAP_TOTAL    (PAGE_SIZE + (VCAM_SLOTS * VCAM_SLOT_BYTES))

struct vcam_ctrl_pkt {
u32 magic, cmd, zoom_q8;
s32 pan_x_q8, pan_y_q8, bright;
u32 cflags, reserved;
} __packed;

struct vcam_frame_hdr {
u32 magic, width, height, flags, stream_gen, reserved[3];
} __packed;

struct vcam_shm_hdr {
u32 magic, abi_ver, slot_stride, active_streams, burst_detected, dq_fps;
s32 phys_y_delta, phys_u_delta, phys_v_delta;
u32 slot_gen[VCAM_SLOTS], slot_flags[VCAM_SLOTS], slot_w[VCAM_SLOTS], slot_h[VCAM_SLOTS];
u32 reserved[12];
};

struct vcam_cal_hdr { u32 magic; u16 w, h; u32 scale_q, extra; } __packed;
struct vcam_cal_map { u32 w, h, scale_q, extra; s8 *data; struct rcu_head rcu; };

struct vcam_slot {
u8 *nv12, *pyr_640, *pyr_480;
size_t cap;
u32 w, h, flags, gen;
bool has_pyramid;
atomic_t readers;
};

struct vcam_stream_ent {
struct vb2_queue *q;
u32 w, h, stride, pixfmt, num_planes, hits, skips, last_gen;
u8 active, fade, warmup_left;
unsigned long last_jiffies;
};

struct vcam_vmap_ent { struct dma_buf *dbuf; void *vaddr; unsigned long last_used; atomic_t refs; };
struct vcam_dim { u32 w, h; };
static const struct vcam_dim vcam_dims[] = {
{4128, 3096}, {4128, 2322}, {4000, 3000}, {4000, 2252},
{4000, 2250}, {4000, 1800}, {3840, 2160}, {3264, 2448},
{3000, 3000}, {2340, 1080}, {2336, 1080}, {2048, 1536},
{1600, 900},  {1440, 1440}, {1088, 1088},
{2560, 1440}, {2400, 1080}, {1920, 1080}, {1600, 1200},
{1440, 1080}, {1280, 960},  {1280, 720},  {1080, 2400},
{1080, 1920}, {1080, 1440}, {1080, 1080}, {960, 720},
{960, 540},   {848, 480},   {800, 600},   {720, 1280},
{720, 960},   {720, 720},   {720, 576},   {720, 480},
{640, 480},   {640, 360},   {480, 640},   {480, 360},
{512, 384},   {320, 240},
};

static u8 *vcam_shm_base;
static struct vcam_shm_hdr *vcam_shm;
static struct vcam_slot vcam_slots[VCAM_SLOTS];
static struct vcam_stream_ent vcam_streams[VCAM_MAX_STREAMS];
static struct vcam_vmap_ent vcam_vmap_pool[VCAM_VMAP_CACHE_SZ];
static DEFINE_SPINLOCK(vcam_stm_lock);
static DEFINE_MUTEX(vcam_wr_mtx);
static DEFINE_MUTEX(vcam_vmap_mtx);
static struct vcam_cal_map __rcu *vcam_prnu_map;
static struct vcam_cal_map __rcu *vcam_dsnu_map;

static atomic_t vcam_ready = ATOMIC_INIT(0), vcam_active = ATOMIC_INIT(0), vcam_paused = ATOMIC_INIT(0);
static atomic_t vcam_active_slot = ATOMIC_INIT(-1), vcam_fade = ATOMIC_INIT(0), vcam_burst_flag = ATOMIC_INIT(0);
static atomic64_t vcam_dq_hits = ATOMIC64_INIT(0), vcam_dq_skips = ATOMIC64_INIT(0);
static u32 vcam_zoom_tgt = 256, vcam_zoom_cur = 256, vcam_cflags = 0, vcam_dbg = 0;
static s32 vcam_pan_x = 0, vcam_pan_y = 0, vcam_bright = 0;
static u32 vcam_last_w = 0, vcam_last_h = 0, vcam_last_gen = 0;
static u64 vcam_fps_t0 = 0, vcam_render_us = 0, vcam_dq_last_ns = 0, vcam_dq_fps_t0 = 0;
static u32 vcam_fps_cnt = 0, vcam_fps_val = 0, vcam_dq_fps_cnt = 0, vcam_dq_fps_val = 0;
static unsigned long vcam_last_feed_jiffies;
static s32 vcam_phys_base_y = -1, vcam_phys_base_u = 128, vcam_phys_base_v = 128;
static atomic_t vcam_phys_dy = ATOMIC_INIT(0), vcam_phys_du = ATOMIC_INIT(0), vcam_phys_dv = ATOMIC_INIT(0);

#ifdef CONFIG_VCAM_DEBUG
static char vcam_ring[VCAM_LOG_SLOTS][96];
static u32 vcam_ring_idx;
static void vcam_ring_log(const char *fmt, ...)
{
va_list ap; unsigned long flags; u32 slot;
spin_lock_irqsave(&vcam_stm_lock, flags);
slot = vcam_ring_idx++ % VCAM_LOG_SLOTS;
va_start(ap, fmt); vsnprintf(vcam_ring[slot], sizeof(vcam_ring[slot]), fmt, ap); va_end(ap);
spin_unlock_irqrestore(&vcam_stm_lock, flags);
}
#define VCAM_DLOG(fmt, ...) do { if (READ_ONCE(vcam_dbg)) printk_ratelimited(KERN_INFO fmt, ##__VA_ARGS__); } while (0)
#else
static inline void vcam_ring_log(const char *fmt, ...) {}
#define VCAM_DLOG(fmt, ...) do {} while (0)
#endif

static DECLARE_WAIT_QUEUE_HEAD(vcam_waitq);
static atomic_t vcam_req_seq = ATOMIC_INIT(1);
static atomic64_t vcam_sk_off = ATOMIC64_INIT(0), vcam_sk_atomic = ATOMIC64_INIT(0);
static atomic64_t vcam_sk_vmap = ATOMIC64_INIT(0), vcam_sk_null = ATOMIC64_INIT(0), vcam_sk_len = ATOMIC64_INIT(0);
static atomic64_t vcam_sk_prot = ATOMIC64_INIT(0), vcam_sk_fence = ATOMIC64_INIT(0);

static int vcam_strict = 1; module_param(vcam_strict, int, 0600);
static int vcam_all_streams = 1; module_param(vcam_all_streams, int, 0600);
static int vcam_swap_uv = 1; module_param(vcam_swap_uv, int, 0600);
static int vcam_stride_align = 0; module_param(vcam_stride_align, int, 0600);
static int vcam_uv_align = 0; module_param(vcam_uv_align, int, 0600);
static int vcam_force_fmt = 0; module_param(vcam_force_fmt, int, 0600);
static int vcam_allow_meta2p = 1; module_param(vcam_allow_meta2p, int, 0600);
static int vcam_fence_ms = 15; module_param(vcam_fence_ms, int, 0600);
static int vcam_debug = 0; module_param(vcam_debug, int, 0600);
static int vcam_watchdog_ms = 2500; module_param(vcam_watchdog_ms, int, 0600);
static int vcam_warmup_frames = 0; module_param(vcam_warmup_frames, int, 0600);
static int vcam_target_uid = -1; module_param(vcam_target_uid, int, 0600);

bool vcam_inj_is_active(void) { return atomic_read(&vcam_active) && !atomic_read(&vcam_paused); }
EXPORT_SYMBOL_GPL(vcam_inj_is_active);

static void vcam_cal_free_rcu(struct rcu_head *head)
{
struct vcam_cal_map *m = container_of(head, struct vcam_cal_map, rcu);
vfree(m->data); kfree(m);
}

static void *vcam_vmap_cached(struct dma_buf *dbuf)
{
int i, free_idx = -1, oldest_idx = -1;
unsigned long oldest_j = jiffies;
void *v;

if (!dbuf) return NULL;
mutex_lock(&vcam_vmap_mtx);
for (i = 0; i < VCAM_VMAP_CACHE_SZ; i++) {
if (vcam_vmap_pool[i].dbuf == dbuf) {
atomic_inc(&vcam_vmap_pool[i].refs);
vcam_vmap_pool[i].last_used = jiffies;
v = vcam_vmap_pool[i].vaddr;
mutex_unlock(&vcam_vmap_mtx);
return v;
}
if (!vcam_vmap_pool[i].dbuf && free_idx < 0) free_idx = i;
if (vcam_vmap_pool[i].dbuf && atomic_read(&vcam_vmap_pool[i].refs) == 0 &&
    (oldest_idx < 0 || time_before(vcam_vmap_pool[i].last_used, oldest_j))) {
oldest_j = vcam_vmap_pool[i].last_used; oldest_idx = i;
}
}
v = dma_buf_vmap(dbuf);
if (IS_ERR_OR_NULL(v)) { mutex_unlock(&vcam_vmap_mtx); return NULL; }
if (free_idx < 0) {
if (oldest_idx < 0) {
mutex_unlock(&vcam_vmap_mtx);
return v;
}
free_idx = oldest_idx;
if (vcam_vmap_pool[free_idx].dbuf && vcam_vmap_pool[free_idx].vaddr) {
dma_buf_vunmap(vcam_vmap_pool[free_idx].dbuf, vcam_vmap_pool[free_idx].vaddr);
dma_buf_put(vcam_vmap_pool[free_idx].dbuf);
}
}
get_dma_buf(dbuf);
vcam_vmap_pool[free_idx].dbuf = dbuf;
vcam_vmap_pool[free_idx].vaddr = v;
vcam_vmap_pool[free_idx].last_used = jiffies;
atomic_set(&vcam_vmap_pool[free_idx].refs, 1);
mutex_unlock(&vcam_vmap_mtx);
return v;
}

static void vcam_vmap_release(struct dma_buf *dbuf, void *vaddr)
{
int i;
if (!dbuf || !vaddr) return;
mutex_lock(&vcam_vmap_mtx);
for (i = 0; i < VCAM_VMAP_CACHE_SZ; i++) {
if (vcam_vmap_pool[i].dbuf == dbuf && vcam_vmap_pool[i].vaddr == vaddr) {
if (atomic_read(&vcam_vmap_pool[i].refs) > 0)
atomic_dec(&vcam_vmap_pool[i].refs);
mutex_unlock(&vcam_vmap_mtx);
return;
}
}
mutex_unlock(&vcam_vmap_mtx);
dma_buf_vunmap(dbuf, vaddr);
}

static void vcam_vmap_purge_all(void)
{
int i;
mutex_lock(&vcam_vmap_mtx);
for (i = 0; i < VCAM_VMAP_CACHE_SZ; i++) {
if (vcam_vmap_pool[i].dbuf && atomic_read(&vcam_vmap_pool[i].refs) == 0) {
if (vcam_vmap_pool[i].vaddr)
dma_buf_vunmap(vcam_vmap_pool[i].dbuf, vcam_vmap_pool[i].vaddr);
dma_buf_put(vcam_vmap_pool[i].dbuf);
vcam_vmap_pool[i].dbuf = NULL; vcam_vmap_pool[i].vaddr = NULL;
}
}
mutex_unlock(&vcam_vmap_mtx);
}

static void vcam_watchdog_fn(struct timer_list *t);
static DEFINE_TIMER(vcam_wd_timer, vcam_watchdog_fn);
static void vcam_watchdog_fn(struct timer_list *t)
{
unsigned long last = READ_ONCE(vcam_last_feed_jiffies);
int wd_ms = READ_ONCE(vcam_watchdog_ms);
if (wd_ms > 0 && atomic_read(&vcam_active) && time_after(jiffies, last + msecs_to_jiffies(wd_ms))) {
atomic_set(&vcam_active, 0); atomic_set(&vcam_paused, 0);
atomic_set(&vcam_active_slot, -1); atomic_set(&vcam_burst_flag, 0);
} else if (atomic_read(&vcam_active)) {
mod_timer(&vcam_wd_timer, jiffies + msecs_to_jiffies(500));
}
}

static int vcam_pm_notify(struct notifier_block *nb, unsigned long mode, void *unused)
{
if (mode == PM_SUSPEND_PREPARE || mode == PM_HIBERNATION_PREPARE) {
atomic_set(&vcam_active, 0); atomic_set(&vcam_paused, 0);
atomic_set(&vcam_active_slot, -1); atomic_set(&vcam_burst_flag, 0);
}
return NOTIFY_DONE;
}
static struct notifier_block vcam_pm_nb = { .notifier_call = vcam_pm_notify };
static inline u32 vcam_hash(u32 x) { x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; return x ^ (x >> 16); }
static inline u8 vcam_clamp_y(int v, bool bt709) { int lo = bt709 ? 0 : 16, hi = bt709 ? 255 : 235; return (u8)(v < lo ? lo : (v > hi ? hi : v)); }
static inline u8 vcam_clamp_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : (u8)v); }

static bool vcam_is_protected_dbuf(struct dma_buf *db)
{
const char *name;
if (!db) return false;
if (!db->ops || !db->ops->vmap) return true;
name = db->exp_name;
return name && (strstr(name, "secure") || strstr(name, "prot") ||
strstr(name, "vstream") || strstr(name, "tee") ||
strstr(name, "sbwc") || strstr(name, "afbc"));
}

static bool vcam_is_packed_or_rgb_fmt(u32 f)
{
return f == V4L2_PIX_FMT_YUYV || f == V4L2_PIX_FMT_UYVY || f == V4L2_PIX_FMT_YVYU || f == V4L2_PIX_FMT_VYUY ||
       f == V4L2_PIX_FMT_RGB24 || f == V4L2_PIX_FMT_BGR24 || f == V4L2_PIX_FMT_RGBA32 || f == V4L2_PIX_FMT_BGRA32 ||
       f == V4L2_PIX_FMT_ABGR32 || f == V4L2_PIX_FMT_XBGR32 || f == V4L2_PIX_FMT_GREY;
}

static u32 vcam_min_bpp(u32 f)
{
if (f == V4L2_PIX_FMT_RGBA32 || f == V4L2_PIX_FMT_BGRA32 || f == V4L2_PIX_FMT_ABGR32 || f == V4L2_PIX_FMT_XBGR32) return 4;
if (f == V4L2_PIX_FMT_RGB24 || f == V4L2_PIX_FMT_BGR24) return 3;
if (f == V4L2_PIX_FMT_P010 || f == V4L2_PIX_FMT_YUYV || f == V4L2_PIX_FMT_UYVY || f == V4L2_PIX_FMT_YVYU || f == V4L2_PIX_FMT_VYUY) return 2;
return 1;
}

static bool vcam_is_non_yuv_fmt(u32 f)
{
if (!f) return false;
return f == 0x20493859 || f == 0x43434270 || f == 0x30314742 || f == 0x30314247 ||
       f == 0x30314752 || f == 0x30314142 || f == 0x4745504a || f == 0x47504a4d || (f & 0xff) == 'p';
}

static int vcam_count_active_streams_locked(void)
{
int i, cnt = 0;
for (i = 0; i < VCAM_MAX_STREAMS; i++)
if (vcam_streams[i].q && vcam_streams[i].active && !vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt)) cnt++;
return cnt;
}

void vcam_inj_track_fmt(struct vb2_queue *q, u32 w, u32 h, u32 stride, u32 pixfmt, u32 num_planes)
{
unsigned long flags;
int i, empty = -1, stale_raw = -1, oldest = 0, act_cnt;
u8 warm = (u8)clamp_t(int, READ_ONCE(vcam_warmup_frames), 0, 8);

if (!q || w < VCAM_MIN_DIM || h < VCAM_MIN_DIM || w > VCAM_MAX_DIM || h > VCAM_MAX_DIM) return;
if (stride < w) stride = w;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++) {
if (vcam_streams[i].q == q) {
vcam_streams[i].w = w; vcam_streams[i].h = h; vcam_streams[i].stride = stride;
vcam_streams[i].pixfmt = pixfmt; vcam_streams[i].num_planes = num_planes;
vcam_streams[i].active = 1; vcam_streams[i].fade = 6;
vcam_streams[i].warmup_left = warm; vcam_streams[i].last_jiffies = jiffies;
act_cnt = vcam_count_active_streams_locked();
spin_unlock_irqrestore(&vcam_stm_lock, flags);
if (vcam_shm) WRITE_ONCE(vcam_shm->active_streams, act_cnt);
return;
}
if (!vcam_streams[i].q && empty < 0) empty = i;
if (vcam_streams[i].q && !vcam_streams[i].active && vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt) && stale_raw < 0) stale_raw = i;
if (time_before(vcam_streams[i].last_jiffies, vcam_streams[oldest].last_jiffies)) oldest = i;
}
i = (empty >= 0) ? empty : (stale_raw >= 0 ? stale_raw : oldest);
memset(&vcam_streams[i], 0, sizeof(vcam_streams[i]));
vcam_streams[i].q = q; vcam_streams[i].w = w; vcam_streams[i].h = h;
vcam_streams[i].stride = stride; vcam_streams[i].pixfmt = pixfmt; vcam_streams[i].num_planes = num_planes;
vcam_streams[i].active = 1; vcam_streams[i].fade = 6; vcam_streams[i].warmup_left = warm;
vcam_streams[i].last_jiffies = jiffies;
act_cnt = vcam_count_active_streams_locked();
spin_unlock_irqrestore(&vcam_stm_lock, flags);
if (vcam_shm) WRITE_ONCE(vcam_shm->active_streams, act_cnt);
if (!vcam_is_non_yuv_fmt(pixfmt)) { atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq); }
}
EXPORT_SYMBOL_GPL(vcam_inj_track_fmt);

void vcam_inj_queue_off(struct vb2_queue *q)
{
unsigned long flags; int i, act_cnt;
if (!q) return;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++) {
if (vcam_streams[i].q == q) { vcam_streams[i].active = 0; vcam_streams[i].fade = 0; vcam_streams[i].last_gen = 0; break; }
}
act_cnt = vcam_count_active_streams_locked();
spin_unlock_irqrestore(&vcam_stm_lock, flags);
if (vcam_shm) WRITE_ONCE(vcam_shm->active_streams, act_cnt);
if (act_cnt == 0) atomic_set(&vcam_burst_flag, 0);
atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq);
}
EXPORT_SYMBOL_GPL(vcam_inj_queue_off);

void vcam_inj_queue_release(struct vb2_queue *q)
{
unsigned long flags; int i, act_cnt;
if (!q) return;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++)
if (vcam_streams[i].q == q) { memset(&vcam_streams[i], 0, sizeof(vcam_streams[i])); break; }
act_cnt = vcam_count_active_streams_locked();
spin_unlock_irqrestore(&vcam_stm_lock, flags);
if (vcam_shm) WRITE_ONCE(vcam_shm->active_streams, act_cnt);
if (act_cnt == 0) { atomic_set(&vcam_burst_flag, 0); vcam_phys_base_y = -1; vcam_vmap_purge_all(); }
atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq);
}
EXPORT_SYMBOL_GPL(vcam_inj_queue_release);

static bool vcam_lookup_stream(struct vb2_queue *q, u32 *ow, u32 *oh, u32 *ostride, u32 *opixfmt, u8 *ofade, bool *owarmup_skip)
{
unsigned long flags; int i; bool found = false;
*owarmup_skip = false;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++) {
if (vcam_streams[i].q == q && vcam_streams[i].w >= VCAM_MIN_DIM) {
*ow = vcam_streams[i].w; *oh = vcam_streams[i].h; *ostride = vcam_streams[i].stride;
*opixfmt = vcam_streams[i].pixfmt; *ofade = vcam_streams[i].fade;
if (vcam_streams[i].warmup_left > 0) { vcam_streams[i].warmup_left--; *owarmup_skip = true; }
if (vcam_streams[i].fade > 0) vcam_streams[i].fade--;
vcam_streams[i].active = 1; vcam_streams[i].last_jiffies = jiffies;
found = true; break;
}
}
spin_unlock_irqrestore(&vcam_stm_lock, flags);
return found;
}

static void vcam_update_stream_gen(struct vb2_queue *q, u32 gen, bool hit)
{
unsigned long flags; int i;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++) {
if (vcam_streams[i].q == q) {
if (hit) { vcam_streams[i].hits++; vcam_streams[i].last_gen = gen; }
else { vcam_streams[i].skips++; }
break;
}
}
spin_unlock_irqrestore(&vcam_stm_lock, flags);
}

static void vcam_sample_phys_light(const u8 *dy, const u8 *duv, u32 w, u32 h, u32 stride)
{
u32 gx, gy, sum_y = 0, sum_u = 0, sum_v = 0, cnt = 0;
u32 x0 = w >> 2, x1 = (w * 3) >> 2, sx = max_t(u32, (x1 - x0) >> 3, 2);
u32 y0 = h >> 2, y1 = (h * 3) >> 2, sy = max_t(u32, (y1 - y0) >> 3, 2);
s32 avg_y, avg_u, avg_v;
if (!dy || w < 64 || h < 64) return;
for (gy = y0; gy < y1; gy += sy) {
const u8 *ry = dy + (size_t)gy * stride;
const u8 *ruv = duv ? (duv + (size_t)(gy >> 1) * stride) : NULL;
for (gx = x0; gx < x1; gx += sx) {
sum_y += ry[gx];
if (ruv) { sum_u += ruv[gx & ~1U]; sum_v += ruv[(gx & ~1U) + 1]; }
cnt++;
}
}
if (!cnt) return;
avg_y = (s32)(sum_y / cnt); avg_u = duv ? (s32)(sum_u / cnt) : 128; avg_v = duv ? (s32)(sum_v / cnt) : 128;
if (vcam_phys_base_y < 0) { vcam_phys_base_y = avg_y; vcam_phys_base_u = avg_u; vcam_phys_base_v = avg_v; }
else {
vcam_phys_base_y = (vcam_phys_base_y * 15 + avg_y) >> 4;
vcam_phys_base_u = (vcam_phys_base_u * 15 + avg_u) >> 4;
vcam_phys_base_v = (vcam_phys_base_v * 15 + avg_v) >> 4;
}
atomic_set(&vcam_phys_dy, clamp_t(s32, avg_y - vcam_phys_base_y, -64, 64));
atomic_set(&vcam_phys_du, clamp_t(s32, avg_u - vcam_phys_base_u, -48, 48));
atomic_set(&vcam_phys_dv, clamp_t(s32, avg_v - vcam_phys_base_v, -48, 48));
if (vcam_shm) {
WRITE_ONCE(vcam_shm->phys_y_delta, atomic_read(&vcam_phys_dy));
WRITE_ONCE(vcam_shm->phys_u_delta, atomic_read(&vcam_phys_du));
WRITE_ONCE(vcam_shm->phys_v_delta, atomic_read(&vcam_phys_dv));
}
}

static void vcam_note_dq_cadence(void)
{
u64 now = ktime_get_ns(), prev = READ_ONCE(vcam_dq_last_ns);
WRITE_ONCE(vcam_dq_last_ns, now);
if (prev && now > prev) {
u64 dt_ns = now - prev;
if (dt_ns < 24000000ULL && dt_ns > 4000000ULL && !atomic_xchg(&vcam_burst_flag, 1)) {
if (vcam_shm) WRITE_ONCE(vcam_shm->burst_detected, 1);
atomic_inc(&vcam_req_seq); wake_up_interruptible(&vcam_waitq);
}
}
if (!vcam_dq_fps_t0) vcam_dq_fps_t0 = now;
vcam_dq_fps_cnt++;
if (now - vcam_dq_fps_t0 >= 1000000000ULL) {
WRITE_ONCE(vcam_dq_fps_val, vcam_dq_fps_cnt);
if (vcam_shm) WRITE_ONCE(vcam_shm->dq_fps, vcam_dq_fps_cnt);
vcam_dq_fps_cnt = 0; vcam_dq_fps_t0 = now;
}
}

static bool vcam_infer_dim(struct vb2_buffer *vb, u32 *ow, u32 *oh, u32 *ostride)
{
static const u32 aligns[] = { 16, 32, 64, 128 };
size_t p0 = vb->planes[0].bytesused ? vb->planes[0].bytesused : vb->planes[0].length;
size_t p1 = (vb->num_planes >= 2) ? (vb->planes[1].bytesused ? vb->planes[1].bytesused : vb->planes[1].length) : 0;
size_t p2 = (vb->num_planes >= 3) ? vb->planes[2].length : 0;
int i, a;
if (!p0) return false;
for (i = 0; i < ARRAY_SIZE(vcam_dims); i++) {
u32 w = vcam_dims[i].w, h = vcam_dims[i].h;
if (vb->num_planes == 1 || (vb->num_planes == 2 && p1 < (size_t)w * h / 2)) {
if (p0 == (size_t)w * h * 3 / 2 || p0 == PAGE_ALIGN((size_t)w * h * 3 / 2)) { *ow = w; *oh = h; *ostride = w; return true; }
} else {
if ((p0 == (size_t)w * h || p0 == PAGE_ALIGN((size_t)w * h)) && (!p1 || p1 >= (size_t)w * h / 2)) { *ow = w; *oh = h; *ostride = w; return true; }
for (a = 0; a < ARRAY_SIZE(aligns); a++) {
u32 st = ALIGN(w, aligns[a]), ha = ALIGN(h, 16);
if (p0 == (size_t)st * h || p0 == (size_t)st * ha || p0 == PAGE_ALIGN((size_t)st * h) || p0 == PAGE_ALIGN((size_t)st * ha)) {
*ow = w; *oh = h; *ostride = st; return true;
}
}
}
}
if (vb->num_planes >= 2 && p0 >= 2073600 && p0 <= 2457600 && p1 >= 1036800 && p1 <= 1310720 && p2 < 65536) { *ow = 1920; *oh = 1080; *ostride = 1920; return true; }
if (vcam_allow_meta2p && p0 >= 3110400 && p0 <= 3686400 && (vb->num_planes == 1 || p1 < 1036800)) { *ow = 1920; *oh = 1080; *ostride = 1920; return true; }
if (vcam_allow_meta2p && p0 >= 345600 && p0 <= 491520 && (vb->num_planes == 1 || p1 < 115200)) { *ow = 640; *oh = 360; *ostride = 640; return true; }
return false;
}

static inline u8 vcam_bilerp(const u8 *src, u32 sw, u32 sh, u32 stride, u32 fx, u32 fy)
{
u32 x0 = fx >> 8, y0 = fy >> 8, wx = fx & 0xff, wy = fy & 0xff;
u32 x1 = (x0 + 1 < sw) ? x0 + 1 : x0, y1 = (y0 + 1 < sh) ? y0 + 1 : y0;
const u8 *r0 = src + (size_t)y0 * stride, *r1 = src + (size_t)y1 * stride;
return (u8)((((r0[x0] * (256 - wx) + r0[x1] * wx) * (256 - wy)) + ((r1[x0] * (256 - wx) + r1[x1] * wx) * wy) + 32768) >> 16);
}

static void vcam_render_nv(const struct vcam_slot *s, u8 *dy, u8 *duv, u8 *dv,
u32 dw, u32 dh, u32 dst_stride, u32 dst_uv_stride, u32 nplanes,
u32 frame_id, u8 fade, bool is_nv21, bool is_yv12)
{
u32 sw = s->w, sh = s->h, cflags = READ_ONCE(vcam_cflags);
const u8 *sy = s->nv12, *suv = s->nv12 + (size_t)sw * sh;
u32 rot = cflags & (VCAM_CF_ROT90 | VCAM_CF_ROT180 | VCAM_CF_ROT270);
u32 zoom = clamp_t(u32, READ_ONCE(vcam_zoom_cur), 128, 1024), eff_dw = dw, eff_dh = dh;
s32 pan_x = READ_ONCE(vcam_pan_x), pan_y = READ_ONCE(vcam_pan_y), bright = READ_ONCE(vcam_bright);
bool hflip = !!(cflags & VCAM_CF_HFLIP), vflip = !!(cflags & VCAM_CF_VFLIP), fit = !!(cflags & VCAM_CF_FIT);
bool vig = !!(cflags & VCAM_CF_VIGNETTE), band50 = !!(cflags & VCAM_CF_BAND50), sharp = !!(cflags & VCAM_CF_SHARP);
bool liveness = !!(cflags & VCAM_CF_LIVENESS), bt709 = !!(s->flags & VCAM_F_BT709), src_nv21 = !!(s->flags & VCAM_F_NV21);
bool flash_cpl = !!(cflags & VCAM_CF_FLASH_CPL), fast_nn;
u32 crop_w, crop_h, win_w, win_h, box_w, box_h, pad_x = 0, pad_y = 0, step_x, step_y, x, y;
s32 base_x, base_y, flash_y = 0, flash_u = 0, flash_v = 0;
struct vcam_cal_map *prnu, *dsnu;
u32 prnu_sx = 0, prnu_sy = 0, dsnu_sx = 0, dsnu_sy = 0;
int ae_drift;

if (s->has_pyramid && zoom == 256 && !pan_x && !pan_y) {
if (dw == 640 && dh == 360 && s->pyr_640) { sw = 640; sh = 360; sy = s->pyr_640; suv = s->pyr_640 + (640U * 360U); }
else if (dw == 480 && dh == 360 && s->pyr_480) { sw = 480; sh = 360; sy = s->pyr_480; suv = s->pyr_480 + (480U * 360U); }
}
if (flash_cpl) { flash_y = atomic_read(&vcam_phys_dy) >> 1; flash_u = atomic_read(&vcam_phys_du) >> 1; flash_v = atomic_read(&vcam_phys_dv) >> 1; }
if ((s->flags & VCAM_F_STATIC) || vcam_strict) fade = 0;
if (!rot && (cflags & VCAM_CF_AUTOROT) && ((sw > sh) != (dw > dh))) rot = VCAM_CF_ROT90;
if (rot & (VCAM_CF_ROT90 | VCAM_CF_ROT270)) { eff_dw = dh; eff_dh = dw; }

if (!rot && !hflip && !vflip && !fit && !vig && !band50 && !sharp &&
    !bright && !flash_y && !flash_u && !flash_v && !fade && !liveness &&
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
if ((u64)sw * eff_dh > (u64)eff_dw * sh) box_h = (u32)div_u64((u64)eff_dw * sh, sw);
else box_w = (u32)div_u64((u64)eff_dh * sw, sh);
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
want_w = max_t(u32, (max_t(u32, crop_w, 16) * 256U) / zoom, 16);
want_h = max_t(u32, (max_t(u32, crop_h, 16) * 256U) / zoom, 16);
win_w = clamp_t(u32, want_w, 16, sw); win_h = clamp_t(u32, want_h, 16, sh);
if (want_w > sw) box_w = (u32)div_u64((u64)eff_dw * win_w, want_w);
if (want_h > sh) box_h = (u32)div_u64((u64)eff_dh * win_h, want_h);
box_w = clamp_t(u32, box_w & ~1U, 16, eff_dw); box_h = clamp_t(u32, box_h & ~1U, 16, eff_dh);
pad_x = (u32)clamp_t(s32, (s32)(eff_dw - box_w) / 2 + (pan_x * (s32)(eff_dw - box_w)) / 512, 0, (s32)(eff_dw - box_w)) & ~1U;
pad_y = (u32)clamp_t(s32, (s32)(eff_dh - box_h) / 2 + (pan_y * (s32)(eff_dh - box_h)) / 512, 0, (s32)(eff_dh - box_h)) & ~1U;
base_x = clamp_t(s32, (s32)(sw - win_w) / 2 + (pan_x * (s32)win_w) / 512, 0, (s32)(sw - win_w));
base_y = clamp_t(s32, (s32)(sh - win_h) / 2 + (pan_y * (s32)win_h) / 512, 0, (s32)(sh - win_h));
}
step_x = (u32)div_u64((u64)win_w << 16, box_w); step_y = (u32)div_u64((u64)win_h << 16, box_h);
fast_nn = ((u64)dw * dh > 2073600ULL) || (READ_ONCE(vcam_render_us) > 15000ULL);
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
u32 lx = x, ly = y, bx, by, fx16, fy16; int val, noise = 0;
if (rot & VCAM_CF_ROT90) { lx = y; ly = dw - 1 - x; }
else if (rot & VCAM_CF_ROT180) { lx = dw - 1 - x; ly = dh - 1 - y; }
else if (rot & VCAM_CF_ROT270) { lx = dh - 1 - y; ly = x; }
if (hflip) lx = eff_dw - 1 - lx;
if (vflip) ly = eff_dh - 1 - ly;
if (fit && (lx < pad_x || lx >= pad_x + box_w || ly < pad_y || ly >= pad_y + box_h)) { row[x] = 16; continue; }
bx = (lx < pad_x) ? 0 : ((lx >= pad_x + box_w) ? (box_w - 1) : (lx - pad_x));
by = (ly < pad_y) ? 0 : ((ly >= pad_y + box_h) ? (box_h - 1) : (ly - pad_y));
fx16 = ((u32)base_x << 16) + (u32)((u64)bx * step_x); fy16 = ((u32)base_y << 16) + (u32)((u64)by * step_y);
val = fast_nn ? (int)sy[(size_t)min(fy16 >> 16, sh - 1) * sw + min(fx16 >> 16, sw - 1)] : (int)vcam_bilerp(sy, sw, sh, sw, fx16 >> 8, fy16 >> 8);
if (sharp && x > 0 && x + 1 < dw) { int d = val - (int)row[x - 1]; if (d > 6 || d < -6) val += d >> 3; }
if (prnu && prnu->data && prnu_sx) { u32 px = (u32)(((u64)lx * prnu_sx) >> 16), py = (u32)(((u64)ly * prnu_sy) >> 16); if (px < prnu->w && py < prnu->h) val += (val * (int)prnu->data[(size_t)py * prnu->w + px]) >> 10; }
if (dsnu && dsnu->data && dsnu_sx) { u32 px = (u32)(((u64)lx * dsnu_sx) >> 16), py = (u32)(((u64)ly * dsnu_sy) >> 16); if (px < dsnu->w && py < dsnu->h) val += (int)dsnu->data[(size_t)py * dsnu->w + px] >> 2; }
if (vig && zoom < 384) { int dx = (int)lx - (int)(eff_dw >> 1), dy_c = (int)ly - (int)(eff_dh >> 1); val -= ((dx * dx) / (int)(eff_dw + 1) + (dy_c * dy_c) / (int)(eff_dh + 1)) >> 5; }
if (liveness) { rseed ^= rseed << 13; rseed ^= rseed >> 17; rseed ^= rseed << 5; noise = (int)(rseed & 3U) - 1; }
val += bright + flash_y + ae_drift + band + noise;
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
u_v = vcam_clamp_u8((int)(src_nv21 ? suv[idx + 1] : suv[idx]) + flash_u);
v_v = vcam_clamp_u8((int)(src_nv21 ? suv[idx] : suv[idx + 1]) + flash_v);
}
if (nplanes == 3 && vrow) { crow[x] = is_yv12 ? v_v : u_v; vrow[x] = is_yv12 ? u_v : v_v; }
else { crow[x << 1] = is_nv21 ? v_v : u_v; crow[(x << 1) + 1] = is_nv21 ? u_v : v_v; }
}
}
rcu_read_unlock();
}

static void vcam_render_extra(const struct vcam_slot *s, u8 *p0, u8 *p1, u32 dw, u32 dh, u32 stride, u32 pixfmt)
{
u32 sw = s->w, sh = s->h, cflags = READ_ONCE(vcam_cflags), rot = cflags & (VCAM_CF_ROT90 | VCAM_CF_ROT180 | VCAM_CF_ROT270);
const u8 *sy = s->nv12, *suv = s->nv12 + (size_t)sw * sh;
bool hflip = !!(cflags & VCAM_CF_HFLIP), vflip = !!(cflags & VCAM_CF_VFLIP), src_nv21 = !!(s->flags & VCAM_F_NV21);
u32 eff_dw = dw, eff_dh = dh, crop_w, crop_h, base_x, base_y, step_x, step_y, x, y;
if (stride < dw * vcam_min_bpp(pixfmt)) return;
if (!rot && (cflags & VCAM_CF_AUTOROT) && ((sw > sh) != (dw > dh))) rot = VCAM_CF_ROT90;
if (rot & (VCAM_CF_ROT90 | VCAM_CF_ROT270)) { eff_dw = dh; eff_dh = dw; }
if ((u64)sw * eff_dh > (u64)eff_dw * sh) { crop_h = sh; crop_w = max_t(u32, (u32)div_u64((u64)sh * eff_dw, eff_dh), 16); }
else { crop_w = sw; crop_h = max_t(u32, (u32)div_u64((u64)sw * eff_dh, eff_dw), 16); }
base_x = (sw - crop_w) >> 1; base_y = (sh - crop_h) >> 1;
step_x = (u32)div_u64((u64)crop_w << 16, eff_dw); step_y = (u32)div_u64((u64)crop_h << 16, eff_dh);
for (y = 0; y < dh; y++) {
u8 *row = p0 + (size_t)y * stride;
if ((y & 63U) == 63U && !in_atomic() && !irqs_disabled()) cond_resched();
for (x = 0; x < dw; x++) {
u32 lx = x, ly = y, sx, sy0, idx; u8 yv, uv, vv;
if (rot & VCAM_CF_ROT90) { lx = y; ly = dw - 1 - x; } else if (rot & VCAM_CF_ROT180) { lx = dw - 1 - x; ly = dh - 1 - y; } else if (rot & VCAM_CF_ROT270) { lx = dh - 1 - y; ly = x; }
if (hflip) lx = eff_dw - 1 - lx; if (vflip) ly = eff_dh - 1 - ly;
sx = min(base_x + (u32)(((u64)lx * step_x) >> 16), sw - 1); sy0 = min(base_y + (u32)(((u64)ly * step_y) >> 16), sh - 1);
yv = sy[(size_t)sy0 * sw + sx];
if (pixfmt == V4L2_PIX_FMT_P010) { ((u16 *)row)[x] = (u16)yv << 8; continue; }
if (pixfmt == V4L2_PIX_FMT_GREY) { row[x] = yv; continue; }
idx = (sy0 >> 1) * sw + (sx & ~1U); uv = src_nv21 ? suv[idx + 1] : suv[idx]; vv = src_nv21 ? suv[idx] : suv[idx + 1];
if (pixfmt == V4L2_PIX_FMT_YUYV || pixfmt == V4L2_PIX_FMT_UYVY || pixfmt == V4L2_PIX_FMT_YVYU || pixfmt == V4L2_PIX_FMT_VYUY) {
u8 ch = (x & 1U) ? ((pixfmt == V4L2_PIX_FMT_YVYU || pixfmt == V4L2_PIX_FMT_VYUY) ? uv : vv) : ((pixfmt == V4L2_PIX_FMT_YVYU || pixfmt == V4L2_PIX_FMT_VYUY) ? vv : uv);
if (pixfmt == V4L2_PIX_FMT_YUYV || pixfmt == V4L2_PIX_FMT_YVYU) { row[x<<1] = yv; row[(x<<1)+1] = ch; } else { row[x<<1] = ch; row[(x<<1)+1] = yv; }
} else {
int c0 = (int)yv - 16, d = (int)uv - 128, e = (int)vv - 128;
u8 r = vcam_clamp_u8((298*c0 + 409*e + 128) >> 8), g = vcam_clamp_u8((298*c0 - 100*d - 208*e + 128) >> 8), b = vcam_clamp_u8((298*c0 + 516*d + 128) >> 8);
if (pixfmt == V4L2_PIX_FMT_RGB24) { row[x*3]=r; row[x*3+1]=g; row[x*3+2]=b; } else if (pixfmt == V4L2_PIX_FMT_BGR24) { row[x*3]=b; row[x*3+1]=g; row[x*3+2]=r; }
else if (pixfmt == V4L2_PIX_FMT_RGBA32) { row[x*4]=r; row[x*4+1]=g; row[x*4+2]=b; row[x*4+3]=255; } else { row[x*4]=b; row[x*4+1]=g; row[x*4+2]=r; row[x*4+3]=255; }
}
}
}
if (pixfmt == V4L2_PIX_FMT_P010 && p1) {
for (y = 0; y < (dh >> 1); y++) {
u16 *ur = (u16 *)(p1 + (size_t)y * stride);
for (x = 0; x < (dw >> 1); x++) {
u32 lx = x << 1, ly = y << 1, sx, sy0, idx;
if (rot & VCAM_CF_ROT90) { lx = y << 1; ly = dw - 2 - (x << 1); } else if (rot & VCAM_CF_ROT180) { lx = dw - 2 - (x << 1); ly = dh - 2 - (y << 1); } else if (rot & VCAM_CF_ROT270) { lx = dh - 2 - (y << 1); ly = x << 1; }
if (hflip) lx = eff_dw - 2 - lx; if (vflip) ly = eff_dh - 2 - ly;
sx = min(base_x + (u32)(((u64)lx * step_x) >> 16), sw - 1); sy0 = min(base_y + (u32)(((u64)ly * step_y) >> 16), sh - 1);
idx = (sy0 >> 1) * sw + (sx & ~1U);
ur[x << 1] = (u16)(src_nv21 ? suv[idx + 1] : suv[idx]) << 8; ur[(x << 1) + 1] = (u16)(src_nv21 ? suv[idx] : suv[idx + 1]) << 8;
}
}
}
}
static bool vcam_is_excluded_queue(struct vb2_queue *q)
{
const char *nm = (q && q->dev) ? dev_name(q->dev) : NULL;
return nm && (strstr(nm, "mfc") || strstr(nm, "jpeg") || strstr(nm, "orb"));
}

static bool vcam_is_uid_allowed(void)
{
int tuid = READ_ONCE(vcam_target_uid);
uid_t cur;
if (tuid < 0) return true;
cur = from_kuid(&init_user_ns, current_euid());
return cur < 10000 || cur == (uid_t)tuid;
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb)
{
struct vb2_queue *q; int slot_idx; struct vcam_slot *s;
u32 dw = 0, dh = 0, stride = 0, pixfmt = 0, img_planes, p; u8 fade = 0;
bool is_nv21, is_yv12, warmup_skip = false;
u8 *vaddr[3] = { NULL, NULL, NULL }; void *mvaddr[3] = { NULL, NULL, NULL }; struct dma_buf *dbuf[3] = { NULL, NULL, NULL };
size_t plen[3] = { 0, 0, 0 }; u64 t0;

if (!vb || !vb->vb2_queue) return;
q = vb->vb2_queue;
if (!V4L2_TYPE_IS_CAPTURE(q->type) || vb->state == VB2_BUF_STATE_ERROR) return;
if (!atomic_read(&vcam_active) || atomic_read(&vcam_paused)) return;
if (vcam_is_excluded_queue(q) || !vcam_is_uid_allowed()) return;
vcam_note_dq_cadence();

slot_idx = atomic_read(&vcam_active_slot);
if (slot_idx < 0 || slot_idx >= VCAM_SLOTS) return;
s = &vcam_slots[slot_idx];
atomic_inc(&s->readers); smp_mb__after_atomic();
if (!s->nv12 || !s->w || !s->h) { atomic_dec(&s->readers); return; }

if (!vcam_lookup_stream(q, &dw, &dh, &stride, &pixfmt, &fade, &warmup_skip)) {
if (!vcam_infer_dim(vb, &dw, &dh, &stride)) {
atomic64_inc(&vcam_dq_skips); vcam_update_stream_gen(q, 0, false);
vcam_ring_log("skip q=%p pl=%u", q, vb->num_planes);
atomic_dec(&s->readers); return;
}
fade = (u8)atomic_read(&vcam_fade);
if (fade > 0) atomic_dec(&vcam_fade);
}
if (warmup_skip) { atomic_dec(&s->readers); return; }
dw &= ~1U; dh &= ~1U;
if (dw < VCAM_MIN_DIM || dh < VCAM_MIN_DIM || vcam_is_non_yuv_fmt(pixfmt)) { atomic_dec(&s->readers); return; }
if (stride < dw) stride = dw;

img_planes = min_t(u32, vb->num_planes, 3U);
if (img_planes == 3 && (pixfmt == V4L2_PIX_FMT_NV12M || pixfmt == V4L2_PIX_FMT_NV21M || vb->planes[2].length < ((size_t)dw * dh) / 4)) img_planes = 2;
if (img_planes == 2 && (pixfmt == V4L2_PIX_FMT_NV12 || pixfmt == V4L2_PIX_FMT_NV21 || (vb->planes[1].length < (size_t)stride * (dh >> 1) && vb->planes[0].length >= (size_t)stride * dh * 3 / 2))) img_planes = 1;
if (vcam_is_packed_or_rgb_fmt(pixfmt) || pixfmt == V4L2_PIX_FMT_NV12N) img_planes = 1;

is_nv21 = ((pixfmt == V4L2_PIX_FMT_NV21 || pixfmt == V4L2_PIX_FMT_NV21M) ^ !!(READ_ONCE(vcam_cflags) & VCAM_CF_NV21)) ^ !!vcam_swap_uv;
is_yv12 = (pixfmt == V4L2_PIX_FMT_YVU420 || pixfmt == V4L2_PIX_FMT_YVU420M);

for (p = 0; p < img_planes; p++) {
size_t off = vb->planes[p].data_offset;
plen[p] = vb->planes[p].length;
if (off >= plen[p]) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_off); goto out_unmap; }
plen[p] -= off;
vaddr[p] = vb2_plane_vaddr(vb, p);
if (vaddr[p]) {
if (vb->planes[p].dbuf && !in_atomic() && !irqs_disabled()) { dbuf[p] = vb->planes[p].dbuf; get_dma_buf(dbuf[p]); dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); }
} else if (vb->planes[p].dbuf) {
if (in_atomic() || irqs_disabled()) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_atomic); goto out_unmap; }
dbuf[p] = vb->planes[p].dbuf;
if (vcam_is_protected_dbuf(dbuf[p])) { dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_prot); goto out_unmap; }
get_dma_buf(dbuf[p]);
if (dbuf[p]->resv && dma_resv_wait_timeout_rcu(dbuf[p]->resv, true, false, msecs_to_jiffies(vcam_fence_ms > 0 ? vcam_fence_ms : 15)) <= 0) {
dma_buf_put(dbuf[p]); dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_fence); goto out_unmap;
}
dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
vaddr[p] = vcam_vmap_cached(dbuf[p]);
if (!vaddr[p]) { dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); dma_buf_put(dbuf[p]); dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_vmap); goto out_unmap; }
mvaddr[p] = vaddr[p];
}
if (!vaddr[p]) { atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_null); goto out_unmap; }
vaddr[p] += off;
}

if ((img_planes == 1 && plen[0] < (vcam_is_packed_or_rgb_fmt(pixfmt) ? (size_t)stride * dh : (size_t)stride * dh * 3 / 2)) ||
    (img_planes == 2 && (plen[0] < (size_t)stride * dh || plen[1] < (size_t)stride * (dh >> 1))) ||
    (img_planes == 3 && (plen[0] < (size_t)stride * dh || plen[1] < (size_t)(stride >> 1) * (dh >> 1) || plen[2] < (size_t)(stride >> 1) * (dh >> 1)))) {
atomic64_inc(&vcam_dq_skips); atomic64_inc(&vcam_sk_len); goto out_unmap;
}

if ((READ_ONCE(vcam_cflags) & VCAM_CF_FLASH_CPL) && !vcam_is_packed_or_rgb_fmt(pixfmt))
vcam_sample_phys_light(vaddr[0], (img_planes >= 2) ? vaddr[1] : (vaddr[0] + (size_t)stride * dh), dw, dh, stride);

t0 = ktime_get_ns();
if (vcam_is_packed_or_rgb_fmt(pixfmt) || pixfmt == V4L2_PIX_FMT_P010)
vcam_render_extra(s, vaddr[0], (img_planes >= 2) ? vaddr[1] : (vaddr[0] + (size_t)stride * dh), dw, dh, stride, pixfmt);
else if (img_planes == 1) {
u32 uvh = (pixfmt == V4L2_PIX_FMT_NV12N && plen[0] >= (size_t)stride * ALIGN(dh, 16) * 3 / 2) ? ALIGN(dh, 16) : dh;
vcam_render_nv(s, vaddr[0], vaddr[0] + (size_t)stride * uvh, NULL, dw, dh, stride, stride, 1, s->gen, fade, is_nv21, false);
} else if (img_planes == 2)
vcam_render_nv(s, vaddr[0], vaddr[1], NULL, dw, dh, stride, stride, 2, s->gen, fade, is_nv21, false);
else
vcam_render_nv(s, vaddr[0], vaddr[1], vaddr[2], dw, dh, stride, stride >> 1, 3, s->gen, fade, is_nv21, is_yv12);

for (p = 0; p < img_planes; p++) if (!vb->planes[p].bytesused) vb->planes[p].bytesused = vb->planes[p].length;
WRITE_ONCE(vcam_render_us, (ktime_get_ns() - t0) >> 10);
atomic64_inc(&vcam_dq_hits);
vcam_update_stream_gen(q, s->gen, true);
out_unmap:
for (p = 0; p < img_planes; p++) if (dbuf[p]) { dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); if (mvaddr[p]) vcam_vmap_release(dbuf[p], mvaddr[p]); dma_buf_put(dbuf[p]); }
atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static bool vcam_is_mcsc_vname(const char *s)
{
if (!s) return false;
return strstr(s, "M0") || strstr(s, "m0") || strstr(s, "M1") || strstr(s, "m1") ||
       strstr(s, "M2P") || strstr(s, "m2p") || strstr(s, "M3P") || strstr(s, "m3p") ||
       strstr(s, "M4P") || strstr(s, "m4p") || strstr(s, "M5P") || strstr(s, "m5p") ||
       strstr(s, "MCS") || strstr(s, "mcs");
}

static bool vcam_infer_dim_sizes(size_t p0, size_t p1, size_t p2, u32 np, u32 *ow, u32 *oh, u32 *ostride)
{
static const u32 al[] = { 16, 32, 64, 128 };
int i, a;
if (!p0) return false;
for (i = 0; i < ARRAY_SIZE(vcam_dims); i++) {
u32 w = vcam_dims[i].w, h = vcam_dims[i].h, ha = ALIGN(h, 16);
if (np == 1 || (vcam_allow_meta2p && np == 2 && p1 < (size_t)w * h / 2)) {
if (p0 == (size_t)w*h*3/2 || p0 == PAGE_ALIGN((size_t)w*h*3/2)) { *ow = w; *oh = h; *ostride = w; return true; }
for (a = 0; a < ARRAY_SIZE(al); a++) { u32 st = ALIGN(w, al[a]); if (p0 == (size_t)st*h*3/2 || p0 == (size_t)st*ha*3/2) { *ow = w; *oh = h; *ostride = st; return true; } }
} else {
if ((p0 == (size_t)w*h || p0 == PAGE_ALIGN((size_t)w*h)) && (!p1 || p1 >= (size_t)w*h/2)) { *ow = w; *oh = h; *ostride = w; return true; }
for (a = 0; a < ARRAY_SIZE(al); a++) { u32 st = ALIGN(w, al[a]); if (p0 == (size_t)st*h || p0 == (size_t)st*ha) { *ow = w; *oh = h; *ostride = st; return true; } }
}
}
if (np >= 2 && p0 >= 2073600 && p0 <= 2457600 && p1 >= 1036800 && p1 <= 1310720 && p2 < 65536) { *ow = 1920; *oh = 1080; *ostride = 1920; return true; }
if (vcam_allow_meta2p && p0 >= 3110400 && p0 <= 3686400 && (np == 1 || p1 < 1036800)) { *ow = 1920; *oh = 1080; *ostride = 1920; return true; }
if (vcam_allow_meta2p && p0 >= 345600 && p0 <= 491520 && (np == 1 || p1 < 115200)) { *ow = 640; *oh = 360; *ostride = 640; return true; }
return false;
}

void vcam_inj_dqbuf_dbufs(const char *vname, u32 vid, struct dma_buf **dbufs, const u32 *sizes, u32 num_planes)
{
int slot_idx; struct vcam_slot *s; u32 dw = 0, dh = 0, stride = 0, img_planes, p;
size_t p0, p1, p2, plen[3] = { 0, 0, 0 }; struct dma_buf *dbuf[3] = { NULL, NULL, NULL };
u8 *vaddr[3] = { NULL, NULL, NULL }; bool is_nv21; u64 t0;

if (!dbufs || !sizes || !num_planes || !atomic_read(&vcam_active) || atomic_read(&vcam_paused)) return;
if ((!vcam_force_fmt && !vcam_is_mcsc_vname(vname)) || !vcam_is_uid_allowed()) return;
if (in_atomic() || irqs_disabled()) { atomic64_inc(&vcam_sk_atomic); return; }
vcam_note_dq_cadence();

slot_idx = atomic_read(&vcam_active_slot);
if (slot_idx < 0 || slot_idx >= VCAM_SLOTS) return;
s = &vcam_slots[slot_idx];
atomic_inc(&s->readers); smp_mb__after_atomic();
if (!s->nv12 || !s->w || !s->h) { atomic_dec(&s->readers); return; }

p0 = sizes[0] ? (size_t)sizes[0] : (dbufs[0] ? dbufs[0]->size : 0);
p1 = (num_planes > 1) ? (sizes[1] ? (size_t)sizes[1] : (dbufs[1] ? dbufs[1]->size : 0)) : 0;
p2 = (num_planes > 2) ? (sizes[2] ? (size_t)sizes[2] : (dbufs[2] ? dbufs[2]->size : 0)) : 0;
if (!vcam_infer_dim_sizes(p0, p1, p2, num_planes, &dw, &dh, &stride)) { atomic64_inc(&vcam_dq_skips); atomic_dec(&s->readers); return; }

dw &= ~1U; dh &= ~1U; if (stride < dw) stride = dw;
img_planes = min_t(u32, num_planes, 3U);
if (img_planes == 3 && p2 < ((size_t)dw * dh) / 4) img_planes = 2;
if (img_planes == 2 && vcam_allow_meta2p && p1 < (size_t)stride * (dh >> 1) && p0 >= (size_t)stride * dh * 3 / 2) img_planes = 1;

for (p = 0; p < img_planes; p++) {
if (IS_ERR_OR_NULL(dbufs[p]) || vcam_is_protected_dbuf(dbufs[p])) { atomic64_inc(&vcam_dq_skips); goto out_unmap; }
dbuf[p] = dbufs[p]; get_dma_buf(dbuf[p]);
if (dbuf[p]->resv && dma_resv_wait_timeout_rcu(dbuf[p]->resv, true, false, msecs_to_jiffies(vcam_fence_ms > 0 ? vcam_fence_ms : 15)) <= 0) {
dma_buf_put(dbuf[p]); dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); goto out_unmap;
}
dma_buf_begin_cpu_access(dbuf[p], DMA_BIDIRECTIONAL);
vaddr[p] = vcam_vmap_cached(dbuf[p]);
if (!vaddr[p]) { dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); dma_buf_put(dbuf[p]); dbuf[p] = NULL; atomic64_inc(&vcam_dq_skips); goto out_unmap; }
plen[p] = dbuf[p]->size;
}
if (READ_ONCE(vcam_cflags) & VCAM_CF_FLASH_CPL)
vcam_sample_phys_light(vaddr[0], (img_planes >= 2) ? vaddr[1] : (vaddr[0] + (size_t)stride * dh), dw, dh, stride);

is_nv21 = !!(READ_ONCE(vcam_cflags) & VCAM_CF_NV21) ^ !!vcam_swap_uv;
t0 = ktime_get_ns();
if (img_planes == 1) {
u32 uvh = ((dh & 15) && p0 >= (size_t)stride * ALIGN(dh, 16) * 3 / 2 && plen[0] >= (size_t)stride * ALIGN(dh, 16) + (size_t)stride * (dh >> 1)) ? ALIGN(dh, 16) : dh;
if (plen[0] >= (size_t)stride * uvh + (size_t)stride * (dh >> 1))
vcam_render_nv(s, vaddr[0], vaddr[0] + (size_t)stride * uvh, NULL, dw, dh, stride, stride, 1, s->gen, 0, is_nv21, false);
} else if (img_planes == 2 && plen[0] >= (size_t)stride * dh && plen[1] >= (size_t)stride * (dh >> 1))
vcam_render_nv(s, vaddr[0], vaddr[1], NULL, dw, dh, stride, stride, 2, s->gen, 0, is_nv21, false);
else if (img_planes == 3 && plen[0] >= (size_t)stride * dh && plen[1] >= (size_t)(stride >> 1) * (dh >> 1))
vcam_render_nv(s, vaddr[0], vaddr[1], vaddr[2], dw, dh, stride, stride >> 1, 3, s->gen, 0, is_nv21, false);
WRITE_ONCE(vcam_render_us, (ktime_get_ns() - t0) >> 10);
atomic64_inc(&vcam_dq_hits);
out_unmap:
for (p = 0; p < img_planes; p++) if (dbuf[p]) { dma_buf_end_cpu_access(dbuf[p], DMA_BIDIRECTIONAL); if (vaddr[p]) vcam_vmap_release(dbuf[p], vaddr[p]); dma_buf_put(dbuf[p]); }
atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_dbufs);

static int vcam_open(struct inode *ino, struct file *f) { return uid_eq(current_euid(), GLOBAL_ROOT_UID) ? 0 : -ENOENT; }
static int vcam_mmap(struct file *f, struct vm_area_struct *vma)
{
if (!uid_eq(current_euid(), GLOBAL_ROOT_UID)) return -ENOENT;
if (!vcam_shm_base || vma->vm_pgoff != 0 || (vma->vm_end - vma->vm_start) > VCAM_MMAP_TOTAL) return -EINVAL;
return remap_vmalloc_range(vma, vcam_shm_base, 0);
}

static ssize_t vcam_read(struct file *f, char __user *buf, size_t cnt, loff_t *ppos)
{
char *kbuf; unsigned long flags; int len = 0, i, st_cnt = 0; ssize_t ret;
if (!uid_eq(current_euid(), GLOBAL_ROOT_UID)) return -ENOENT;
kbuf = kzalloc(2048, GFP_KERNEL); if (!kbuf) return -ENOMEM;
spin_lock_irqsave(&vcam_stm_lock, flags);
for (i = 0; i < VCAM_MAX_STREAMS; i++) if (vcam_streams[i].q && vcam_streams[i].active && !vcam_is_non_yuv_fmt(vcam_streams[i].pixfmt)) st_cnt++;
len += scnprintf(kbuf, 2048, "abi=%u active=%d paused=%d streams=%d burst=%d dq_fps=%u feed_fps=%u us=%llu hits=%lld skips=%lld zoom=%u cflags=0x%x flash=%d/%d/%d\n",
 VCAM_ABI_VER, atomic_read(&vcam_active), atomic_read(&vcam_paused), st_cnt, atomic_read(&vcam_burst_flag),
 READ_ONCE(vcam_dq_fps_val), READ_ONCE(vcam_fps_val), READ_ONCE(vcam_render_us),
 (long long)atomic64_read(&vcam_dq_hits), (long long)atomic64_read(&vcam_dq_skips),
 READ_ONCE(vcam_zoom_cur), READ_ONCE(vcam_cflags), atomic_read(&vcam_phys_dy), atomic_read(&vcam_phys_du), atomic_read(&vcam_phys_dv));
spin_unlock_irqrestore(&vcam_stm_lock, flags);
ret = simple_read_from_buffer(buf, cnt, ppos, kbuf, len); kfree(kbuf); return ret;
}

static void vcam_bump_feed_stats(u32 w, u32 h, u32 gen)
{
u64 now = ktime_get_ns();
WRITE_ONCE(vcam_last_feed_jiffies, jiffies); WRITE_ONCE(vcam_last_w, w); WRITE_ONCE(vcam_last_h, h); WRITE_ONCE(vcam_last_gen, gen);
if (!vcam_fps_t0) vcam_fps_t0 = now;
if (++vcam_fps_cnt && now - vcam_fps_t0 >= 1000000000ULL) { WRITE_ONCE(vcam_fps_val, vcam_fps_cnt); vcam_fps_cnt = 0; vcam_fps_t0 = now; }
if (READ_ONCE(vcam_watchdog_ms) > 0) mod_timer(&vcam_wd_timer, jiffies + msecs_to_jiffies(500));
}

static ssize_t vcam_write(struct file *f, const char __user *buf, size_t cnt, loff_t *ppos)
{
u32 magic;
if (!uid_eq(current_euid(), GLOBAL_ROOT_UID)) return -ENOENT;
if (cnt < sizeof(u32) || copy_from_user(&magic, buf, sizeof(u32))) return -EINVAL;

if (magic == VCAM_CTRL_MAGIC) {
struct vcam_ctrl_pkt c;
if (cnt < sizeof(c) || copy_from_user(&c, buf, sizeof(c))) return -EINVAL;
if (c.cmd == VCAM_CMD_KILL) {
int i; del_timer(&vcam_wd_timer);
atomic_set(&vcam_active, 0); atomic_set(&vcam_paused, 0); atomic_set(&vcam_active_slot, -1); atomic_set(&vcam_burst_flag, 0);
if (vcam_shm) WRITE_ONCE(vcam_shm->burst_detected, 0);
mutex_lock(&vcam_wr_mtx);
for (i = 0; i < VCAM_SLOTS; i++) if (vcam_slots[i].nv12 && !atomic_read(&vcam_slots[i].readers)) memzero_explicit(vcam_slots[i].nv12, vcam_slots[i].cap);
mutex_unlock(&vcam_wr_mtx);
} else if (c.cmd == VCAM_CMD_PAUSE) { atomic_set(&vcam_paused, c.reserved ? 1 : 0); WRITE_ONCE(vcam_last_feed_jiffies, jiffies); }
else if (c.cmd == VCAM_CMD_KEEPALIVE) { WRITE_ONCE(vcam_last_feed_jiffies, jiffies); }
else if (c.cmd == VCAM_CMD_DEBUG) { WRITE_ONCE(vcam_dbg, c.reserved); }
else if (c.cmd == VCAM_CMD_CTRL) {
if (c.zoom_q8 >= 128 && c.zoom_q8 <= 1024) { WRITE_ONCE(vcam_zoom_tgt, c.zoom_q8); WRITE_ONCE(vcam_zoom_cur, c.zoom_q8); }
WRITE_ONCE(vcam_pan_x, clamp_t(s32, c.pan_x_q8, -256, 256)); WRITE_ONCE(vcam_pan_y, clamp_t(s32, c.pan_y_q8, -256, 256));
WRITE_ONCE(vcam_bright, clamp_t(s32, c.bright, -64, 64)); WRITE_ONCE(vcam_cflags, c.cflags);
} else if (c.cmd == VCAM_CMD_COMMIT && vcam_shm && c.reserved < VCAM_SLOTS) {
u32 idx = c.reserved;
mutex_lock(&vcam_wr_mtx);
vcam_slots[idx].w = READ_ONCE(vcam_shm->slot_w[idx]) ? READ_ONCE(vcam_shm->slot_w[idx]) : 1920;
vcam_slots[idx].h = READ_ONCE(vcam_shm->slot_h[idx]) ? READ_ONCE(vcam_shm->slot_h[idx]) : 1080;
vcam_slots[idx].flags = READ_ONCE(vcam_shm->slot_flags[idx]); vcam_slots[idx].gen = READ_ONCE(vcam_shm->slot_gen[idx]);
vcam_slots[idx].has_pyramid = !!(vcam_slots[idx].flags & VCAM_F_HAS_PYR);
smp_wmb(); atomic_set(&vcam_active_slot, (int)idx); atomic_set(&vcam_active, 1); atomic_set(&vcam_paused, 0);
mutex_unlock(&vcam_wr_mtx);
vcam_bump_feed_stats(vcam_slots[idx].w, vcam_slots[idx].h, vcam_slots[idx].gen);
}
return (ssize_t)cnt;
}
if (magic == VCAM_PRNU_MAGIC || magic == VCAM_DSNU_MAGIC) {
struct vcam_cal_hdr ch; size_t sz; struct vcam_cal_map *nm, *old;
if (cnt < sizeof(ch) || copy_from_user(&ch, buf, sizeof(ch)) || !ch.w || !ch.h || ch.w > 4608 || ch.h > 4608) return -EINVAL;
sz = (size_t)ch.w * ch.h; if (cnt < sizeof(ch) + sz) return -EINVAL;
nm = kzalloc(sizeof(*nm), GFP_KERNEL); if (!nm) return -ENOMEM;
nm->data = vmalloc(sz); if (!nm->data) { kfree(nm); return -ENOMEM; }
if (copy_from_user(nm->data, buf + sizeof(ch), sz)) { vfree(nm->data); kfree(nm); return -EFAULT; }
nm->w = ch.w; nm->h = ch.h; nm->scale_q = ch.scale_q; nm->extra = ch.extra;
mutex_lock(&vcam_wr_mtx);
old = (magic == VCAM_PRNU_MAGIC) ? rcu_dereference_protected(vcam_prnu_map, lockdep_is_held(&vcam_wr_mtx)) : rcu_dereference_protected(vcam_dsnu_map, lockdep_is_held(&vcam_wr_mtx));
if (magic == VCAM_PRNU_MAGIC) rcu_assign_pointer(vcam_prnu_map, nm); else rcu_assign_pointer(vcam_dsnu_map, nm);
mutex_unlock(&vcam_wr_mtx);
if (old) call_rcu(&old->rcu, vcam_cal_free_rcu);
return (ssize_t)cnt;
}
if (magic == VCAM_FRAME_MAGIC || magic == VCAM_PYRAMID_MAGIC) {
struct vcam_frame_hdr h; size_t pay, pyr_extra = (magic == VCAM_PYRAMID_MAGIC) ? (VCAM_PYR_360W_SZ + VCAM_PYR_360N_SZ) : 0;
int cur, nxt, i; struct vcam_slot *s;
if (cnt < sizeof(h) || copy_from_user(&h, buf, sizeof(h))) return -EINVAL;
pay = (size_t)h.width * h.height * 3 / 2;
if (h.width < VCAM_MIN_DIM || h.height < VCAM_MIN_DIM || pay + pyr_extra > VCAM_SLOT_BYTES || cnt < sizeof(h) + pay + pyr_extra) return -EINVAL;
mutex_lock(&vcam_wr_mtx);
cur = atomic_read(&vcam_active_slot); nxt = (cur + 1) % VCAM_SLOTS;
for (i = 0; i < VCAM_SLOTS; i++) { int cand = (nxt + i) % VCAM_SLOTS; if (cand != cur && !atomic_read(&vcam_slots[cand].readers)) { nxt = cand; break; } }
s = &vcam_slots[nxt];
if (!s->nv12 || s->cap < pay + pyr_extra || copy_from_user(s->nv12, buf + sizeof(h), pay + pyr_extra)) { mutex_unlock(&vcam_wr_mtx); return -EFAULT; }
s->w = h.width; s->h = h.height; s->flags = h.flags; s->gen = h.stream_gen;
s->has_pyramid = (magic == VCAM_PYRAMID_MAGIC) || !!(h.flags & VCAM_F_HAS_PYR);
smp_wmb(); atomic_set(&vcam_active_slot, nxt); atomic_set(&vcam_active, 1); atomic_set(&vcam_paused, 0);
mutex_unlock(&vcam_wr_mtx);
vcam_bump_feed_stats(h.width, h.height, h.stream_gen);
return (ssize_t)cnt;
}
return -EINVAL;
}

static __poll_t vcam_poll(struct file *f, poll_table *wait)
{
unsigned long cur = (unsigned long)atomic_read(&vcam_req_seq) + 1UL; __poll_t mask = 0;
poll_wait(f, &vcam_waitq, wait);
if ((unsigned long)f->private_data != cur) { f->private_data = (void *)cur; mask |= EPOLLIN | EPOLLRDNORM; if (atomic_read(&vcam_burst_flag)) mask |= EPOLLPRI; }
return mask;
}
static const struct file_operations vcam_fops = { .poll = vcam_poll, .owner = THIS_MODULE, .open = vcam_open, .read = vcam_read, .write = vcam_write, .mmap = vcam_mmap, .llseek = noop_llseek };
static struct miscdevice vcam_misc = { .minor = MISC_DYNAMIC_MINOR, .name = "vcam_inj", .fops = &vcam_fops, .mode = 0600 };


/* === v5.5.5+ Kernel Sensorhub (IMU/Prox) Override === */
void vcam_inj_override_sensor(int type, char *buf, int data_len);
void vcam_inj_override_sensor(int type, char *buf, int data_len)
{
	if (!buf || data_len <= 0 || !vcam_shm || !vcam_inj_is_active())
		return;
	if (!READ_ONCE(vcam_shm->reserved[0]))
		return;

	/* SENSOR_TYPE_ACCELEROMETER = 1, SENSOR_TYPE_GYROSCOPE = 4 */
	if ((type == 1 || type == 4) && data_len >= 6) {
		int off = (type == 1) ? 1 : 4;
		s16 *v16 = (s16 *)buf;

		v16[0] = (s16)READ_ONCE(vcam_shm->reserved[off]);
		v16[1] = (s16)READ_ONCE(vcam_shm->reserved[off + 1]);
		v16[2] = (s16)READ_ONCE(vcam_shm->reserved[off + 2]);
	} else if (type == 8 && data_len >= 1) {
		/* SENSOR_TYPE_PROXIMITY = 8: clamp to FAR (0) */
		buf[0] = 0;
	}
}
EXPORT_SYMBOL_GPL(vcam_inj_override_sensor);

static int __init vcam_inj_init(void)
{
int ret, i;
vcam_shm_base = vmalloc_user(VCAM_MMAP_TOTAL);
if (!vcam_shm_base) return -ENOMEM;
vcam_shm = (struct vcam_shm_hdr *)vcam_shm_base;
vcam_shm->magic = VCAM_MMAP_MAGIC; vcam_shm->abi_ver = VCAM_ABI_VER; vcam_shm->slot_stride = VCAM_SLOT_BYTES;
for (i = 0; i < VCAM_SLOTS; i++) {
u8 *base = vcam_shm_base + PAGE_SIZE + ((size_t)i * VCAM_SLOT_BYTES);
vcam_slots[i].nv12 = base; vcam_slots[i].pyr_640 = base + VCAM_PYR_1080_SZ;
vcam_slots[i].pyr_480 = base + VCAM_PYR_1080_SZ + VCAM_PYR_360W_SZ; vcam_slots[i].cap = VCAM_SLOT_BYTES;
}
ret = misc_register(&vcam_misc);
if (ret) { vfree(vcam_shm_base); vcam_shm_base = NULL; vcam_shm = NULL; return ret; }
register_pm_notifier(&vcam_pm_nb);
atomic_set(&vcam_ready, 1);
return 0;
}
late_initcall(vcam_inj_init);
