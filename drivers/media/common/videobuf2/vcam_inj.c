#include <linux/slab.h>
#include <linux/rcupdate.h>
// SPDX-License-Identifier: GPL-2.0
/*
 * vcam_inj v5 - Exynos 1280 V4L2/VB2 virtual camera engine (0-byte boot)
 * Capture-only guard, DMA-BUF coherency, NV12/NV21/I420, 0.75x-4.0x zoom,
 * live pan/mirror/brightness/sharp, 6-frame blend, PRNU v3+, 50Hz band,
 * 64-byte stride sanitizer, 60s idle reclaim, vcam_read telemetry & KILL.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>
#include "vcam_inj.h"

#define VCAM_CTRL_MAGIC  0x56434D32U
#define VCAM_FRAME_MAGIC 0x56434635U
#define VCAM_CMD_CTRL    1U
#define VCAM_CMD_KILL    2U
#define VCAM_CMD_DEBUG   3U

#define VCAM_F_STATIC    (1U << 0)
#define VCAM_F_BT709     (1U << 1)
#define VCAM_F_AMBIENT   (1U << 2)
#define VCAM_F_NV21      (1U << 3)

#define VCAM_CF_HFLIP    (1U << 0)
#define VCAM_CF_VIGNETTE (1U << 1)
#define VCAM_CF_BAND50   (1U << 2)
#define VCAM_CF_SHARP    (1U << 3)
#define VCAM_CF_NV21     (1U << 4)

#define VCAM_SLOTS       3
#define VCAM_MAX_DIM     2560U
#define VCAM_MIN_DIM     64U

struct vcam_ctrl_pkt {
    u32 magic, cmd, zoom_q8;
    s32 pan_x_q8, pan_y_q8, bright;
    u32 cflags, reserved;
} __packed;

struct vcam_frame_hdr {
    u32 magic, width, height, flags, stream_gen, reserved[3];
} __packed;

struct vcam_slot {
    u8 *nv12;
    size_t cap;
    u32 w, h, flags, gen;
    atomic_t readers;
};

struct vcam_dim { u32 w, h; };
static const struct vcam_dim vcam_dims[] = {
    {4128,3096}, {4128,2322}, {4000,3000}, {1080,2400}, {1080,1440}, {720,960},
	{2560,1440}, {1920,1080}, {1600,1200}, {1440,1080}, {1280,960},
    {1280,720},  {1080,1920}, {1080,1080}, {960,720},   {720,1280},
    {720,720},   {720,480},   {640,480},   {480,640},   {512,384}, {320,240},
};

static struct vcam_slot vcam_slots[VCAM_SLOTS];
static DEFINE_MUTEX(vcam_wr_mtx);
static atomic_t vcam_ready = ATOMIC_INIT(0);
static atomic_t vcam_active = ATOMIC_INIT(0);
static atomic_t vcam_active_slot = ATOMIC_INIT(-1);
static atomic_t vcam_fade = ATOMIC_INIT(0);
static atomic64_t vcam_dq_hits = ATOMIC64_INIT(0);

static u32 vcam_zoom_tgt = 256, vcam_zoom_cur = 256, vcam_cflags = 0, vcam_dbg = 0;
static s32 vcam_pan_x = 0, vcam_pan_y = 0, vcam_bright = 0;
static u32 vcam_last_w = 0, vcam_last_h = 0, vcam_last_gen = 0;
static u64 vcam_last_ts = 0, vcam_fps_t0 = 0;
static u32 vcam_fps_cnt = 0, vcam_fps_val = 0;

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
    x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU;
    return x ^ (x >> 16);
}


/* VCAM_V52_PRNU_ENGINE: RCU-safe real A33 PRNU/DSNU loader & Q8 CMOS shot-noise */
#define VCAM_PRNU_MAGIC 0x554E5250U
#define VCAM_DSNU_MAGIC 0x554E5344U

struct vcam_cal_hdr {
	u32 magic;
	u16 w;
	u16 h;
	u32 scale_q;
	u32 extra;
} __packed;

struct vcam_cal_map {
	u32 w;
	u32 h;
	u32 scale_q;
	u32 extra;
	s8 *data;
};

static struct vcam_cal_map __rcu *vcam_prnu_map;
static struct vcam_cal_map __rcu *vcam_dsnu_map;
static u32 vcam_prnu_gain = 128U; /* 128 = 1.0x true measured A33 silicon PRNU */
static atomic64_t vcam_skip_cnt = ATOMIC64_INIT(0);

static inline s32 vcam_shot_noise_q8(s32 y, u32 x, u32 y_pos, u32 fno)
{
	u32 h1 = vcam_hash(x ^ (y_pos << 11) ^ fno);
	s32 tri = (s32)(h1 & 15U) + (s32)((h1 >> 4) & 15U) - 15;
	s32 amp = 8 + (clamp_t(s32, y, 0, 255) >> 4);
	return tri * amp;
}

static bool vcam_infer_dim(struct vb2_buffer *vb, u32 *ow, u32 *oh, u32 *ostride)
{
    u32 sz0 = vb->planes[0].bytesused ? vb->planes[0].bytesused : vb->planes[0].length;
    u32 i;
	for (i = 0; i < ARRAY_SIZE(vcam_dims); i++) {
		u32 w = vcam_dims[i].w, h = vcam_dims[i].h;
		u32 sw[2] = { w, ALIGN(w, 64) };
		u32 sh[3] = { h, ALIGN(h, 16), ALIGN(h, 32) };
		int wi, hi;
		for (wi = 0; wi < 2; wi++) {
			for (hi = 0; hi < 3; hi++) {
				u32 need = (vb->num_planes == 1) ?
					(sw[wi] * sh[hi] * 3 / 2) : (sw[wi] * sh[hi]);
				if (sz0 == need || sz0 == PAGE_ALIGN(need)) {
					*ow = w; *oh = sh[hi]; *ostride = sw[wi];
					return true;
				}
			}
		}
	}
	atomic64_inc(&vcam_skip_cnt);
	return false;
}

static bool vcam_planes_fit(struct vb2_buffer *vb, u32 dh, u32 stride, u32 n)
{
    size_t y_need = (size_t)stride * dh;
    if (n == 1)
        return vb->planes[0].length >= vb->planes[0].data_offset + y_need + (y_need >> 1);
    if (vb->planes[0].length < vb->planes[0].data_offset + y_need)
        return false;
    if (n == 2)
        return vb->planes[1].length >= vb->planes[1].data_offset + (y_need >> 1);
    return (vb->planes[1].length >= vb->planes[1].data_offset + (y_need >> 2)) &&
           (vb->planes[2].length >= vb->planes[2].data_offset + (y_need >> 2));
}

static void vcam_render_nv(const struct vcam_slot *s, u8 *dy, u8 *duv, u8 *dv,
                           u32 dw, u32 dh, u32 stride, u32 nplanes, u32 fno, u32 fade)
{
    u32 sw = s->w, sh = s->h, cf = READ_ONCE(vcam_cflags);
    u32 zt = clamp_t(u32, READ_ONCE(vcam_zoom_tgt), 192U, 1024U);
    u32 zc = (READ_ONCE(vcam_zoom_cur) * 3U + zt + 2U) >> 2;
    s32 px = READ_ONCE(vcam_pan_x), py = READ_ONCE(vcam_pan_y), br = READ_ONCE(vcam_bright);
    const u8 *sy = s->nv12, *suv = s->nv12 + (size_t)sw * sh;
    bool hflip = !!(cf & VCAM_CF_HFLIP), amb = !!(s->flags & VCAM_F_AMBIENT);
    bool nv21 = !!((s->flags & VCAM_F_NV21) || (cf & VCAM_CF_NV21));
    bool vig = !!(cf & VCAM_CF_VIGNETTE), band50 = !!(cf & VCAM_CF_BAND50);
    bool sharp = !!((cf & VCAM_CF_SHARP) || zc > 384U);
    u32 y, x, vw, vh;
    s32 ox, oy, dx_d = 0, dy_d = 0;
	const struct vcam_cal_map *pmap = NULL, *dmap = NULL;
	u32 p_gain = clamp_t(u32, READ_ONCE(vcam_prnu_gain), 0U, 256U);
	u32 px_step = 0, dx_step = 0, vig_k = 8U;
	s32 p_mul = 0;

    WRITE_ONCE(vcam_zoom_cur, zc);
    vw = clamp_t(u32, (sw * 256U) / zc, 32U, sw * 2U);
    vh = clamp_t(u32, (sh * 256U) / zc, 32U, sh * 2U);
    if (amb && zc >= 264U) {
        dx_d = (s32)((vcam_hash(fno >> 2) & 3U) - 1U);
        dy_d = (s32)((vcam_hash((fno >> 2) + 17U) & 3U) - 1U);
    }
    ox = ((s32)sw - (s32)vw) / 2 + ((px * (s32)sw) >> 10) + dx_d;
    oy = ((s32)sh - (s32)vh) / 2 + ((py * (s32)sh) >> 10) + dy_d;

    rcu_read_lock();
	pmap = rcu_dereference(vcam_prnu_map);
	dmap = rcu_dereference(vcam_dsnu_map);
	if (pmap && pmap->data && pmap->w && pmap->h && dw) {
		px_step = (pmap->w << 16) / dw;
		p_mul = (s32)(((s64)pmap->scale_q * (s64)p_gain) >> 7);
		if (pmap->extra)
			vig_k = clamp_t(u32, pmap->extra / 100U, 4U, 24U);
	} else {
		pmap = NULL;
	}
	if (dmap && dmap->data && dmap->w && dmap->h && dw) {
		dx_step = (dmap->w << 16) / dw;
	} else {
		dmap = NULL;
	}
	for (y = 0; y < dh; y++) {
        s32 sy_i = oy + (s32)((y * vh) / dh);
        bool oob_y = (sy_i < 0 || sy_i >= (s32)sh);
        u32 cy = clamp_t(s32, sy_i, 0, (s32)sh - 1);
        u8 *row = dy + (size_t)y * stride;
        s32 b50 = (band50 && ((y + fno * 5U) & 31U) < 16U) ? 1 : 0;
		const s8 *prow = NULL, *drow = NULL;
		u32 px_acc = 0, dx_acc = 0;
		if (pmap) {
			u32 py_c = (y * pmap->h) / dh;
			if (py_c >= pmap->h)
				py_c = pmap->h - 1U;
			prow = pmap->data + (size_t)py_c * pmap->w;
		}
		if (dmap) {
			u32 dy_c = (y * dmap->h) / dh;
			if (dy_c >= dmap->h)
				dy_c = dmap->h - 1U;
			drow = dmap->data + (size_t)dy_c * dmap->w;
		}
        for (x = 0; x < dw; x++) {
            u32 dx = hflip ? (dw - 1U - x) : x;
            s32 sx_i = ox + (s32)((dx * vw) / dw);
            bool oob = oob_y || (sx_i < 0 || sx_i >= (s32)sw);
            u32 cx = clamp_t(s32, sx_i, 0, (s32)sw - 1);
            s32 val = sy[(size_t)cy * sw + cx];
            if (oob) {
                val = (val >> 3) + (s32)(vcam_hash(x * 7U ^ y * 13U ^ fno) & 3U);
            } else {
                if (sharp && cx > 0 && cx + 1U < sw) {
                    s32 avg = (sy[(size_t)cy * sw + cx - 1U] + sy[(size_t)cy * sw + cx + 1U]) >> 1;
                    val += (val - avg) >> 2;
                }
                /* Real PRNU/DSNU + Poisson shot noise applied in Q8 below */
                if (vig) {
                    u32 rx = (x > dw / 2) ? (x - dw / 2) : (dw / 2 - x);
                    u32 ry = (y > dh / 2) ? (y - dh / 2) : (dh / 2 - y);
                    val -= (s32)(((rx * vig_k) / dw + (ry * vig_k) / dh) >> 1);
                }
                val += br + b50;
            }
            if (fade) val = (val * (7 - (s32)fade) + row[x] * (s32)fade) / 7;
            {
				s32 val_q8 = val << 8;
				if (prow) {
					s32 p_i8 = (s32)prow[px_acc >> 16];
					val_q8 += (s32)(((s64)val * (s64)p_i8 * (s64)p_mul) >> 16);
					px_acc += px_step;
				}
				if (drow) {
					s32 d_i8 = (s32)drow[dx_acc >> 16];
					val_q8 += (d_i8 * (s32)dmap->scale_q) >> 8;
					dx_acc += dx_step;
				}
				if (amb || prow)
					val_q8 += vcam_shot_noise_q8(val, x, y, fno);
				val = (val_q8 + 128) >> 8;
			}
			row[x] = (u8)clamp_t(s32, val, 16, 235);
        }
        if (stride > dw) memset(row + dw, row[dw - 1U], stride - dw);
    }
    rcu_read_unlock();
	if (duv) {
        u32 ch = dh >> 1, cw = dw >> 1, us = (nplanes == 3) ? (stride >> 1) : stride;
        for (y = 0; y < ch; y++) {
            s32 sy_i = oy + (s32)(((y * 2U) * vh) / dh);
            bool oob_y = (sy_i < 0 || sy_i >= (s32)sh);
            u32 cy = (u32)clamp_t(s32, sy_i, 0, (s32)sh - 1) >> 1;
            u8 *urow = duv + (size_t)y * us;
            u8 *vrow = dv ? (dv + (size_t)y * us) : NULL;
            for (x = 0; x < cw; x++) {
                u32 dx = hflip ? (cw - 1U - x) : x;
                s32 sx_i = ox + (s32)(((dx * 2U) * vw) / dw);
                bool oob = oob_y || (sx_i < 0 || sx_i >= (s32)sw);
                u32 cx = (u32)clamp_t(s32, sx_i, 0, (s32)sw - 1) >> 1;
                u8 u = oob ? 128 : suv[((size_t)cy * (sw >> 1) + cx) * 2U];
                u8 v = oob ? 128 : suv[((size_t)cy * (sw >> 1) + cx) * 2U + 1U];
                if (!oob && amb) {
				u32 ch_h = vcam_hash(x ^ (y << 11) ^ fno ^ 0x5A5AU);
				s32 du = (s32)(ch_h & 3U) - 1;
				s32 dv_n = (s32)((ch_h >> 2) & 3U) - 1;
				if (du == 2)
					du = 0;
				if (dv_n == 2)
					dv_n = 0;
				u = (u8)clamp_t(s32, (s32)u + du, 16, 240);
				v = (u8)clamp_t(s32, (s32)v + dv_n, 16, 240);
			}
			if (nplanes == 3 && vrow) {
                    urow[x] = nv21 ? v : u; vrow[x] = nv21 ? u : v;
                } else {
                    urow[x * 2U] = nv21 ? v : u; urow[x * 2U + 1U] = nv21 ? u : v;
                }
            }
            if (nplanes == 3 && vrow && us > cw) {
                memset(urow + cw, 128, us - cw); memset(vrow + cw, 128, us - cw);
            } else if (nplanes != 3 && us > dw) {
                memset(urow + dw, 128, us - dw);
            }
        }
    }
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb)
{
    int idx;
    struct vcam_slot *s;
    u32 dw = 0, dh = 0, stride = 0, p, n, fade;
    void *va[3] = {NULL, NULL, NULL};
    struct dma_buf *db[3] = {NULL, NULL, NULL};
    bool mapped[3] = {false, false, false}, cpu_acc[3] = {false, false, false};
    u64 now;

    if (!atomic_read(&vcam_ready) || !atomic_read(&vcam_active)) return;
    if (!vb || !vb->vb2_queue) return;
    if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
        vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) return;
    if (vb->num_planes == 0 || vb->num_planes > VB2_MAX_PLANES) return;
    if (!vcam_infer_dim(vb, &dw, &dh, &stride)) return;
    n = min_t(u32, vb->num_planes, 3U);
    if (!vcam_planes_fit(vb, dh, stride, n)) return;

    idx = atomic_read(&vcam_active_slot);
    if (idx < 0 || idx >= VCAM_SLOTS) return;
    s = &vcam_slots[idx];
    atomic_inc(&s->readers);
    smp_mb__after_atomic();
    if (!READ_ONCE(s->nv12) || !READ_ONCE(s->w) || !atomic_read(&vcam_active)) {
        atomic_dec(&s->readers);
        return;
    }
    for (p = 0; p < n; p++) {
        va[p] = vb2_plane_vaddr(vb, p);
        db[p] = vb->planes[p].dbuf;
        if (!va[p] && db[p]) {
            va[p] = dma_buf_vmap(db[p]);
            if (IS_ERR_OR_NULL(va[p])) { va[p] = NULL; goto out_unmap; }
            mapped[p] = true;
        }
        if (!va[p]) goto out_unmap;
        if (db[p] && dma_buf_begin_cpu_access(db[p], DMA_BIDIRECTIONAL) == 0)
            cpu_acc[p] = true;
    }
    if (s->gen != READ_ONCE(vcam_last_gen)) {
        WRITE_ONCE(vcam_last_gen, s->gen);
        atomic_set(&vcam_fade, 6);
    } else {
        atomic_dec_if_positive(&vcam_fade);
    }
    fade = (u32)clamp_t(int, atomic_read(&vcam_fade), 0, 6);
    {
        u8 *dy = (u8 *)va[0] + vb->planes[0].data_offset;
        u8 *duv = (n == 1) ? (dy + (size_t)stride * dh) : ((u8 *)va[1] + vb->planes[1].data_offset);
        u8 *dv = (n == 3) ? ((u8 *)va[2] + vb->planes[2].data_offset) : NULL;
        u64 hits = (u64)atomic64_inc_return(&vcam_dq_hits);
        vcam_render_nv(s, dy, duv, dv, dw, dh, stride, n, (u32)hits, fade);
        WRITE_ONCE(vcam_last_w, dw); WRITE_ONCE(vcam_last_h, dh);
        now = ktime_get_boottime_ns();
        if (vcam_last_ts && now < vcam_last_ts + 33000000ULL)
            vb->timestamp = vcam_last_ts + 33333333ULL + (vcam_hash((u32)hits) & 0x1FFFFU);
        else
            vb->timestamp = now;
        vcam_last_ts = vb->timestamp;
        vcam_fps_cnt++;
        if (!vcam_fps_t0) vcam_fps_t0 = now;
        else if (now - vcam_fps_t0 >= 1000000000ULL) {
            WRITE_ONCE(vcam_fps_val, vcam_fps_cnt);
            vcam_fps_cnt = 0; vcam_fps_t0 = now;
        }
    }
out_unmap:
    for (p = 0; p < n; p++) {
        if (cpu_acc[p] && db[p]) dma_buf_end_cpu_access(db[p], DMA_BIDIRECTIONAL);
        if (mapped[p] && db[p]) dma_buf_vunmap(db[p], va[p]);
    }
    atomic_dec(&s->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_read(struct file *f, char __user *buf, size_t cnt, loff_t *ppos)
{
    char tmp[224];
    int len = scnprintf(tmp, sizeof(tmp),
        "active=%d hits=%llu fps=%u zoom_q8=%u pan_x=%d pan_y=%d bright=%d cflags=0x%x w=%u h=%u\n",
        atomic_read(&vcam_active), (unsigned long long)atomic64_read(&vcam_dq_hits),
        READ_ONCE(vcam_fps_val), READ_ONCE(vcam_zoom_cur), READ_ONCE(vcam_pan_x),
        READ_ONCE(vcam_pan_y), READ_ONCE(vcam_bright), READ_ONCE(vcam_cflags),
        READ_ONCE(vcam_last_w), READ_ONCE(vcam_last_h));
    return simple_read_from_buffer(buf, cnt, ppos, tmp, len);
}

static ssize_t vcam_write(struct file *f, const char __user *buf, size_t cnt, loff_t *ppos)
{
    u32 magic = 0;
    if (cnt < sizeof(u32)) return -EINVAL;
    if (copy_from_user(&magic, buf, sizeof(u32))) return -EFAULT;
    if ((magic == VCAM_PRNU_MAGIC || magic == VCAM_DSNU_MAGIC) && cnt >= sizeof(struct vcam_cal_hdr)) {
		struct vcam_cal_hdr ch;
		struct vcam_cal_map *nm, *old;
		size_t sz;
		if (copy_from_user(&ch, buf, sizeof(ch)))
			return -EFAULT;
		if (ch.w < 64 || ch.w > 4096 || ch.h < 64 || ch.h > 4096)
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
		nm->w = ch.w;
		nm->h = ch.h;
		nm->scale_q = ch.scale_q;
		nm->extra = ch.extra;
		mutex_lock(&vcam_wr_mtx);
		if (magic == VCAM_PRNU_MAGIC) {
			old = rcu_dereference_protected(vcam_prnu_map, mutex_is_locked(&vcam_wr_mtx));
			rcu_assign_pointer(vcam_prnu_map, nm);
		} else {
			old = rcu_dereference_protected(vcam_dsnu_map, mutex_is_locked(&vcam_wr_mtx));
			rcu_assign_pointer(vcam_dsnu_map, nm);
		}
		mutex_unlock(&vcam_wr_mtx);
		if (old) {
			synchronize_rcu();
			vfree(old->data);
			kfree(old);
		}
		return (ssize_t)cnt;
	}
	if (magic == VCAM_CTRL_MAGIC && cnt >= sizeof(struct vcam_ctrl_pkt)) {
        struct vcam_ctrl_pkt c;
        if (copy_from_user(&c, buf, sizeof(c))) return -EFAULT;
        if (c.cmd == VCAM_CMD_KILL) {
            atomic_set(&vcam_active, 0);
            WRITE_ONCE(vcam_zoom_tgt, 256); WRITE_ONCE(vcam_zoom_cur, 256);
            schedule_delayed_work(&vcam_reclaim_wk, msecs_to_jiffies(60000));
        } else if (c.cmd == VCAM_CMD_DEBUG) {
            WRITE_ONCE(vcam_dbg, c.reserved & 1U);
        } else if (c.cmd == VCAM_CMD_CTRL) {
            WRITE_ONCE(vcam_zoom_tgt, clamp_t(u32, c.zoom_q8, 192U, 1024U));
            WRITE_ONCE(vcam_pan_x, clamp_t(s32, c.pan_x_q8, -256, 256));
            WRITE_ONCE(vcam_pan_y, clamp_t(s32, c.pan_y_q8, -256, 256));
            WRITE_ONCE(vcam_bright, clamp_t(s32, c.bright, -64, 64));
            WRITE_ONCE(vcam_cflags, c.cflags);
        }
        return (ssize_t)cnt;
    }
    if (magic == VCAM_FRAME_MAGIC && cnt >= sizeof(struct vcam_frame_hdr)) {
        struct vcam_frame_hdr h;
        size_t pay;
        int cur, nxt = -1, i;
        struct vcam_slot *s;
        if (copy_from_user(&h, buf, sizeof(h))) return -EFAULT;
        if (!h.width || !h.height) {
            atomic_set(&vcam_active, 0);
            schedule_delayed_work(&vcam_reclaim_wk, msecs_to_jiffies(60000));
            return (ssize_t)cnt;
        }
        if (h.width < VCAM_MIN_DIM || h.width > VCAM_MAX_DIM ||
            h.height < VCAM_MIN_DIM || h.height > VCAM_MAX_DIM || (h.width & 1U) || (h.height & 1U))
            return -EINVAL;
        pay = (size_t)h.width * h.height * 3 / 2;
        if (cnt < sizeof(h) + pay) return -EINVAL;
        mutex_lock(&vcam_wr_mtx);
        cancel_delayed_work(&vcam_reclaim_wk);
        cur = atomic_read(&vcam_active_slot);
        for (i = 0; i < VCAM_SLOTS; i++) {
            if (i != cur && !atomic_read(&vcam_slots[i].readers)) { nxt = i; break; }
        }
        if (nxt < 0) { mutex_unlock(&vcam_wr_mtx); return -EBUSY; }
        s = &vcam_slots[nxt];
        if (s->cap < pay) {
            u8 *nb = vmalloc(pay);
            if (!nb) { mutex_unlock(&vcam_wr_mtx); return -ENOMEM; }
            vfree(s->nv12); s->nv12 = nb; s->cap = pay;
        }
        if (copy_from_user(s->nv12, buf + sizeof(h), pay)) {
            mutex_unlock(&vcam_wr_mtx); return -EFAULT;
        }
        s->w = h.width; s->h = h.height; s->flags = h.flags; s->gen = h.stream_gen;
        smp_wmb();
        atomic_set(&vcam_active_slot, nxt);
        atomic_set(&vcam_active, 1);
        mutex_unlock(&vcam_wr_mtx);
        if (READ_ONCE(vcam_dbg)) pr_info("vcam_inj: frame %ux%u gen=%u\n", h.width, h.height, h.stream_gen);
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
    .owner = THIS_MODULE, .read = vcam_read, .write = vcam_write,
    .release = vcam_release, .llseek = noop_llseek,
};
static struct miscdevice vcam_misc = {
    .minor = MISC_DYNAMIC_MINOR, .name = "vcam_inj", .fops = &vcam_fops, .mode = 0660,
};

static int __init vcam_inj_init(void)
{
    int ret = misc_register(&vcam_misc);
    if (!ret) atomic_set(&vcam_ready, 1);
    return ret;
}
late_initcall(vcam_inj_init);
