// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/atomic.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/dma-buf.h>
/* legacy dma_buf_vmap */
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <linux/ratelimit.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define VCAM_MAGIC              0x5643414DU
#define VCAM_SALT_REAR          0xA336E510U
#define VCAM_SALT_FRONT         0xA336F091U
#define VCAM_MAX_W              1920U
#define VCAM_MAX_H              1080U
#define VCAM_MAX_NV12_BYTES     (VCAM_MAX_W * VCAM_MAX_H * 3U / 2U)
#define VCAM_MAX_RGBA_BYTES     (VCAM_MAX_W * VCAM_MAX_H * 4U)
#define VCAM_NUM_SLOTS          3
#define VCAM_FMT_NV12           0U
#define VCAM_FMT_RGB24          1U
#define VCAM_FMT_RGBA32         2U
#define VCAM_FLAG_MIRROR_X      (1U << 0)
#define VCAM_FLAG_SWAP_UV       (1U << 1)
#define VCAM_FLAG_ROT90         (1U << 2)
#define VCAM_FLAG_ROT180        (1U << 3)
#define VCAM_FLAG_ROT270        (1U << 4)
#define VCAM_FLAG_HOLD_STATIC   (1U << 5)
#define VCAM_FLAG_CROP_FILL     (1U << 6)
#define VCAM_FLAG_AUTO_ORIENT   (1U << 7)
#define VCAM_FLAG_STATIC_IMAGE  (1U << 8)
#define VCAM_FLAG_AF_PULSE      (1U << 9)
#define VCAM_FLAG_FADE_TRANS    (1U << 10)
#define VCAM_FLAG_AMBIENT_CPL   (1U << 11)

struct vcam_hdr { __u32 magic, width, height, fmt, stream_gen, flags; };
struct vcam_slot { u8 *buf; u32 width, height, flags, stream_gen; atomic_t readers; };

static struct vcam_slot vcam_slots[VCAM_NUM_SLOTS];
static DEFINE_MUTEX(vcam_write_lock);
static u8 *vcam_rgb_scratch;
static int vcam_active_slot, vcam_active;
static unsigned long vcam_last_jiffies;
static atomic_t vcam_frame_seq = ATOMIC_INIT(0);
static atomic_t vcam_fade_rem = ATOMIC_INIT(0);
static atomic_t vcam_af_rem = ATOMIC_INIT(0);
static u32 vcam_prev_gen;

static u8 vcam_sqrt_lut[256];
static u8 vcam_crf_lut[256];
static s8 vcam_col_fpn[2][1920];
static s8 vcam_row_fpn[2][1080];
static u16 vcam_warm_x[2][8], vcam_warm_y[2][8];

static const s16 vcam_sin64[64] = {
   0,  25,  50,  74,  98, 121, 142, 162, 181, 198, 213, 226, 237, 245, 251, 255,
 256, 255, 251, 245, 237, 226, 213, 198, 181, 162, 142, 121,  98,  74,  50,  25,
   0, -25, -50, -74, -98,-121,-142,-162,-181,-198,-213,-226,-237,-245,-251,-255,
-256,-255,-251,-245,-237,-226,-213,-198,-181,-162,-142,-121, -98, -74, -50, -25
};

static inline u8 vcam_clamp_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : (u8)v); }
static inline int vcam_shr_sym(int v, int s) { return v >= 0 ? (v >> s) : -((-v) >> s); }
static inline u32 vcam_hash32(u32 x) {
x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; return x ^ (x >> 16);
}
static inline int vcam_gauss32(u32 h) {
return (int)(h & 3U) + (int)((h >> 2) & 3U) + (int)((h >> 4) & 3U) + (int)((h >> 6) & 3U) - 6;
}
static inline int vcam_zmean1(u32 h) { return (int)(h & 1U) - (int)((h >> 1) & 1U); }

static void vcam_init_prnu(void) {
int i, c;
u32 r, salt, h;
for (i = 0; i < 256; i++) {
r = 0;
while ((r + 1U) * (r + 1U) <= (u32)i * 16U) r++;
vcam_sqrt_lut[i] = (u8)r;
if (i < 8) vcam_crf_lut[i] = 0;
else if (i > 235) vcam_crf_lut[i] = (u8)((255 - i) * 3);
else vcam_crf_lut[i] = (u8)min_t(u32, 255U, ((u32)i * (260U - (u32)i)) / 100U);
}
for (c = 0; c < 2; c++) {
salt = c ? VCAM_SALT_FRONT : VCAM_SALT_REAR;
for (i = 0; i < 1920; i++) {
h = vcam_hash32((u32)i ^ salt ^ 0xC01F9001U);
vcam_col_fpn[c][i] = ((h & 3U) == 0U) ? (s8)vcam_zmean1(h >> 2) : 0;
}
for (i = 0; i < 1080; i++) {
h = vcam_hash32((u32)i ^ salt ^ 0xB07F9002U);
vcam_row_fpn[c][i] = ((h & 7U) == 0U) ? (s8)vcam_zmean1(h >> 3) : 0;
}
for (i = 0; i < 8; i++) {
h = vcam_hash32((u32)i ^ salt ^ 0xD3F3C700U);
vcam_warm_x[c][i] = (u16)(64U + ((h & 0x3FFU) * 7U >> 3));
vcam_warm_y[c][i] = (u16)(64U + (((h >> 10) & 0x3FFU) * 7U >> 3));
}
}
}
static void *vcam_dmabuf_map(struct dma_buf *d){return d ? dma_buf_vmap(d) : NULL;}
static void vcam_dmabuf_unmap(struct dma_buf *d, void *v){if (d && v) dma_buf_vunmap(d, v);}
static void vcam_rgb_to_nv12(const u8 *src, u32 bpp, u8 *dst, u32 w, u32 h) {
u32 x, y;
u8 *yp = dst, *uvp = dst + (w * h);
for (y = 0; y < h; y++) {
const u8 *row = src + (y * w * bpp);
u8 *yd = yp + (y * w);
for (x = 0; x < w; x++) {
int r = row[x*bpp], g = row[x*bpp+1], b = row[x*bpp+2];
yd[x] = vcam_clamp_u8(((66*r + 129*g + 25*b + 128) >> 8) + 16);
}
}
for (y = 0; y < h; y += 2) {
const u8 *r0 = src + (y * w * bpp);
const u8 *r1 = src + ((y + 1 < h ? y + 1 : y) * w * bpp);
u8 *uvd = uvp + ((y >> 1) * w);
for (x = 0; x < w; x += 2) {
u32 x1 = (x + 1 < w) ? x + 1 : x;
int r = (r0[x*bpp] + r0[x1*bpp] + r1[x*bpp] + r1[x1*bpp]) >> 2;
int g = (r0[x*bpp+1] + r0[x1*bpp+1] + r1[x*bpp+1] + r1[x1*bpp+1]) >> 2;
int b = (r0[x*bpp+2] + r0[x1*bpp+2] + r1[x*bpp+2] + r1[x1*bpp+2]) >> 2;
uvd[x]     = vcam_clamp_u8(((-38*r - 74*g + 112*b + 128) >> 8) + 128);
uvd[x + 1] = vcam_clamp_u8(((112*r - 94*g - 18*b + 128) >> 8) + 128);
}
}
}
static int vcam_infer_geometry(u32 yb, u32 *ow, u32 *oh, u32 *os, u32 *osh) {
static const u32 strides[] = { 1920, 1472, 1440, 1280, 1088, 960, 720, 640 };
static const u32 heights[] = { 1080, 1088, 960, 720, 736, 640, 540, 480 };
int i, j;
if (yb < 640U * 480U) return -EINVAL;
for (i = 0; i < (int)ARRAY_SIZE(strides); i++) {
u32 s = strides[i];
for (j = 0; j < (int)ARRAY_SIZE(heights); j++) {
u32 h = heights[j], sh = ALIGN(h, 16U);
if (yb == s*h || yb == s*sh || yb == (s*h*3U)/2U || yb == (s*sh*3U)/2U) {
*ow = (s == 1472U) ? 1440U : s;
*oh = (h == 1088U) ? 1080U : ((h == 736U) ? 720U : h);
*os = s; *osh = (yb >= s * sh) ? sh : h;
return 0;
}
}
}
if (yb >= 1920U * 1080U) { *ow = 1920U; *oh = 1080U; *os = 1920U; *osh = 1080U; return 0; }
if (yb >= 1280U * 720U)  { *ow = 1280U; *oh = 720U;  *os = 1280U; *osh = 720U;  return 0; }
*ow = 640U; *oh = 480U; *os = 640U; *osh = 480U; return 0;
}

static void vcam_sample_ambient(const u8 *yd, const u8 *uvd, u32 w, u32 h, u32 st, int *yb, int *ub, int *vb) {
int ix, iy, ys = 0, us = 0, vs = 0, c = 0;
for (iy = 1; iy <= 4; iy++) {
u32 py = (h * (u32)iy) / 5U;
for (ix = 1; ix <= 4; ix++) {
u32 px = ((w * (u32)ix) / 5U) & ~1U;
ys += yd[py * st + px];
if (uvd) { us += uvd[(py >> 1) * st + px]; vs += uvd[(py >> 1) * st + px + 1]; }
c++;
}
}
*yb = c ? clamp(((ys / c) - 128) >> 4, -12, 12) : 0;
*ub = (c && uvd) ? clamp(((us / c) - 128) >> 5, -4, 4) : 0;
*vb = (c && uvd) ? clamp(((vs / c) - 128) >> 5, -4, 4) : 0;
}

static inline u8 vcam_bilerp_y(const u8 *s, u32 sw, u32 sh, u32 fx, u32 fy) {
u32 x0 = fx >> 8, y0 = fy >> 8, wx = fx & 255U, wy = fy & 255U;
u32 x1 = (x0 + 1U < sw) ? x0 + 1U : sw - 1U;
u32 y1 = (y0 + 1U < sh) ? y0 + 1U : sh - 1U;
u32 top = (s[y0*sw+x0] * (256U - wx) + s[y0*sw+x1] * wx) >> 8;
u32 bot = (s[y1*sw+x0] * (256U - wx) + s[y1*sw+x1] * wx) >> 8;
return (u8)((top * (256U - wy) + bot * wy) >> 8);
}

static void vcam_render_planes(const struct vcam_slot *slot, u8 *y_dst, u8 *uv_dst, u32 dw, u32 dh, u32 stride, u32 seq) {
const u8 *sy = slot->buf, *suv = slot->buf + (slot->width * slot->height);
u32 sw = slot->width, sh = slot->height, fl = slot->flags;
u32 eff_rot = fl & (VCAM_FLAG_ROT90 | VCAM_FLAG_ROT180 | VCAM_FLAG_ROT270);
u32 rot_sw, rot_sh, crop_x = 0, crop_y = 0, crop_w, crop_h, x, y, frame_seed, salt;
u32 dx_step, dy_step, cx, cy, vig_dx;
int sway_x = 0, sway_y = 0, y_bias = 0, u_bias = 0, v_bias = 0, fade_rem, af_rem, cam_id, iso_boost, i;
s32 vx_start, vx_inc, vy_acc;

if (!eff_rot && (fl & VCAM_FLAG_AUTO_ORIENT) && ((sw > sh && dw < dh) || (sw < sh && dw > dh)))
eff_rot = VCAM_FLAG_ROT90;
rot_sw = (eff_rot == VCAM_FLAG_ROT90 || eff_rot == VCAM_FLAG_ROT270) ? sh : sw;
rot_sh = (eff_rot == VCAM_FLAG_ROT90 || eff_rot == VCAM_FLAG_ROT270) ? sw : sh;
crop_w = rot_sw; crop_h = rot_sh;

if ((fl & VCAM_FLAG_CROP_FILL) && dh > 0 && dw > 0) {
if ((u64)rot_sw * dh > (u64)rot_sh * dw) {
crop_w = max_t(u32, 16U, (u32)(((u64)rot_sh * dw) / dh));
crop_x = (rot_sw - crop_w) >> 1;
} else if ((u64)rot_sh * dw > (u64)rot_sw * dh) {
crop_h = max_t(u32, 16U, (u32)(((u64)rot_sw * dh) / dw));
crop_y = (rot_sh - crop_h) >> 1;
}
}
if (fl & (VCAM_FLAG_HOLD_STATIC | VCAM_FLAG_STATIC_IMAGE)) {
sway_x = (vcam_sin64[seq & 63U] * 3) >> 7;
sway_y = (vcam_sin64[(seq * 2U + 16U) & 63U] * 2) >> 7;
}
if (fl & VCAM_FLAG_AMBIENT_CPL)
vcam_sample_ambient(y_dst, uv_dst, dw, dh, stride, &y_bias, &u_bias, &v_bias);

fade_rem = atomic_read(&vcam_fade_rem);
if (fade_rem > 0) atomic_dec(&vcam_fade_rem);
af_rem = atomic_read(&vcam_af_rem);
if (af_rem > 0) atomic_dec(&vcam_af_rem);

cam_id = (fl & VCAM_FLAG_MIRROR_X) ? 1 : 0;
salt = cam_id ? VCAM_SALT_FRONT : VCAM_SALT_REAR;
iso_boost = (y_bias < -4) ? 2 : 1;
frame_seed = vcam_hash32(seq ^ salt ^ 0x5A17C321U);

dx_step = (dw > 1U) ? (u32)(((u64)(crop_w - 1U) << 8) / (dw - 1U)) : 0U;
dy_step = (dh > 1U) ? (u32)(((u64)(crop_h - 1U) << 8) / (dh - 1U)) : 0U;
vx_start = (fl & VCAM_FLAG_MIRROR_X) ? (s32)((crop_w - 1U) << 8) : 0;
vx_inc = (fl & VCAM_FLAG_MIRROR_X) ? -(s32)dx_step : (s32)dx_step;
cx = (dw >> 1) ? (dw >> 1) : 1U;
cy = (dh >> 1) ? (dh >> 1) : 1U;
vig_dx = (16U << 8) / cx;
vy_acc = 0;

for (y = 0; y < dh; y++) {
u8 *row_dst = y_dst + (y * stride);
s32 vy_fp = clamp(vy_acc + (s32)(crop_y << 8) + (sway_y << 8), 0, (s32)((rot_sh - 1U) << 8));
s32 vx_acc = vx_start;
s32 vig_x = -(s32)(16 << 8);
s32 dy_n = (((s32)y - (s32)cy) * 16) / (s32)cy;
u32 dy2 = (u32)(dy_n * dy_n);
u32 y_key = (y * 0x85ebca77U) ^ salt ^ ((y & 1U) ? 0x517cc1b7U : 0U);
u32 h_cur = vcam_hash32(y_key);
int g_prev = vcam_gauss32(h_cur), g_curr = g_prev;
int r_fpn = (y < 1080U) ? (int)vcam_row_fpn[cam_id][y] : 0;
int row_tn = vcam_zmean1(vcam_hash32(y ^ frame_seed));

vy_acc += (s32)dy_step;
for (x = 0; x < dw; x++) {
s32 vx_fp = clamp(vx_acc + (s32)(crop_x << 8) + (sway_x << 8), 0, (s32)((rot_sw - 1U) << 8));
u32 sx_fp, sy_fp, h_next, sh_h, r2;
int g_next, prnu_k, val, vig, prnu_d, dsnu_d, shot_d, c_fpn, dx_n;

vx_acc += vx_inc;
if (eff_rot == VCAM_FLAG_ROT90)      { sx_fp = (u32)vy_fp; sy_fp = ((sh - 1U) << 8) - (u32)vx_fp; }
else if (eff_rot == VCAM_FLAG_ROT180){ sx_fp = ((sw - 1U) << 8) - (u32)vx_fp; sy_fp = ((sh - 1U) << 8) - (u32)vy_fp; }
else if (eff_rot == VCAM_FLAG_ROT270){ sx_fp = ((sw - 1U) << 8) - (u32)vy_fp; sy_fp = (u32)vx_fp; }
else                                 { sx_fp = (u32)vx_fp; sy_fp = (u32)vy_fp; }

val = (int)vcam_bilerp_y(sy, sw, sh, sx_fp, sy_fp) + y_bias;
dx_n = vig_x >> 8; vig_x += (s32)vig_dx;
r2 = dy2 + (u32)(dx_n * dx_n);
vig = (int)(r2 >> 6);
val = clamp(val - vig, 0, 255);

h_next = vcam_hash32(((x + 1U) * 0x9e3779b1U) ^ y_key ^ (((x + 1U) & 1U) ? 0x27d4eb2dU : 0U));
g_next = vcam_gauss32(h_next);
prnu_k = vcam_shr_sym(g_prev + (g_curr * 6) + g_next, 3);
prnu_d = vcam_shr_sym(prnu_k * (int)vcam_crf_lut[val], 8);
dsnu_d = (iso_boost > 1) ? vcam_zmean1(h_cur >> 12) : (((h_cur & 0x3000U) == 0U) ? vcam_zmean1(h_cur >> 14) : 0);
sh_h = vcam_hash32((x * 0x45d9f3bU) ^ (y * 0x119de1f3U) ^ frame_seed);
shot_d = vcam_shr_sym(vcam_gauss32(sh_h) * (int)vcam_sqrt_lut[val] * iso_boost, 7);
c_fpn = (x < 1920U) ? (int)vcam_col_fpn[cam_id][x] : 0;

val = val + prnu_d + dsnu_d + shot_d + c_fpn + r_fpn + row_tn;
g_prev = g_curr; g_curr = g_next; h_cur = h_next;

if (af_rem > 0 && x > 0) val = (val + row_dst[x - 1]) >> 1;
if (fade_rem > 0 && (fl & VCAM_FLAG_FADE_TRANS))
val = (val * (6 - fade_rem) + (int)row_dst[x] * fade_rem) / 6;
row_dst[x] = vcam_clamp_u8(val);
}
}

for (i = 0; i < 8; i++) {
u32 wx = ((u32)vcam_warm_x[cam_id][i] * dw) >> 10;
u32 wy = ((u32)vcam_warm_y[cam_id][i] * dh) >> 10;
if (wx < dw && wy < dh)
y_dst[wy * stride + wx] = vcam_clamp_u8((int)y_dst[wy * stride + wx] + 2 + iso_boost);
}

if (uv_dst) {
u32 uvh = dh >> 1, uvw = dw >> 1, suvh = sh >> 1, suvw = sw >> 1;
u32 uv_dx = (uvw > 1U) ? (u32)(((u64)(crop_w - 1U) << 8) / (uvw - 1U)) : 0U;
u32 uv_dy = (uvh > 1U) ? (u32)(((u64)(crop_h - 1U) << 8) / (uvh - 1U)) : 0U;
s32 uvy_acc = 0, uvx_start = (fl & VCAM_FLAG_MIRROR_X) ? (s32)((crop_w - 1U) << 8) : 0;
s32 uvx_inc = (fl & VCAM_FLAG_MIRROR_X) ? -(s32)uv_dx : (s32)uv_dx;
int swap_uv = (fl & VCAM_FLAG_SWAP_UV) ? 1 : 0;

for (y = 0; y < uvh; y++) {
u8 *uv_row = uv_dst + (y * stride);
s32 vy = clamp((uvy_acc >> 8) + (s32)crop_y + sway_y, 0, (s32)(rot_sh - 1U));
s32 uvx_acc = uvx_start;
uvy_acc += (s32)uv_dy;
for (x = 0; x < uvw; x++) {
s32 vx = clamp((uvx_acc >> 8) + (s32)crop_x + sway_x, 0, (s32)(rot_sw - 1U));
u32 sx, sy_p, idx, ch_h, ch_th;
int u_val, v_val;
uvx_acc += uvx_inc;
if (eff_rot == VCAM_FLAG_ROT90)      { sx = (u32)vy; sy_p = (sh - 1U) - (u32)vx; }
else if (eff_rot == VCAM_FLAG_ROT180){ sx = (sw - 1U) - (u32)vx; sy_p = (sh - 1U) - (u32)vy; }
else if (eff_rot == VCAM_FLAG_ROT270){ sx = (sw - 1U) - (u32)vy; sy_p = (u32)vx; }
else                                 { sx = (u32)vx; sy_p = (u32)vy; }
if ((sy_p >> 1) >= suvh) sy_p = (suvh - 1U) << 1;
if ((sx >> 1) >= suvw)   sx = (suvw - 1U) << 1;
idx = ((sy_p >> 1) * sw) + (sx & ~1U);
u_val = (int)suv[idx] + u_bias; v_val = (int)suv[idx + 1] + v_bias;
ch_h = vcam_hash32((x * 0x9e3779b1U) ^ (y * 0x85ebca77U) ^ salt ^ 0xC403A11DU);
ch_th = vcam_hash32((x << 11) ^ y ^ frame_seed);
u_val += vcam_shr_sym(vcam_gauss32(ch_h) * (u_val - 128), 8) + vcam_zmean1(ch_th);
v_val += vcam_shr_sym(vcam_gauss32(ch_h >> 8) * (v_val - 128), 8) + vcam_zmean1(ch_th >> 2);
if (fade_rem > 0 && (fl & VCAM_FLAG_FADE_TRANS)) {
int a = 6 - fade_rem, o0 = uv_row[x << 1], o1 = uv_row[(x << 1) + 1];
u_val = (u_val * a + (swap_uv ? o1 : o0) * fade_rem) / 6;
v_val = (v_val * a + (swap_uv ? o0 : o1) * fade_rem) / 6;
}
uv_row[x << 1]       = vcam_clamp_u8(swap_uv ? v_val : u_val);
uv_row[(x << 1) + 1] = vcam_clamp_u8(swap_uv ? u_val : v_val);
}
}
}
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb) {
int sidx;
struct vcam_slot *slot;
u8 *y_ptr = NULL, *uv_ptr = NULL;
struct dma_buf *dbuf0 = NULL, *dbuf1 = NULL;
bool mapped0 = false, mapped1 = false;
u32 y_bytes, dw, dh, stride, slice_h, seq;
int _map_unused = 0;

if (!READ_ONCE(vcam_active) || !vb || !vb->vb2_queue || vb->num_planes == 0)
return;
if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
    vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
return;

(void)_map_unused;
sidx = smp_load_acquire(&vcam_active_slot);
if (sidx < 0 || sidx >= VCAM_NUM_SLOTS) return;
slot = &vcam_slots[sidx];
atomic_inc(&slot->readers);
smp_mb();

if (!slot->buf || slot->width < 64U || slot->height < 64U) goto out_put;
if (!(slot->flags & (VCAM_FLAG_STATIC_IMAGE | VCAM_FLAG_HOLD_STATIC)) &&
    time_after(jiffies, READ_ONCE(vcam_last_jiffies) + msecs_to_jiffies(1500)))
goto out_put;

y_bytes = (u32)vb2_get_plane_payload(vb, 0);
if (y_bytes == 0) y_bytes = (u32)vb2_plane_size(vb, 0);
pr_info_ratelimited("vcam_inj: dqbuf type=%u planes=%u y_alloc=%lu y_size=%u dbuf0=%d\n",
    vb->vb2_queue->type, vb->num_planes, vb2_plane_size(vb, 0),
    y_bytes, vb->planes[0].dbuf != NULL);

if (vcam_infer_geometry(y_bytes, &dw, &dh, &stride, &slice_h) != 0) goto out_put;
y_ptr = vb2_plane_vaddr(vb, 0);
if (!y_ptr && vb->planes[0].dbuf) {
dbuf0 = vb->planes[0].dbuf;
if (dma_buf_begin_cpu_access(dbuf0, DMA_BIDIRECTIONAL) == 0) {
y_ptr = vcam_dmabuf_map(dbuf0);
if (y_ptr) mapped0 = true;
else dma_buf_end_cpu_access(dbuf0, DMA_BIDIRECTIONAL);
}
}
if (!y_ptr) goto out_put;

if (vb->num_planes >= 2 && vb2_plane_size(vb, 1) >= (stride * (dh >> 1))) {
uv_ptr = vb2_plane_vaddr(vb, 1);
if (!uv_ptr && vb->planes[1].dbuf) {
dbuf1 = vb->planes[1].dbuf;
if (dma_buf_begin_cpu_access(dbuf1, DMA_BIDIRECTIONAL) == 0) {
uv_ptr = vcam_dmabuf_map(dbuf1);
if (uv_ptr) mapped1 = true;
else dma_buf_end_cpu_access(dbuf1, DMA_BIDIRECTIONAL);
}
}
} else if (vb2_plane_size(vb, 0) >= (stride * slice_h + stride * (dh >> 1))) {
uv_ptr = y_ptr + (stride * slice_h);
}

seq = (u32)atomic_inc_return(&vcam_frame_seq);
vcam_render_planes(slot, y_ptr, uv_ptr, dw, dh, stride, seq);
if (vb->timestamp == 0) vb->timestamp = ktime_get_boottime_ns();

if (mapped1) { vcam_dmabuf_unmap(dbuf1, uv_ptr); dma_buf_end_cpu_access(dbuf1, DMA_BIDIRECTIONAL); }
if (mapped0) { vcam_dmabuf_unmap(dbuf0, y_ptr); dma_buf_end_cpu_access(dbuf0, DMA_BIDIRECTIONAL); }
out_put:
atomic_dec(&slot->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static ssize_t vcam_write(struct file *filp, const char __user *ubuf, size_t len, loff_t *off) {
struct vcam_hdr hdr;
size_t expected;
int cur, next, i, ret = 0;

if (len < sizeof(hdr)) return -EINVAL;
if (copy_from_user(&hdr, ubuf, sizeof(hdr))) return -EFAULT;
if (hdr.magic != VCAM_MAGIC) return -EINVAL;

mutex_lock(&vcam_write_lock);
if (hdr.width == 0 || hdr.height == 0) {
WRITE_ONCE(vcam_active, 0); atomic_set(&vcam_fade_rem, 0); atomic_set(&vcam_af_rem, 0);
mutex_unlock(&vcam_write_lock); return len;
}
if (hdr.width > VCAM_MAX_W || hdr.height > VCAM_MAX_H || hdr.width < 64U || hdr.height < 64U || (hdr.width & 1U) || (hdr.height & 1U)) {
ret = -EINVAL; goto out_unlock;
}
if (hdr.fmt == VCAM_FMT_NV12)        expected = (size_t)hdr.width * hdr.height * 3U / 2U;
else if (hdr.fmt == VCAM_FMT_RGB24)  expected = (size_t)hdr.width * hdr.height * 3U;
else if (hdr.fmt == VCAM_FMT_RGBA32) expected = (size_t)hdr.width * hdr.height * 4U;
else { ret = -EINVAL; goto out_unlock; }
if (len < sizeof(hdr) + expected) { ret = -EINVAL; goto out_unlock; }

cur = smp_load_acquire(&vcam_active_slot);
next = (cur + 1) % VCAM_NUM_SLOTS;
for (i = 0; i < VCAM_NUM_SLOTS; i++) {
int cand = (cur + 1 + i) % VCAM_NUM_SLOTS;
if (cand != cur && atomic_read(&vcam_slots[cand].readers) == 0) { next = cand; break; }
}
if (!vcam_slots[next].buf) {
vcam_slots[next].buf = vzalloc(VCAM_MAX_NV12_BYTES);
if (!vcam_slots[next].buf) { ret = -ENOMEM; goto out_unlock; }
}
if (hdr.fmt == VCAM_FMT_NV12) {
if (copy_from_user(vcam_slots[next].buf, ubuf + sizeof(hdr), expected)) { ret = -EFAULT; goto out_unlock; }
} else {
u32 bpp = (hdr.fmt == VCAM_FMT_RGBA32) ? 4U : 3U;
if (!vcam_rgb_scratch) {
vcam_rgb_scratch = vmalloc(VCAM_MAX_RGBA_BYTES);
if (!vcam_rgb_scratch) { ret = -ENOMEM; goto out_unlock; }
}
if (copy_from_user(vcam_rgb_scratch, ubuf + sizeof(hdr), expected)) { ret = -EFAULT; goto out_unlock; }
vcam_rgb_to_nv12(vcam_rgb_scratch, bpp, vcam_slots[next].buf, hdr.width, hdr.height);
}
vcam_slots[next].width = hdr.width; vcam_slots[next].height = hdr.height;
vcam_slots[next].flags = hdr.flags; vcam_slots[next].stream_gen = hdr.stream_gen;
if (!READ_ONCE(vcam_active) || hdr.stream_gen != vcam_prev_gen) {
vcam_prev_gen = hdr.stream_gen;
if (hdr.flags & VCAM_FLAG_FADE_TRANS) atomic_set(&vcam_fade_rem, 6);
if (hdr.flags & VCAM_FLAG_AF_PULSE)   atomic_set(&vcam_af_rem, 8);
}
WRITE_ONCE(vcam_last_jiffies, jiffies);
smp_store_release(&vcam_active_slot, next);
WRITE_ONCE(vcam_active, 1);
mutex_unlock(&vcam_write_lock);
return len;
out_unlock:
mutex_unlock(&vcam_write_lock);
return ret;
}

static const struct file_operations vcam_fops = { .owner = THIS_MODULE, .write = vcam_write, .llseek = noop_llseek };
static struct miscdevice vcam_misc = { .minor = MISC_DYNAMIC_MINOR, .name = "vcam_inj", .fops = &vcam_fops, .mode = 0600 };

static int __init vcam_inj_init(void) {
int i;
for (i = 0; i < VCAM_NUM_SLOTS; i++) atomic_set(&vcam_slots[i].readers, 0);
vcam_init_prnu();
return misc_register(&vcam_misc);
}
static void __exit vcam_inj_exit(void) {
int i;
WRITE_ONCE(vcam_active, 0);
misc_deregister(&vcam_misc);
for (i = 0; i < VCAM_NUM_SLOTS; i++) { vfree(vcam_slots[i].buf); vcam_slots[i].buf = NULL; }
vfree(vcam_rgb_scratch); vcam_rgb_scratch = NULL;
}
module_init(vcam_inj_init);
module_exit(vcam_inj_exit);
MODULE_LICENSE("GPL");
