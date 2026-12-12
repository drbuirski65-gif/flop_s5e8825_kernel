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

#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <linux/ratelimit.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#define VCAM_MAGIC              0x5643414DU
#define VCAM_CTRL_MAGIC         0x5643544CU
#define VCAM_SALT_REAR          0xA336E510U
#define VCAM_SALT_FRONT         0xA336F091U
#define VCAM_MAX_W              2560U
#define VCAM_MAX_H              1440U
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
#define VCAM_FLAG_BT709         (1U << 12)

struct vcam_hdr  { __u32 magic, width, height, fmt, stream_gen, flags; };
struct vcam_ctrl { __u32 magic, zoom_q8; __s32 pan_x_q8, pan_y_q8; __u32 set_flags, flag_mask; };
struct vcam_slot { u8 *buf; size_t cap; u32 width, height, flags, stream_gen; atomic_t readers; };

static struct vcam_slot vcam_slots[VCAM_NUM_SLOTS];
static DEFINE_MUTEX(vcam_write_lock);
static u8 *vcam_rgb_scratch;
static size_t vcam_rgb_cap;
static int vcam_prnu_ready, vcam_active_slot, vcam_active;
static atomic_t vcam_ready = ATOMIC_INIT(0);
static atomic_t vcam_zoom_q8 = ATOMIC_INIT(256);
static atomic_t vcam_pan_x_q8 = ATOMIC_INIT(0);
static atomic_t vcam_pan_y_q8 = ATOMIC_INIT(0);
static u32 vcam_override_flags, vcam_override_mask;
static unsigned long vcam_last_jiffies, vcam_start_jiffies;
static atomic_t vcam_frame_seq = ATOMIC_INIT(0);
static atomic_t vcam_fade_rem = ATOMIC_INIT(0);
static atomic_t vcam_af_rem = ATOMIC_INIT(0);
static u32 vcam_prev_gen;

static u8 vcam_sqrt_lut[256], vcam_crf_lut[256];
static s8 vcam_col_fpn[2][1920], vcam_row_fpn[2][1080];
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
    if (i < 10) vcam_crf_lut[i] = 0;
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
struct vcam_kmap { void *v; };
static inline u8 *vcam_kmap_buf(struct dma_buf *db, struct vcam_kmap *km) { km->v = dma_buf_vmap(db); return IS_ERR_OR_NULL(km->v) ? NULL : (u8 *)km->v; }
static inline void vcam_kunmap_buf(struct dma_buf *db, struct vcam_kmap *km) { if (!IS_ERR_OR_NULL(km->v)) dma_buf_vunmap(db, km->v); }

static void vcam_rgb_to_nv12(const u8 *src, u32 bpp, u8 *dst, u32 w, u32 h, int bt709) {
    u32 x, y;
    u8 *yp = dst, *uvp = dst + (w * h);
    for (y = 0; y < h; y++) {
    const u8 *row = src + (y * w * bpp);
    u8 *yd = yp + (y * w);
    for (x = 0; x < w; x++) {
    int r = row[x*bpp], g = row[x*bpp+1], b = row[x*bpp+2];
    yd[x] = bt709 ? vcam_clamp_u8((54*r + 183*g + 18*b + 128) >> 8)
          : vcam_clamp_u8((77*r + 150*g + 29*b + 128) >> 8);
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
    if (bt709) {
    uvd[x]     = vcam_clamp_u8(((-29*r - 99*g + 128*b + 128) >> 8) + 128);
    uvd[x + 1] = vcam_clamp_u8(((128*r - 116*g - 12*b + 128) >> 8) + 128);
    } else {
    uvd[x]     = vcam_clamp_u8(((-43*r - 85*g + 128*b + 128) >> 8) + 128);
    uvd[x + 1] = vcam_clamp_u8(((128*r - 107*g - 21*b + 128) >> 8) + 128);
    }
    }
    }
}
static int vcam_infer_geometry(u32 yb, u32 *ow, u32 *oh, u32 *os, u32 *osh) {
    static const u32 strides[] = { 2560, 2304, 1920, 1600, 1472, 1440, 1280, 1088, 960, 800, 720, 640 };
    static const u32 heights[] = { 1440, 1296, 1088, 1080, 960, 736, 720, 640, 600, 540, 480 };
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

static inline void vcam_bilerp_uv(const u8 *s, u32 sw, u32 suvh, u32 fx, u32 fy, int *ou, int *ov) {
u32 suvw = sw >> 1, x0 = fx >> 8, y0 = fy >> 8, wx = fx & 255U, wy = fy & 255U;
u32 x1, y1, u0, u1, v0, v1;
const u8 *r0, *r1;
if (x0 >= suvw) x0 = suvw - 1U;
if (y0 >= suvh) y0 = suvh - 1U;
x1 = (x0 + 1U < suvw) ? x0 + 1U : x0;
y1 = (y0 + 1U < suvh) ? y0 + 1U : y0;
r0 = s + (y0 * sw); r1 = s + (y1 * sw);
u0 = (r0[x0<<1] * (256U - wx) + r0[x1<<1] * wx) >> 8;
u1 = (r1[x0<<1] * (256U - wx) + r1[x1<<1] * wx) >> 8;
v0 = (r0[(x0<<1)+1] * (256U - wx) + r0[(x1<<1)+1] * wx) >> 8;
v1 = (r1[(x0<<1)+1] * (256U - wx) + r1[(x1<<1)+1] * wx) >> 8;
*ou = (int)((u0 * (256U - wy) + u1 * wy) >> 8);
*ov = (int)((v0 * (256U - wy) + v1 * wy) >> 8);
}

static inline u32 vcam_skey_y(u32 sy, u32 salt) {
return (sy * 0x85ebca77U) ^ salt ^ ((sy & 1U) ? 0x517cc1b7U : 0U) ^ ((sy & 2U) ? 0x2c1b3c6dU : 0U);
}
static inline u32 vcam_skey_x(u32 sx) {
return (sx * 0x9e3779b1U) ^ ((sx & 1U) ? 0x27d4eb2dU : 0U) ^ ((sx & 2U) ? 0x165667b1U : 0U);
}

static void vcam_render_planes(const struct vcam_slot *slot, u8 *y_dst, u8 *uv_dst, u8 *u_dst, u8 *v_dst, u32 dw, u32 dh, u32 stride, u32 seq) {
const u8 *sy = slot->buf, *suv = slot->buf + (slot->width * slot->height);
u32 sw = slot->width, sh = slot->height, fl = slot->flags;
u32 fmask = READ_ONCE(vcam_override_mask), eff_rot;
u32 rot_sw, rot_sh, crop_x = 0, crop_y = 0, crop_w, crop_h, x, y, frame_seed, salt;
u32 dx_step, dy_step, s_dx, s_dy, cx, cy, vig_dx, eis_x = 0, eis_y = 0;
int sway_x = 0, sway_y = 0, y_bias = 0, u_bias = 0, v_bias = 0, fade_rem, af_rem, cam_id, iso_boost, therm, i, z;
s32 vx_start, vx_inc, vy_acc, sy_acc;

if (fmask)
fl = (fl & ~fmask) | (READ_ONCE(vcam_override_flags) & fmask);
eff_rot = fl & (VCAM_FLAG_ROT90 | VCAM_FLAG_ROT180 | VCAM_FLAG_ROT270);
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
z = clamp(atomic_read(&vcam_zoom_q8), 256, 1024);
if (z > 256) {
u32 zw = max_t(u32, 16U, (u32)(((u64)crop_w << 8) / (u32)z));
u32 zh = max_t(u32, 16U, (u32)(((u64)crop_h << 8) / (u32)z));
u32 sx_m = crop_w - zw, sy_m = crop_h - zh;
int px = clamp(atomic_read(&vcam_pan_x_q8), -256, 256);
int py = clamp(atomic_read(&vcam_pan_y_q8), -256, 256);
crop_x += (u32)(((s64)sx_m * (256 + px)) >> 9);
crop_y += (u32)(((s64)sy_m * (256 + py)) >> 9);
crop_w = zw; crop_h = zh;
}
if (fl & (VCAM_FLAG_HOLD_STATIC | VCAM_FLAG_STATIC_IMAGE)) {
sway_x = vcam_sin64[seq & 63U] * 2;
sway_y = (vcam_sin64[(seq * 2U + 16U) & 63U] * 3) >> 1;
y_bias += vcam_sin64[(seq >> 2) & 63U] >> 7;
} else {
eis_x = (u32)((vcam_sin64[(seq >> 1) & 63U] + 256) >> 8);
eis_y = (u32)((vcam_sin64[((seq >> 1) + 16U) & 63U] + 256) >> 8);
}
if (fl & VCAM_FLAG_AMBIENT_CPL)
vcam_sample_ambient(y_dst, uv_dst, dw, dh, stride, &y_bias, &u_bias, &v_bias);

fade_rem = atomic_read(&vcam_fade_rem); if (fade_rem > 0) atomic_dec(&vcam_fade_rem);
af_rem = atomic_read(&vcam_af_rem);     if (af_rem > 0) atomic_dec(&vcam_af_rem);

cam_id = (fl & VCAM_FLAG_MIRROR_X) ? 1 : 0;
salt = cam_id ? VCAM_SALT_FRONT : VCAM_SALT_REAR;
therm = min_t(int, 2, (int)((jiffies - vcam_start_jiffies) / (60 * HZ)));
iso_boost = (y_bias < -6) ? 3 : ((y_bias < -2) ? 2 : 1);
frame_seed = vcam_hash32(seq ^ salt ^ 0x5A17C321U);

dx_step = (dw > 1U) ? (u32)(((u64)(crop_w - 1U) << 8) / (dw - 1U)) : 0U;
dy_step = (dh > 1U) ? (u32)(((u64)(crop_h - 1U) << 8) / (dh - 1U)) : 0U;
s_dx = (dw > 1U) ? (1919U << 8) / (dw - 1U) : 0U;
s_dy = (dh > 1U) ? (1079U << 8) / (dh - 1U) : 0U;
vx_start = (fl & VCAM_FLAG_MIRROR_X) ? (s32)((crop_w - 1U) << 8) : 0;
vx_inc = (fl & VCAM_FLAG_MIRROR_X) ? -(s32)dx_step : (s32)dx_step;
cx = (dw >> 1) ? (dw >> 1) : 1U; cy = (dh >> 1) ? (dh >> 1) : 1U;
vig_dx = (16U << 8) / cx;
vy_acc = 0; sy_acc = 0;

for (y = 0; y < dh; y++) {
u8 *row_dst = y_dst + (y * stride);
s32 vy_fp = clamp(vy_acc + (s32)(crop_y << 8) + sway_y, 0, (s32)((rot_sh - 1U) << 8));
s32 vx_acc = vx_start, sx_acc = 0, vig_x = -(s32)(16 << 8);
s32 dy_n = (((s32)y - (s32)cy) * 16) / (s32)cy;
u32 dy2 = (u32)(dy_n * dy_n), sy_s = min_t(u32, 1079U, ((u32)sy_acc >> 8) + eis_y);
u32 y_key = vcam_skey_y(sy_s, salt), y_up = vcam_skey_y(sy_s ? sy_s - 1U : 0U, salt);
u32 h_cur = vcam_hash32(vcam_skey_x(eis_x) ^ y_key);
int g_prev = vcam_gauss32(h_cur), g_curr = g_prev, prev_y = 128;
int r_fpn = (int)vcam_row_fpn[cam_id][sy_s];
int row_tn = vcam_zmean1(vcam_hash32(sy_s ^ frame_seed));

vy_acc += (s32)dy_step; sy_acc += (s32)s_dy;
for (x = 0; x < dw; x++) {
s32 vx_fp = clamp(vx_acc + (s32)(crop_x << 8) + sway_x, 0, (s32)((rot_sw - 1U) << 8));
u32 sx_fp, sy_fp, sx_s = min_t(u32, 1919U, ((u32)sx_acc >> 8) + eis_x);
u32 sx_k = vcam_skey_x(sx_s), h_next, sh_h, r2;
int g_next, g_up, prnu_k, val, vig, lsc, prnu_d, dsnu_d, shot_d, c_fpn, dx_n, het;

vx_acc += vx_inc; sx_acc += (s32)s_dx;
if (eff_rot == VCAM_FLAG_ROT90)      { sx_fp = (u32)vy_fp; sy_fp = ((sh - 1U) << 8) - (u32)vx_fp; }
else if (eff_rot == VCAM_FLAG_ROT180){ sx_fp = ((sw - 1U) << 8) - (u32)vx_fp; sy_fp = ((sh - 1U) << 8) - (u32)vy_fp; }
else if (eff_rot == VCAM_FLAG_ROT270){ sx_fp = ((sw - 1U) << 8) - (u32)vy_fp; sy_fp = (u32)vx_fp; }
else                                 { sx_fp = (u32)vx_fp; sy_fp = (u32)vy_fp; }

val = (int)vcam_bilerp_y(sy, sw, sh, sx_fp, sy_fp) + y_bias;
dx_n = vig_x >> 8; vig_x += (s32)vig_dx;
r2 = dy2 + (u32)(dx_n * dx_n);
vig = (int)((r2 >> 6) + ((r2 * r2) >> 17));
lsc = 16 + (int)(r2 >> 7);
val = clamp(val - vig, 0, 255);

h_next = vcam_hash32(vcam_skey_x(sx_s + 1U) ^ y_key);
g_next = vcam_gauss32(h_next);
g_up = vcam_gauss32(vcam_hash32(sx_k ^ y_up));
prnu_k = vcam_shr_sym(g_prev + g_next + g_up + (g_curr * 5), 3);
if (abs(val - prev_y) > 24) prnu_k = vcam_shr_sym(prnu_k * 3, 2);
prev_y = val;

prnu_d = vcam_shr_sym(prnu_k * (int)vcam_crf_lut[val] * lsc, 12);
dsnu_d = (val > 8 && val < 245 && ((h_cur & 0x1800U) == 0U || iso_boost > 1)) ? vcam_zmean1(h_cur >> 13) : 0;
sh_h = vcam_hash32((sx_s * 0x45d9f3bU) ^ (sy_s * 0x119de1f3U) ^ frame_seed);
het = ((h_cur & 0x3FFU) == 0U) ? 2 : 1;
shot_d = vcam_shr_sym(vcam_gauss32(sh_h) * (int)vcam_sqrt_lut[val] * iso_boost * lsc * het, 11);
c_fpn = (int)vcam_col_fpn[cam_id][sx_s];

val = val + prnu_d + dsnu_d + shot_d + c_fpn + r_fpn + row_tn;
g_prev = g_curr; g_curr = g_next; h_cur = h_next;

if (af_rem > 0 && x > 0) val = (val + row_dst[x - 1]) >> 1;
if (fade_rem > 0 && (fl & VCAM_FLAG_FADE_TRANS))
val = (val * (6 - fade_rem) + (int)row_dst[x] * fade_rem) / 6;
row_dst[x] = vcam_clamp_u8(val);
}
for (x = dw; x < stride; x++) row_dst[x] = row_dst[dw - 1U];
}

for (i = 0; i < 8; i++) {
u32 wx = ((u32)vcam_warm_x[cam_id][i] * dw) >> 10;
u32 wy = ((u32)vcam_warm_y[cam_id][i] * dh) >> 10;
if (wx < dw && wy < dh)
y_dst[wy * stride + wx] = vcam_clamp_u8((int)y_dst[wy * stride + wx] + 1 + iso_boost + therm);
}

if (uv_dst || (u_dst && v_dst)) {
u32 uvh = dh >> 1, uvw = dw >> 1, suvh = sh >> 1, p_st = stride >> 1;
u32 uv_dx = (uvw > 1U) ? (u32)(((u64)(crop_w - 1U) << 8) / (uvw - 1U)) : 0U;
u32 uv_dy = (uvh > 1U) ? (u32)(((u64)(crop_h - 1U) << 8) / (uvh - 1U)) : 0U;
s32 uvy_acc = 0, uvx_start = (fl & VCAM_FLAG_MIRROR_X) ? (s32)((crop_w - 1U) << 8) : 0;
s32 uvx_inc = (fl & VCAM_FLAG_MIRROR_X) ? -(s32)uv_dx : (s32)uv_dx;
int swap_uv = (fl & VCAM_FLAG_SWAP_UV) ? 1 : 0;

for (y = 0; y < uvh; y++) {
u8 *uv_row = uv_dst ? (uv_dst + y * stride) : NULL;
u8 *u_row = u_dst ? (u_dst + y * p_st) : NULL;
u8 *v_row = v_dst ? (v_dst + y * p_st) : NULL;
s32 vy_fp = clamp(uvy_acc + (s32)(crop_y << 8) + sway_y, 0, (s32)((rot_sh - 1U) << 8));
s32 uvx_acc = uvx_start;
int pu_n = 0, pv_n = 0;
uvy_acc += (s32)uv_dy;
for (x = 0; x < uvw; x++) {
s32 vx_fp = clamp(uvx_acc + (s32)(crop_x << 8) + sway_x, 0, (s32)((rot_sw - 1U) << 8));
u32 sx_fp, sy_fp, ch_h, ch_th, u_x;
int u_val, v_val, un, vn, ym, lca;
uvx_acc += uvx_inc;
if (eff_rot == VCAM_FLAG_ROT90)      { sx_fp = (u32)vy_fp; sy_fp = ((sh - 1U) << 8) - (u32)vx_fp; }
else if (eff_rot == VCAM_FLAG_ROT180){ sx_fp = ((sw - 1U) << 8) - (u32)vx_fp; sy_fp = ((sh - 1U) << 8) - (u32)vy_fp; }
else if (eff_rot == VCAM_FLAG_ROT270){ sx_fp = ((sw - 1U) << 8) - (u32)vy_fp; sy_fp = (u32)vx_fp; }
else                                 { sx_fp = (u32)vx_fp; sy_fp = (u32)vy_fp; }
u_x = sx_fp >> 1;
lca = ((int)x - (int)(uvw >> 1)) / (int)(uvw ? (uvw >> 2) : 1U);
if (lca > 0) u_x += (u32)(lca << 4);
else if (lca < 0 && u_x > (u32)((-lca) << 4)) u_x -= (u32)((-lca) << 4);
vcam_bilerp_uv(suv, sw, suvh, u_x, sy_fp >> 1, &u_val, &v_val);
u_val += u_bias; v_val += v_bias;
ym = (int)y_dst[(y << 1) * stride + (x << 1)];
if (ym > 12 && ym < 242) {
ch_h = vcam_hash32(vcam_skey_x(x << 1) ^ vcam_skey_y(y << 1, salt) ^ 0xC403A11DU);
ch_th = vcam_hash32((x << 11) ^ y ^ frame_seed);
un = vcam_shr_sym(vcam_gauss32(ch_h) * (u_val - 128), 8) + vcam_zmean1(ch_th) * iso_boost;
vn = vcam_shr_sym(vcam_gauss32(ch_h >> 8) * (v_val - 128), 8) + vcam_zmean1(ch_th >> 2) * iso_boost;
u_val += (pu_n + (un * 2)) / 3; v_val += (pv_n + (vn * 2)) / 3;
pu_n = un; pv_n = vn;
}
if (uv_row) {
if (fade_rem > 0 && (fl & VCAM_FLAG_FADE_TRANS)) {
int a = 6 - fade_rem, o0 = uv_row[x<<1], o1 = uv_row[(x<<1)+1];
u_val = (u_val * a + (swap_uv ? o1 : o0) * fade_rem) / 6;
v_val = (v_val * a + (swap_uv ? o0 : o1) * fade_rem) / 6;
}
uv_row[x << 1]       = vcam_clamp_u8(swap_uv ? v_val : u_val);
uv_row[(x << 1) + 1] = vcam_clamp_u8(swap_uv ? u_val : v_val);
} else {
u_row[x] = vcam_clamp_u8(swap_uv ? v_val : u_val);
v_row[x] = vcam_clamp_u8(swap_uv ? u_val : v_val);
}
}
if (uv_row) for (x = dw; x < stride; x += 2) { uv_row[x] = uv_row[dw - 2U]; uv_row[x + 1] = uv_row[dw - 1U]; }
}
}
}

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb) {
struct vcam_slot *slot;
struct vcam_kmap km0 = {}, km1 = {}, km2 = {};
struct dma_buf *db0 = NULL, *db1 = NULL, *db2 = NULL;
u8 *p0 = NULL, *p1 = NULL, *p2 = NULL, *uv_dst = NULL;
u32 yb, dw, dh, st, sh_al, seq;
int sidx;

if (likely(!READ_ONCE(vcam_active) || !atomic_read(&vcam_ready))) return;
if (!vb || !vb->vb2_queue || vb->num_planes < 1 || vb->num_planes > VB2_MAX_PLANES) return;
if (vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
    vb->vb2_queue->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) return;

sidx = READ_ONCE(vcam_active_slot);
if (sidx < 0 || sidx >= VCAM_NUM_SLOTS) return;
slot = &vcam_slots[sidx];
if (!(slot->flags & (VCAM_FLAG_STATIC_IMAGE | VCAM_FLAG_HOLD_STATIC)) &&
    time_after(jiffies, READ_ONCE(vcam_last_jiffies) + msecs_to_jiffies(1500))) {
WRITE_ONCE(vcam_active, 0);
return;
}

yb = vb->planes[0].bytesused ? vb->planes[0].bytesused : vb->planes[0].length;
if (vcam_infer_geometry(yb, &dw, &dh, &st, &sh_al)) return;

atomic_inc(&slot->readers);
smp_rmb();
if (!slot->buf || slot->cap < ((size_t)slot->width * slot->height * 3U / 2U)) {
atomic_dec(&slot->readers);
return;
}

db0 = vb->planes[0].dbuf;
if (!IS_ERR_OR_NULL(db0)) {
dma_buf_begin_cpu_access(db0, DMA_BIDIRECTIONAL);
p0 = vcam_kmap_buf(db0, &km0);
} else {
p0 = vb2_plane_vaddr(vb, 0);
}
if (!p0) goto out_unmap;

if (vb->num_planes >= 2) {
db1 = vb->planes[1].dbuf;
if (!IS_ERR_OR_NULL(db1)) {
dma_buf_begin_cpu_access(db1, DMA_BIDIRECTIONAL);
p1 = vcam_kmap_buf(db1, &km1);
} else {
p1 = vb2_plane_vaddr(vb, 1);
}
}
if (vb->num_planes >= 3) {
db2 = vb->planes[2].dbuf;
if (!IS_ERR_OR_NULL(db2)) {
dma_buf_begin_cpu_access(db2, DMA_BIDIRECTIONAL);
p2 = vcam_kmap_buf(db2, &km2);
} else {
p2 = vb2_plane_vaddr(vb, 2);
}
}
if (vb->num_planes == 1 && yb >= st * sh_al + ((st * dh) >> 1))
uv_dst = p0 + (st * sh_al);
else if (vb->num_planes == 2)
uv_dst = p1;

seq = to_vb2_v4l2_buffer(vb)->sequence;
if (!seq) seq = (u32)atomic_inc_return(&vcam_frame_seq);
if (!vb->timestamp) vb->timestamp = ktime_get_boottime_ns();

pr_info_ratelimited("vcam_inj: dqbuf type=%u planes=%u y=%u (%ux%u st=%u) db0=%d\n",
    vb->vb2_queue->type, vb->num_planes, yb, dw, dh, st, !IS_ERR_OR_NULL(db0));

vcam_render_planes(slot, p0, uv_dst, (vb->num_planes >= 3) ? p1 : NULL,
   (vb->num_planes >= 3) ? p2 : NULL, dw, dh, st, seq);

out_unmap:
if (!IS_ERR_OR_NULL(db2)) { if (p2) vcam_kunmap_buf(db2, &km2); dma_buf_end_cpu_access(db2, DMA_BIDIRECTIONAL); }
if (!IS_ERR_OR_NULL(db1)) { if (p1) vcam_kunmap_buf(db1, &km1); dma_buf_end_cpu_access(db1, DMA_BIDIRECTIONAL); }
if (!IS_ERR_OR_NULL(db0)) { if (p0) vcam_kunmap_buf(db0, &km0); dma_buf_end_cpu_access(db0, DMA_BIDIRECTIONAL); }
atomic_dec(&slot->readers);
}
EXPORT_SYMBOL_GPL(vcam_inj_dqbuf_v4l2);

static int vcam_ensure_slot(int idx, size_t need) {
u8 *nb;
if (!vcam_prnu_ready) {
vcam_init_prnu();
vcam_prnu_ready = 1;
}
if (vcam_slots[idx].cap >= need && vcam_slots[idx].buf)
return 0;
if (atomic_read(&vcam_slots[idx].readers) != 0)
return -EBUSY;
nb = vmalloc(need);
if (!nb) return -ENOMEM;
vfree(vcam_slots[idx].buf);
vcam_slots[idx].buf = nb;
vcam_slots[idx].cap = need;
return 0;
}

static int vcam_ensure_rgb(size_t need) {
u8 *nb;
if (vcam_rgb_cap >= need && vcam_rgb_scratch)
return 0;
nb = vmalloc(need);
if (!nb) return -ENOMEM;
vfree(vcam_rgb_scratch);
vcam_rgb_scratch = nb;
vcam_rgb_cap = need;
return 0;
}

static ssize_t vcam_write(struct file *f, const char __user *ubuf, size_t cnt, loff_t *ppos) {
struct vcam_hdr hdr;
size_t need, slot_need;
int i, nxt = -1, rc;

if (cnt < sizeof(hdr)) return -EINVAL;
if (copy_from_user(&hdr, ubuf, sizeof(hdr))) return -EFAULT;
if (hdr.magic == VCAM_CTRL_MAGIC) {
struct vcam_ctrl ctrl;
if (cnt < sizeof(ctrl) || copy_from_user(&ctrl, ubuf, sizeof(ctrl))) return -EFAULT;
atomic_set(&vcam_zoom_q8, clamp_t(int, (int)ctrl.zoom_q8, 256, 1024));
atomic_set(&vcam_pan_x_q8, clamp_t(int, (int)ctrl.pan_x_q8, -256, 256));
atomic_set(&vcam_pan_y_q8, clamp_t(int, (int)ctrl.pan_y_q8, -256, 256));
if (ctrl.flag_mask) {
WRITE_ONCE(vcam_override_flags, ctrl.set_flags);
WRITE_ONCE(vcam_override_mask, ctrl.flag_mask);
}
return (ssize_t)cnt;
}
if (hdr.magic != VCAM_MAGIC) return -EINVAL;
if (!hdr.width || !hdr.height) {
WRITE_ONCE(vcam_active, 0);
WRITE_ONCE(vcam_override_mask, 0);
atomic_set(&vcam_zoom_q8, 256);
atomic_set(&vcam_pan_x_q8, 0);
atomic_set(&vcam_pan_y_q8, 0);
return (ssize_t)cnt;
}
if (hdr.width < 16U || hdr.height < 16U || hdr.width > VCAM_MAX_W || hdr.height > VCAM_MAX_H ||
    (hdr.width & 1U) || (hdr.height & 1U)) return -EINVAL;

slot_need = (size_t)hdr.width * hdr.height * 3U / 2U;
if (hdr.fmt == VCAM_FMT_NV12) need = slot_need;
else if (hdr.fmt == VCAM_FMT_RGB24) need = (size_t)hdr.width * hdr.height * 3U;
else if (hdr.fmt == VCAM_FMT_RGBA32) need = (size_t)hdr.width * hdr.height * 4U;
else return -EINVAL;
if (cnt < sizeof(hdr) + need) return -EINVAL;

mutex_lock(&vcam_write_lock);
for (i = 0; i < VCAM_NUM_SLOTS; i++) {
if (i != vcam_active_slot && atomic_read(&vcam_slots[i].readers) == 0) { nxt = i; break; }
}
if (nxt < 0) { mutex_unlock(&vcam_write_lock); return -EBUSY; }
rc = vcam_ensure_slot(nxt, slot_need);
if (rc) { mutex_unlock(&vcam_write_lock); return rc; }

if (hdr.fmt == VCAM_FMT_NV12) {
if (copy_from_user(vcam_slots[nxt].buf, ubuf + sizeof(hdr), need)) { mutex_unlock(&vcam_write_lock); return -EFAULT; }
} else {
rc = vcam_ensure_rgb(need);
if (rc) { mutex_unlock(&vcam_write_lock); return rc; }
if (copy_from_user(vcam_rgb_scratch, ubuf + sizeof(hdr), need)) { mutex_unlock(&vcam_write_lock); return -EFAULT; }
vcam_rgb_to_nv12(vcam_rgb_scratch, hdr.fmt == VCAM_FMT_RGBA32 ? 4U : 3U,
 vcam_slots[nxt].buf, hdr.width, hdr.height, !!(hdr.flags & VCAM_FLAG_BT709));
}
vcam_slots[nxt].width = hdr.width; vcam_slots[nxt].height = hdr.height;
vcam_slots[nxt].flags = hdr.flags; vcam_slots[nxt].stream_gen = hdr.stream_gen;
if (hdr.stream_gen != vcam_prev_gen) {
vcam_prev_gen = hdr.stream_gen;
vcam_start_jiffies = jiffies;
if (hdr.flags & VCAM_FLAG_FADE_TRANS) atomic_set(&vcam_fade_rem, 6);
if (hdr.flags & VCAM_FLAG_AF_PULSE) atomic_set(&vcam_af_rem, 8);
}
smp_wmb();
WRITE_ONCE(vcam_active_slot, nxt);
WRITE_ONCE(vcam_last_jiffies, jiffies);
WRITE_ONCE(vcam_active, 1);
mutex_unlock(&vcam_write_lock);
return (ssize_t)cnt;
}

static const struct file_operations vcam_fops = { .owner = THIS_MODULE, .write = vcam_write };
static struct miscdevice vcam_misc = { .minor = MISC_DYNAMIC_MINOR, .name = "vcam_inj", .fops = &vcam_fops, .mode = 0600 };

static int __init vcam_inj_init(void) {
int ret = misc_register(&vcam_misc);
if (!ret)
atomic_set(&vcam_ready, 1);
return ret;
}
device_initcall(vcam_inj_init);
