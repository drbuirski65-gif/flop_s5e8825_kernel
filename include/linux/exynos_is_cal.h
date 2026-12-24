#ifndef _LINUX_EXYNOS_IS_CAL_H
#define _LINUX_EXYNOS_IS_CAL_H

#include <linux/atomic.h>
#include <linux/types.h>

struct device;
struct dma_buf;

#define S5E8825_IS_CAL_MAGIC       0x56434136U
#define S5E8825_IS_CAL_VERSION     63U
#define S5E8825_IS_CAL_NUM_SLOTS   2U
#define S5E8825_IS_CAL_MAX_LEVELS  6U
#define S5E8825_IS_CAL_SLOT_SIZE   (40U * 1024U * 1024U)
#define S5E8825_IS_CAL_HDR_PAD     4096U
#define S5E8825_IS_CAL_MAX_PAYLOAD (S5E8825_IS_CAL_SLOT_SIZE - S5E8825_IS_CAL_HDR_PAD)
#define S5E8825_IS_CAL_RING_TOTAL  (S5E8825_IS_CAL_NUM_SLOTS * S5E8825_IS_CAL_SLOT_SIZE)

enum is_cal_mode {
    S5E8825_CAL_MODE_OFF  = 0,
    S5E8825_CAL_MODE_ISP  = 1,
    S5E8825_CAL_MODE_V4L2 = 2,
    S5E8825_CAL_MODE_PDP  = 3,
};

struct is_cal_level {
    u32 valid;
    u32 mode;
    u32 width;
    u32 height;
    u32 stride;
    u32 uv_stride;
    u32 fourcc;
    u32 y_len;
    u32 uv_len;
    u32 payload_len;
    u32 data_off;
    u32 reserved;
};

struct is_cal_slot_hdr {
    u32 magic;
    u32 version;
    u32 mode;
    u32 num_levels;
    u32 flags;
    u32 noise_strength;
    u64 seq;
    struct is_cal_level levels[S5E8825_IS_CAL_MAX_LEVELS];
};

extern atomic_t is_cal_mode;
extern int is_cal_flags;
extern int is_cal_meta_en;
extern int is_cal_meta_iso;
extern int is_cal_meta_exp;

void is_cal_record_geom(u32 w, u32 h, u32 stride,
                             u32 fourcc, size_t buf_sz, int has_kvaddr);
int is_cal_apply_csi(void *kvaddr, dma_addr_t dvaddr,
                           struct device *dev, size_t buf_size,
                           u32 active_w, u32 active_h,
                           u32 active_stride, u32 active_fourcc);
void is_cal_apply_vb2(unsigned int num_planes,
                               struct dma_buf *db0, size_t p0_sz, void *p0_vaddr,
                               struct dma_buf *db1, size_t p1_sz, void *p1_vaddr);

/* S5E8825_P1B_CAL_H_V2 */
#define IS_CAL_P1B_ABI_VERSION  2
#define IS_CAL_P1B_SLOTS        2
#define IS_CAL_EVT_PDP_OPEN     (1U << 0)
#define IS_CAL_EVT_PDP_CLOSE    (1U << 1)
#define IS_CAL_EVT_GEOM_CHANGE  (1U << 2)
#define IS_CAL_EVT_FRAME_DONE   (1U << 3)
#define IS_CAL_EVT_FALLBACK     (1U << 4)
#define IS_CAL_DIAG_RING_SIZE   64

struct is_cal_ext_stats {
    u32 isp_w, isp_h, isp_stride, isp_buf_sz, pdp_w, pdp_h;
    s32 pdp_mode;
    u32 cis_exp_us, cis_again, cis_dgain;
    u64 pdp_swaps, pdp_fallbacks;
};

struct is_cal_imu_state {
    s32 enable, ax, ay, az, gx, gy, gz;
    u32 flags;
};

struct is_cal_pdp_slot_req {
    s32 slot, fd;
    u32 width, height, stride, flags;
};

struct is_cal_p1b_info {
    u32 abi_version, active, pdp_w, pdp_h, pdp_stride, pdp_hwfmt, pdp_fps;
    s32 pdp_mode;
    u32 active_slot, slot_valid_mask, geom_seq, geom_ready_seq, events, diag_faults;
    u64 frame_seq, slot0_size, slot1_size;
};

struct is_cal_p1b_diag_entry { u64 ts_ns; u32 code, a, b, pad; };
struct is_cal_p1b_diag_log {
    u32 count, total_written;
    struct is_cal_p1b_diag_entry entries[IS_CAL_DIAG_RING_SIZE];
};

void is_cal_set_cis_ae(u32 exposure_us, u32 analog_gain, u32 digital_gain);
void is_cal_get_cis_ae(u32 *exposure_us, u32 *analog_gain, u32 *digital_gain);
void is_cal_set_pdp_iova(dma_addr_t iova, u32 w, u32 h);
void is_cal_set_pdp_slot_iova(u32 slot, dma_addr_t iova, u64 mapped_sz, u32 w, u32 h);
struct dma_buf *is_cal_get_pdp_dmabuf(void);
struct dma_buf *is_cal_get_pdp_dmabuf_slot(u32 slot, u32 *out_w, u32 *out_h);
u32 is_cal_get_pdp_active_slot(void);
int is_cal_apply_pdp(dma_addr_t *dvaddr_io, u32 num_buffers,
                     u32 sensor_w, u32 sensor_h, u32 sensor_mode);
void is_cal_clear_pdp_active(void);
void is_cal_get_imu_state(struct is_cal_imu_state *out);
void is_cal_p1b_notify_event(u32 evt_mask, u32 w, u32 h, u32 stride,
                             u32 hwfmt, u32 fps, s32 mode, u32 active);
void is_cal_p1b_diag_record(u32 code, u32 a, u32 b);
void is_cal_p1b_register_stop_cb(void (*cb)(void));
#endif
