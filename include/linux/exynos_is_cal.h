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

/* S5E8825_P1B_CAL_H */
struct is_cal_ext_stats {
    u32 isp_w;
    u32 isp_h;
    u32 isp_stride;
    u32 isp_buf_sz;
    u32 pdp_w;
    u32 pdp_h;
    s32 pdp_mode;
    u32 cis_exp_us;
    u32 cis_again;
    u32 cis_dgain;
    u64 pdp_swaps;
    u64 pdp_fallbacks;
};

struct is_cal_imu_state {
    s32 enable;
    s32 ax;
    s32 ay;
    s32 az;
    s32 gx;
    s32 gy;
    s32 gz;
    u32 flags;
};

void is_cal_set_cis_ae(u32 exposure_us, u32 analog_gain, u32 digital_gain);
void is_cal_get_cis_ae(u32 *exposure_us, u32 *analog_gain, u32 *digital_gain);
void is_cal_set_pdp_iova(dma_addr_t iova, u32 w, u32 h);
struct dma_buf *is_cal_get_pdp_dmabuf(void);
int is_cal_apply_pdp(dma_addr_t *dvaddr_io, u32 num_buffers,
                     u32 sensor_w, u32 sensor_h, u32 sensor_mode);
void is_cal_clear_pdp_active(void);
void is_cal_get_imu_state(struct is_cal_imu_state *out);
#endif
