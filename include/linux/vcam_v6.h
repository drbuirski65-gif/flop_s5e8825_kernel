#ifndef _LINUX_VCAM_V6_H
#define _LINUX_VCAM_V6_H

#include <linux/atomic.h>
#include <linux/types.h>

struct device;
struct dma_buf;

#define VCAM_V6_MAGIC       0x56434136U
#define VCAM_V6_VERSION     63U
#define VCAM_V6_NUM_SLOTS   2U
#define VCAM_V6_MAX_LEVELS  6U
#define VCAM_V6_SLOT_SIZE   (40U * 1024U * 1024U)
#define VCAM_V6_HDR_PAD     4096U
#define VCAM_V6_MAX_PAYLOAD (VCAM_V6_SLOT_SIZE - VCAM_V6_HDR_PAD)
#define VCAM_V6_RING_TOTAL  (VCAM_V6_NUM_SLOTS * VCAM_V6_SLOT_SIZE)

enum vcam_v6_mode {
    VCAM_MODE_OFF  = 0,
    VCAM_MODE_ISP  = 1,
    VCAM_MODE_V4L2 = 2,
};

struct vcam_v6_level {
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

struct vcam_v6_slot_hdr {
    u32 magic;
    u32 version;
    u32 mode;
    u32 num_levels;
    u32 flags;
    u32 noise_strength;
    u64 seq;
    struct vcam_v6_level levels[VCAM_V6_MAX_LEVELS];
};

extern atomic_t vcam_v6_mode;
extern int vcam_v6_p2_flags;
extern int vcam_v6_meta_enable;
extern int vcam_v6_meta_iso;
extern int vcam_v6_meta_exp_us;

void vcam_v6_record_isp_geom(u32 w, u32 h, u32 stride,
                             u32 fourcc, size_t buf_sz, int has_kvaddr);
int vcam_v6_inject_csi_raw(void *kvaddr, dma_addr_t dvaddr,
                           struct device *dev, size_t buf_size,
                           u32 active_w, u32 active_h,
                           u32 active_stride, u32 active_fourcc);
void vcam_v6_inject_vb2_planes(unsigned int num_planes,
                               struct dma_buf *db0, size_t p0_sz, void *p0_vaddr,
                               struct dma_buf *db1, size_t p1_sz, void *p1_vaddr);
#endif
