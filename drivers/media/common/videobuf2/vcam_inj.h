/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _VCAM_INJ_H
#define _VCAM_INJ_H

#include <linux/types.h>
#include <media/videobuf2-core.h>

void vcam_inj_dqbuf_v4l2(struct vb2_buffer *vb);
void vcam_inj_track_fmt(struct vb2_queue *q, u32 w, u32 h,
u32 stride, u32 pixfmt, u32 num_planes);
void vcam_inj_queue_off(struct vb2_queue *q);
void vcam_inj_queue_release(struct vb2_queue *q);
bool vcam_inj_is_active(void);


struct dma_buf;
void vcam_inj_dqbuf_dbufs(const char *vname, u32 vid, struct dma_buf **dbufs,
			  const u32 *sizes, u32 num_planes);

#endif /* _VCAM_INJ_H */
