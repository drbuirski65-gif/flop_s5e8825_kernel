/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _VB2_S5E8825_H
#define _VB2_S5E8825_H

#include <linux/types.h>
#include <media/videobuf2-core.h>

void vb2_s5e8825_dqbuf_v4l2(struct vb2_buffer *vb);
void vb2_s5e8825_track_fmt(struct vb2_queue *q, u32 w, u32 h,
u32 stride, u32 pixfmt, u32 num_planes);
void vb2_s5e8825_queue_off(struct vb2_queue *q);
void vb2_s5e8825_queue_release(struct vb2_queue *q);
bool vb2_s5e8825_is_active(void);

struct dma_buf;
void vb2_s5e8825_dqbuf_dbufs(const char *vname, u32 vid, struct dma_buf **dbufs,
  const u32 *sizes, u32 num_planes);

#endif /* _VB2_S5E8825_H */
