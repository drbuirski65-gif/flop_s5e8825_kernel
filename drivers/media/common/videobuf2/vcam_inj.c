// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/mutex.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/videodev2.h>
#include <media/videobuf2-core.h>

#define VCAM_MAX_FRAME_SIZE (8U * 1024U * 1024U)
#define VCAM_DEFAULT_FRAME_SIZE (1280U * 720U * 3U / 2U)

static unsigned int vcam_frame_size = VCAM_DEFAULT_FRAME_SIZE;
module_param(vcam_frame_size, uint, 0644);

static DEFINE_MUTEX(vcam_mutex);
static u8 *vcam_ready_buf;
static u8 *vcam_stage_buf;
static size_t vcam_stage_off;
static bool vcam_active;

void vcam_inj_hook(struct vb2_buffer *vb);

static int vcam_ensure_buffers(void)
{
if (!vcam_ready_buf) {
vzalloc(VCAM_MAX_FRAME_SIZE);
 -ENOMEM;
}
if (!vcam_stage_buf) {
(!vcam_stage_buf)
 -ENOMEM;
}
return 0;
}

static int vcam_open(struct inode *inode, struct file *file)
{
int ret;

mutex_lock(&vcam_mutex);
ret = vcam_ensure_buffers();
vcam_stage_off = 0;
mutex_unlock(&vcam_mutex);
return ret;
}

static int vcam_release(struct inode *inode, struct file *file)
{
mutex_lock(&vcam_mutex);
WRITE_ONCE(vcam_active, false);
vcam_stage_off = 0;
mutex_unlock(&vcam_mutex);
return 0;
}
