/* SPDX-License-Identifier: GPL-2.0 */
/*
 * V4L2 capture node for the VI YUV bypass path (vi_v4l2.c) and the vi.c
 * services it uses.
 */
#ifndef __VI_V4L2_H__
#define __VI_V4L2_H__

#include <linux/types.h>

struct cvi_vi_dev;
struct vb_s;

/* vi.c: exclusive VI ownership against the character device. */
int vi_v4l2_acquire(struct cvi_vi_dev *vdev);
void vi_v4l2_release(struct cvi_vi_dev *vdev);
/* vi.c: MIPI-rx (CIF) command with a kernel pointer argument. */
int vi_cif_ctrl(u32 cmd, void *arg);

#ifdef CVI_VI_V4L2
int vi_v4l2_register(struct cvi_vi_dev *vdev);
void vi_v4l2_unregister(void);
/*
 * Called by the VI event thread for every completed channel buffer.  Returns
 * true when the V4L2 stream took the block (and its reference).
 */
bool vi_v4l2_frame_done(struct vb_s *vb);
#else
static inline int vi_v4l2_register(struct cvi_vi_dev *vdev) { return 0; }
static inline void vi_v4l2_unregister(void) { }
static inline bool vi_v4l2_frame_done(struct vb_s *vb) { return false; }
#endif

#endif /* __VI_V4L2_H__ */
