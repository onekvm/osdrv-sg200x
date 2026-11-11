/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _CVI_VENC_V4L2_H
#define _CVI_VENC_V4L2_H

struct device;

/*
 * VENC channels driven by the V4L2 encoders. A claimed channel's character
 * device refuses to open, and an open character device keeps its channel
 * from the V4L2 encoders. Claims start from the highest channel.
 */
int cvi_vc_drv_venc_claim(void);
void cvi_vc_drv_venc_unclaim(int chn);

#ifdef CVI_VENC_V4L2
void cvi_venc_v4l2_register(struct device *dev);
void cvi_venc_v4l2_unregister(void);
#else
static inline void cvi_venc_v4l2_register(struct device *dev) {}
static inline void cvi_venc_v4l2_unregister(void) {}
#endif
#endif
