/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _VPSS_V4L2_H_
#define _VPSS_V4L2_H_

#include <linux/types.h>
#include <linux/cvi_comm_vpss.h>

struct device;
struct cvi_vip_dev;

/* vpss_core.c: the first user enables the clocks and initializes the scalers. */
int vpss_core_open(struct cvi_vip_dev *dev);
void vpss_core_close(struct cvi_vip_dev *dev);

/*
 * vpss.c: groups created for the V4L2 node. They are taken from the top so
 * the low groups cvi_mpi users pick stay free, and the character device
 * cannot address them (EPERM).
 */
int vpss_create_kernel_grp(const VPSS_GRP_ATTR_S *attr);
void vpss_destroy_kernel_grp(int grp);
bool vpss_grp_kernel_owned(int grp);

#ifdef CVI_VPSS_V4L2
void vpss_v4l2_register(struct device *dev, struct cvi_vip_dev *vip);
void vpss_v4l2_unregister(void);
/* VPSS thread: the job of a kernel group ended; @ok when the output was written. */
void vpss_v4l2_job_done(int grp, bool ok);
#else
static inline void vpss_v4l2_register(struct device *dev, struct cvi_vip_dev *vip) {}
static inline void vpss_v4l2_unregister(void) {}
static inline void vpss_v4l2_job_done(int grp, bool ok) {}
#endif

#endif /* _VPSS_V4L2_H_ */
