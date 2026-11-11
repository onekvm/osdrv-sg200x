// SPDX-License-Identifier: GPL-2.0
/*
 * V4L2 capture node for the SG200x VI YUV bypass path.
 *
 * "soph-vi" captures from MIPI-rx (CIF) through the VI YUV bypass DMA, the
 * path the LT6911 HDMI bridge feeds: packed UYVY as received, or NV21/NV12
 * that the CSI bridge converts from 4:2:2 while writing (two DMA channels,
 * chroma averaged over line pairs), which the encoders take without VPSS.
 * The bridge (timing, EDID, I2C) stays in user space, which sets the active
 * size with S_FMT before STREAMON.  STREAMON programs CIF and the VI device, pipe and channel
 * through the in-kernel SDK layer; no vendor user-space library is involved.
 *
 * Buffers are vb2 ION buffers (onekvm_vb2_ion.h).  STREAMON wraps all of
 * them in an external VB pool attached to VI channel 0.  A queued buffer's
 * block is released to the pool, VI takes it for a coming frame, and the VI
 * event thread returns the filled block through vi_v4l2_frame_done().  While
 * user space owns a buffer the node holds its block reference, so VI never
 * writes into it.
 *
 * VI belongs either to this node while it streams or to the character
 * device (cvi_mpi), never both; the other side gets EBUSY.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>

#include <vi_defines.h>
#include <vi_sdk_layer.h>
#include <linux/cvi_vi_ctx.h>
#include <linux/cif_uapi.h>
#include <vb.h>
#include <vi_v4l2.h>
#include <onekvm_vb2_ion.h>

#define SVI_NAME	"soph-vi"
#define SVI_MIN_W	64
#define SVI_MIN_H	64
#define SVI_MAX_W	2880
#define SVI_MAX_H	2160
#define SVI_DEF_W	1920
#define SVI_DEF_H	1080
#define SVI_DEF_FPS	60
#define SVI_MAX_FPS	240
/* VI keeps two buffers queued to the DMA; user space needs at least one. */
#define SVI_MIN_QUEUED	2
#define SVI_MAX_BUFS	VB2_MAX_FRAME	/* vb2 requires at least this many */

#define SVI_MIPI_DEV	0
#define SVI_VI_DEV	0
#define SVI_VI_PIPE	0
#define SVI_VI_CHN	0

extern struct cvi_vi_ctx *gViCtx;

struct svi_slot {
	struct vb_s *blk;	/* this buffer's block while the pool exists */
	bool held;		/* the node holds the block reference */
	bool in_driver;		/* queued by user space, not yet returned */
};

struct svi_dev {
	struct v4l2_device v4l2;
	struct video_device vfd;
	struct vb2_queue queue;
	struct mutex lock;		/* ioctls and the queue */
	struct cvi_vi_dev *vi;

	struct v4l2_pix_format fmt;
	u32 fps;

	spinlock_t slock;		/* the fields below, against the VI thread */
	bool streaming;
	VB_POOL pool;
	unsigned int nbufs;
	struct svi_slot slot[SVI_MAX_BUFS];
	bool seq_valid;
	u32 seq_base;
	u32 seq_last;

	atomic64_t frames;
	atomic64_t dropped;
	u32 vb_fail_base;
};

static struct svi_dev *svi_dev;

/* ---- formats ------------------------------------------------------------ */

static const u32 svi_formats[] = { V4L2_PIX_FMT_UYVY, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV12 };

static bool svi_semiplanar(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV21 || fourcc == V4L2_PIX_FMT_NV12;
}

static PIXEL_FORMAT_E svi_pixel_format(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV21 ? PIXEL_FORMAT_NV21 :
	       fourcc == V4L2_PIX_FMT_NV12 ? PIXEL_FORMAT_NV12 : PIXEL_FORMAT_UYVY;
}

/*
 * UYVY: the bypass DMA advances by a 16-byte aligned packed line.
 * NV21/NV12: VI's own frame layout (base_get_frame_info, 64-byte aligned
 * lines, chroma right after the luma plane), which the DMA is set up to write.
 */
static void svi_fill_fmt(struct v4l2_pix_format *f)
{
	f->width = clamp_t(u32, ALIGN(f->width, 2), SVI_MIN_W, SVI_MAX_W);
	f->height = clamp_t(u32, f->height, SVI_MIN_H, SVI_MAX_H);
	if (!svi_semiplanar(f->pixelformat))
		f->pixelformat = V4L2_PIX_FMT_UYVY;
	f->field = V4L2_FIELD_NONE;
	if (svi_semiplanar(f->pixelformat)) {
		f->height = ALIGN(f->height, 2);
		f->bytesperline = ALIGN(f->width, 64);
		f->sizeimage = f->bytesperline * f->height * 3 / 2;
	} else {
		f->bytesperline = ALIGN(f->width * 2, 16);
		f->sizeimage = f->bytesperline * f->height;
	}
	f->colorspace = V4L2_COLORSPACE_REC709;
	f->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->quantization = V4L2_QUANTIZATION_DEFAULT;
	f->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->flags = 0;
	f->priv = 0;
}

/* Room for VI's own 64-byte aligned line as well. */
static unsigned int svi_alloc_size(const struct v4l2_pix_format *f)
{
	return PAGE_ALIGN(max_t(u32, f->sizeimage, ALIGN(f->width * 2, 64) * f->height));
}

/* ---- VI programming ----------------------------------------------------- */

static int svi_setup_cif(u32 w, u32 h)
{
	struct combo_dev_attr_s attr = {
		.input_mode = INPUT_MODE_MIPI,
		.mac_clk = RX_MAC_CLK_600M,
		.mclk = { .cam = 0, .freq = CAMPLL_FREQ_NONE },
		.mipi_attr = {
			.raw_data_type = YUV422_8BIT,
			.lane_id = { 2, 4, 3, 1, 0 },
			.wdr_mode = CVI_MIPI_WDR_MODE_NONE,
			.dphy = { .enable = 1, .hs_settle = 8 },
		},
		.devno = SVI_MIPI_DEV,
		.img_size = { .width = w, .height = h },
	};
	u32 devno = SVI_MIPI_DEV;
	int ret;

	ret = vi_cif_ctrl(CVI_MIPI_RESET_MIPI, &devno);
	if (ret)
		return ret;
	return vi_cif_ctrl(CVI_MIPI_SET_DEV_ATTR, &attr);
}

static int svi_setup_vi(struct svi_dev *svi)
{
	struct cvi_isp_snr_info *si = &svi->vi->snr_info[ISP_PRERAW_A];
	u32 w = svi->fmt.width, h = svi->fmt.height;
	VI_DEV_ATTR_S dev = {
		.enIntfMode = VI_MODE_MIPI_YUV422,
		.enWorkMode = VI_WORK_MODE_1Multiplex,
		.enScanMode = VI_SCAN_PROGRESSIVE,
		.as32AdChnId = { -1, -1, -1, -1 },
		.enDataSeq = VI_DATA_SEQ_UYVY,
		.stSynCfg = {
			.enVsync = VI_VSYNC_PULSE,
			.enVsyncNeg = VI_VSYNC_NEG_LOW,
			.enHsync = VI_HSYNC_VALID_SINGNAL,
			.enHsyncNeg = VI_HSYNC_NEG_HIGH,
			.enVsyncValid = VI_VSYNC_VALID_SIGNAL,
			.enVsyncValidNeg = VI_VSYNC_VALID_NEG_HIGH,
			.stTimingBlank = { .u32HsyncAct = w, .u32VsyncVact = h },
		},
		.enInputDataType = VI_DATA_TYPE_YUV,
		.stSize = { .u32Width = w, .u32Height = h },
		.stWDRAttr = { .enWDRMode = WDR_MODE_NONE, .u32CacheLine = h },
		.enBayerFormat = BAYER_FORMAT_BG,
		.snrFps = svi->fps,
	};
	VI_PIPE_ATTR_S pipe = {
		.u32MaxW = w,
		.u32MaxH = h,
		.enPixFmt = PIXEL_FORMAT_RGB_BAYER_12BPP,
		.enCompressMode = COMPRESS_MODE_NONE,
		.enBitWidth = DATA_BITWIDTH_12,
		.bNrEn = CVI_TRUE,
		.stFrameRate = { .s32SrcFrameRate = -1, .s32DstFrameRate = -1 },
		.bYuvBypassPath = CVI_TRUE,
	};
	VI_CHN_ATTR_S chn = {
		.stSize = { .u32Width = w, .u32Height = h },
		.enPixelFormat = svi_pixel_format(svi->fmt.pixelformat),
		.enDynamicRange = DYNAMIC_RANGE_SDR8,
		.enVideoFormat = VIDEO_FORMAT_LINEAR,
		.enCompressMode = COMPRESS_MODE_NONE,
		.stFrameRate = { .s32SrcFrameRate = -1, .s32DstFrameRate = -1 },
	};
	int ret;

	/* What the ISP library would send with VI_IOCTL_SET_SNR_INFO. */
	memset(si, 0, sizeof(*si));
	si->raw_num = ISP_PRERAW_A;
	si->snr_fmt.frm_num = 1;
	si->snr_fmt.img_size[0].width = w;
	si->snr_fmt.img_size[0].height = h;
	si->snr_fmt.img_size[0].active_w = w;
	si->snr_fmt.img_size[0].active_h = h;
	si->snr_fmt.img_size[0].max_width = w;
	si->snr_fmt.img_size[0].max_height = h;

	/* cvi_mpi order: the device (and its MAC clock) before MIPI-rx. */
	if (vi_set_dev_attr(SVI_VI_DEV, &dev) || vi_enable_dev(SVI_VI_DEV))
		return -EIO;
	ret = svi_setup_cif(w, h);
	if (ret)
		return ret;
	if (vi_create_pipe(SVI_VI_PIPE, &pipe) || vi_start_pipe(SVI_VI_PIPE) ||
	    vi_set_chn_attr(SVI_VI_PIPE, SVI_VI_CHN, &chn))
		return -EIO;
	/* A YUV source goes VI offline to the scaler (CVI_SYS_Init's mode). */
	svi->vi->ctx.isp_pipe_cfg[ISP_PRERAW_A].is_offline_scaler = true;
	/* NV21/NV12: the CSI bridge converts while writing (vi.c, scene ctrl). */
	svi->vi->yuv420_fmt = svi_semiplanar(svi->fmt.pixelformat) ? chn.enPixelFormat : 0;
	return 0;
}

static int svi_slot_of(struct svi_dev *svi, u64 paddr, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(&svi->queue, i);

		if (vb && ovb_plane_paddr(vb, 0) == paddr)
			return i;
	}
	return -1;
}

static int svi_create_pool(struct svi_dev *svi, unsigned int n)
{
	struct cvi_vb_pool_ex_cfg *cfg;
	unsigned int i;
	int ret;

	cfg = kzalloc(sizeof(*cfg), GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;
	cfg->blk_cnt = n;
	for (i = 0; i < n; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(&svi->queue, i);

		if (!vb) {
			kfree(cfg);
			return -EINVAL;
		}
		cfg->au64PhyAddr[i][0] = ovb_plane_paddr(vb, 0);
	}
	ret = vb_create_kernel_pool(cfg);
	svi->pool = ret ? VB_INVALID_POOLID : cfg->pool_id;
	kfree(cfg);
	if (ret)
		return ret;

	/* Hold every block; queued buffers are handed to VI afterwards. */
	for (i = 0; i < n; i++) {
		VB_BLK blk = vb_get_block_with_id(svi->pool, 0, CVI_ID_USER);
		struct vb_s *vb = (struct vb_s *)(uintptr_t)blk;
		int idx;

		if (blk == VB_INVALID_HANDLE)
			return -ENOMEM;
		idx = svi_slot_of(svi, vb->phy_addr, n);
		if (idx < 0 || svi->slot[idx].blk) {
			vb_release_block(blk);
			return -EINVAL;
		}
		svi->slot[idx].blk = vb;
		svi->slot[idx].held = true;
	}
	return 0;
}

/* Undo whatever svi_vi_start() reached.  VI must not be writing any more. */
static void svi_vi_teardown(struct svi_dev *svi, bool chn_on)
{
	MMF_CHN_S chn = { .enModId = CVI_ID_VI, .s32DevId = SVI_VI_PIPE, .s32ChnId = SVI_VI_CHN };
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&svi->slock, flags);
	svi->streaming = false;
	spin_unlock_irqrestore(&svi->slock, flags);

	if (chn_on)
		vi_disable_chn(SVI_VI_CHN);
	else
		gViCtx->total_chn_num = 0;	/* release must not stop a never started stream */
	vi_free_ion_buf(svi->vi);

	if (svi->pool != VB_INVALID_POOLID) {
		vb_cancel_block(chn, 0, svi->pool);
		vi_detach_vb_pool(SVI_VI_PIPE, SVI_VI_CHN);
	}
	for (i = 0; i < ARRAY_SIZE(svi->slot); i++) {
		struct svi_slot *s = &svi->slot[i];

		if (s->blk && s->held)
			vb_release_block((VB_BLK)(uintptr_t)s->blk);
		s->blk = NULL;
		s->held = false;
	}
	if (svi->pool != VB_INVALID_POOLID) {
		if (vb_destroy_pool(svi->pool))
			v4l2_err(&svi->v4l2, "VB pool %u still in use\n", svi->pool);
		svi->pool = VB_INVALID_POOLID;
	}
	vb_kernel_put();
	svi->vi->yuv420_fmt = 0;	/* cvi_mpi keeps packed output */
	vi_v4l2_release(svi->vi);
}

static int svi_vi_start(struct svi_dev *svi)
{
	unsigned int n = vb2_get_num_buffers(&svi->queue);
	unsigned long flags;
	unsigned int i;
	int ret;

	if (n > SVI_MAX_BUFS || n > VB_POOL_MAX_BLK)
		return -EINVAL;
	ret = vi_v4l2_acquire(svi->vi);
	if (ret)
		return ret;
	vi_sdk_bind_dev(svi->vi);
	ret = vb_kernel_get();
	if (ret) {
		vi_v4l2_release(svi->vi);
		return ret;
	}
	svi->pool = VB_INVALID_POOLID;

	ret = svi_setup_vi(svi);
	if (ret)
		goto err;
	ret = svi_create_pool(svi, n);
	if (ret)
		goto err;

	spin_lock_irqsave(&svi->slock, flags);
	svi->nbufs = n;
	svi->seq_valid = false;
	svi->streaming = true;
	spin_unlock_irqrestore(&svi->slock, flags);

	for (i = 0; i < n; i++) {
		struct svi_slot *s = &svi->slot[i];

		if (s->in_driver) {
			s->held = false;
			vb_release_block((VB_BLK)(uintptr_t)s->blk);
		}
	}
	vi_attach_vb_pool(SVI_VI_PIPE, SVI_VI_CHN, svi->pool);

	svi->vb_fail_base = gViCtx->chnStatus[SVI_VI_CHN].u32VbFail;
	ret = vi_get_ion_buf(svi->vi);
	if (ret)
		goto err;
	if (vi_enable_chn(SVI_VI_CHN)) {
		ret = -EIO;
		goto err;
	}
	return 0;
err:
	svi_vi_teardown(svi, false);
	return ret;
}

/* ---- frame delivery ----------------------------------------------------- */

bool vi_v4l2_frame_done(struct vb_s *blk)
{
	struct svi_dev *svi = READ_ONCE(svi_dev);
	struct vb2_v4l2_buffer *vbuf;
	struct vb2_buffer *vb;
	unsigned long flags;
	bool taken = false;
	unsigned int i;
	u32 seq;

	if (!svi)
		return false;

	spin_lock_irqsave(&svi->slock, flags);
	if (!svi->streaming)
		goto out;
	for (i = 0; i < svi->nbufs; i++)
		if (svi->slot[i].blk == blk)
			break;
	if (i == svi->nbufs || svi->slot[i].held || !svi->slot[i].in_driver)
		goto out;
	vb = vb2_get_buffer(&svi->queue, i);
	if (!vb)
		goto out;

	if (!svi->seq_valid) {
		svi->seq_base = blk->buf.frm_num;
		svi->seq_last = blk->buf.frm_num - 1;
		svi->seq_valid = true;
	}
	seq = blk->buf.frm_num - svi->seq_base;
	if (blk->buf.frm_num - svi->seq_last > 1)
		atomic64_add(blk->buf.frm_num - svi->seq_last - 1, &svi->dropped);
	svi->seq_last = blk->buf.frm_num;

	svi->slot[i].held = true;
	svi->slot[i].in_driver = false;
	vbuf = to_vb2_v4l2_buffer(vb);
	vbuf->sequence = seq;
	vbuf->field = V4L2_FIELD_NONE;
	vb->timestamp = blk->buf.u64PTS * NSEC_PER_USEC;
	vb2_set_plane_payload(vb, 0, svi->fmt.sizeimage);
	vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
	atomic64_inc(&svi->frames);
	taken = true;
out:
	spin_unlock_irqrestore(&svi->slock, flags);
	return taken;
}

/* ---- vb2 ---------------------------------------------------------------- */

static int svi_queue_setup(struct vb2_queue *q, unsigned int *nbuf, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct svi_dev *svi = vb2_get_drv_priv(q);
	unsigned int size = svi_alloc_size(&svi->fmt);

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int svi_buf_prepare(struct vb2_buffer *vb)
{
	struct svi_dev *svi = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < svi_alloc_size(&svi->fmt))
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, svi->fmt.sizeimage);
	return 0;
}

static void svi_buf_queue(struct vb2_buffer *vb)
{
	struct svi_dev *svi = vb2_get_drv_priv(vb->vb2_queue);
	struct svi_slot *s = &svi->slot[vb->index];
	struct vb_s *blk = NULL;
	unsigned long flags;

	spin_lock_irqsave(&svi->slock, flags);
	s->in_driver = true;
	if (svi->streaming && s->held) {
		s->held = false;
		blk = s->blk;
	}
	spin_unlock_irqrestore(&svi->slock, flags);

	/* May hand the block to a VI channel waiting for one. */
	if (blk)
		vb_release_block((VB_BLK)(uintptr_t)blk);
}

static void svi_return_all(struct svi_dev *svi, enum vb2_buffer_state state)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(svi->slot); i++) {
		struct vb2_buffer *vb;

		if (!svi->slot[i].in_driver)
			continue;
		svi->slot[i].in_driver = false;
		vb = vb2_get_buffer(&svi->queue, i);
		if (vb)
			vb2_buffer_done(vb, state);
	}
}

static int svi_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct svi_dev *svi = vb2_get_drv_priv(q);
	int ret;

	ret = svi_vi_start(svi);
	if (ret) {
		v4l2_err(&svi->v4l2, "start %ux%u failed: %d\n",
			 svi->fmt.width, svi->fmt.height, ret);
		svi_return_all(svi, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	v4l2_info(&svi->v4l2, "streaming %ux%u %.4s, %u buffers\n",
		  svi->fmt.width, svi->fmt.height, (const char *)&svi->fmt.pixelformat,
		  svi->nbufs);
	return 0;
}

static void svi_stop_streaming(struct vb2_queue *q)
{
	struct svi_dev *svi = vb2_get_drv_priv(q);

	svi_vi_teardown(svi, true);
	svi_return_all(svi, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops svi_qops = {
	.queue_setup = svi_queue_setup,
	.buf_prepare = svi_buf_prepare,
	.buf_queue = svi_buf_queue,
	.start_streaming = svi_start_streaming,
	.stop_streaming = svi_stop_streaming,
};

/* ---- ioctls ------------------------------------------------------------- */

static int svi_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "soph_vi", sizeof(cap->driver));
	strscpy(cap->card, SVI_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:soph-vi", sizeof(cap->bus_info));
	return 0;
}

static int svi_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(svi_formats))
		return -EINVAL;
	f->pixelformat = svi_formats[f->index];
	return 0;
}

static int svi_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct svi_dev *svi = video_drvdata(file);

	f->fmt.pix = svi->fmt;
	return 0;
}

static int svi_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	svi_fill_fmt(&f->fmt.pix);
	return 0;
}

static int svi_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct svi_dev *svi = video_drvdata(file);

	if (vb2_is_busy(&svi->queue))
		return -EBUSY;
	svi_fill_fmt(&f->fmt.pix);
	svi->fmt = f->fmt.pix;
	return 0;
}

static int svi_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || (fs->pixel_format != V4L2_PIX_FMT_UYVY &&
			  !svi_semiplanar(fs->pixel_format)))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = SVI_MIN_W;
	fs->stepwise.max_width = SVI_MAX_W;
	fs->stepwise.step_width = 2;
	fs->stepwise.min_height = SVI_MIN_H;
	fs->stepwise.max_height = SVI_MAX_H;
	fs->stepwise.step_height = svi_semiplanar(fs->pixel_format) ? 2 : 1;
	return 0;
}

static int svi_g_parm(struct file *file, void *fh, struct v4l2_streamparm *p)
{
	struct svi_dev *svi = video_drvdata(file);

	if (p->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	memset(&p->parm.capture, 0, sizeof(p->parm.capture));
	p->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.capture.timeperframe.numerator = 1;
	p->parm.capture.timeperframe.denominator = svi->fps;
	return 0;
}

/* The source sets the frame rate; this only sizes VI's bandwidth limiter. */
static int svi_s_parm(struct file *file, void *fh, struct v4l2_streamparm *p)
{
	struct svi_dev *svi = video_drvdata(file);
	struct v4l2_fract *t = &p->parm.capture.timeperframe;

	if (p->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (vb2_is_streaming(&svi->queue))
		return -EBUSY;
	if (t->numerator && t->denominator)
		svi->fps = clamp_t(u32, DIV_ROUND_CLOSEST(t->denominator, t->numerator),
				   1, SVI_MAX_FPS);
	return svi_g_parm(file, fh, p);
}

static int svi_enum_input(struct file *file, void *fh, struct v4l2_input *i)
{
	if (i->index)
		return -EINVAL;
	strscpy(i->name, "MIPI CSI-2", sizeof(i->name));
	i->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int svi_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int svi_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static const struct v4l2_ioctl_ops svi_ioctl_ops = {
	.vidioc_querycap = svi_querycap,
	.vidioc_enum_fmt_vid_cap = svi_enum_fmt,
	.vidioc_g_fmt_vid_cap = svi_g_fmt,
	.vidioc_try_fmt_vid_cap = svi_try_fmt,
	.vidioc_s_fmt_vid_cap = svi_s_fmt,
	.vidioc_enum_framesizes = svi_enum_framesizes,
	.vidioc_g_parm = svi_g_parm,
	.vidioc_s_parm = svi_s_parm,
	.vidioc_enum_input = svi_enum_input,
	.vidioc_g_input = svi_g_input,
	.vidioc_s_input = svi_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations svi_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/* ---- device ------------------------------------------------------------- */

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct svi_dev *svi = video_get_drvdata(to_video_device(dev));
	u32 vb_fail = 0;

	if (vb2_is_streaming(&svi->queue))
		vb_fail = gViCtx->chnStatus[SVI_VI_CHN].u32VbFail - svi->vb_fail_base;
	return sysfs_emit(buf, "frames %lld\ndropped %lld\nstarved %u\n",
			  atomic64_read(&svi->frames), atomic64_read(&svi->dropped), vb_fail);
}
static DEVICE_ATTR_RO(stats);

static void svi_v4l2_release(struct v4l2_device *v4l2)
{
	struct svi_dev *svi = container_of(v4l2, struct svi_dev, v4l2);

	v4l2_device_unregister(&svi->v4l2);
	mutex_destroy(&svi->lock);
	kfree(svi);
}

int vi_v4l2_register(struct cvi_vi_dev *vi)
{
	struct svi_dev *svi;
	struct vb2_queue *q;
	int ret;

	svi = kzalloc(sizeof(*svi), GFP_KERNEL);
	if (!svi)
		return -ENOMEM;
	svi->vi = vi;
	svi->fps = SVI_DEF_FPS;
	svi->pool = VB_INVALID_POOLID;
	svi->fmt.width = SVI_DEF_W;
	svi->fmt.height = SVI_DEF_H;
	svi_fill_fmt(&svi->fmt);
	mutex_init(&svi->lock);
	spin_lock_init(&svi->slock);

	q = &svi->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->drv_priv = svi;
	q->ops = &svi_qops;
	ovb_queue_init(q, false);
	q->allow_cache_hints = 1;
	q->buf_struct_size = sizeof(struct vb2_v4l2_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_EOF;
	q->min_queued_buffers = SVI_MIN_QUEUED;
	q->max_num_buffers = SVI_MAX_BUFS;
	q->lock = &svi->lock;
	q->dev = vi->dev;
	ret = vb2_queue_init(q);
	if (ret)
		goto err_free;

	ret = v4l2_device_register(vi->dev, &svi->v4l2);
	if (ret)
		goto err_free;
	svi->v4l2.release = svi_v4l2_release;
	strscpy(svi->vfd.name, SVI_NAME, sizeof(svi->vfd.name));
	svi->vfd.v4l2_dev = &svi->v4l2;
	svi->vfd.fops = &svi_fops;
	svi->vfd.ioctl_ops = &svi_ioctl_ops;
	svi->vfd.release = video_device_release_empty;
	svi->vfd.lock = &svi->lock;
	svi->vfd.queue = q;
	svi->vfd.vfl_dir = VFL_DIR_RX;
	svi->vfd.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&svi->vfd, svi);
	ret = video_register_device(&svi->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_put(&svi->v4l2);	/* frees through the release */
		return ret;
	}
	if (device_create_file(&svi->vfd.dev, &dev_attr_stats))
		v4l2_warn(&svi->v4l2, "no stats attribute\n");
	WRITE_ONCE(svi_dev, svi);
	v4l2_info(&svi->v4l2, "V4L2 capture as %s\n", video_device_node_name(&svi->vfd));
	return 0;

err_free:
	mutex_destroy(&svi->lock);
	kfree(svi);
	return ret;
}

void vi_v4l2_unregister(void)
{
	struct svi_dev *svi = svi_dev;

	if (!svi)
		return;
	WRITE_ONCE(svi_dev, NULL);
	device_remove_file(&svi->vfd.dev, &dev_attr_stats);
	video_unregister_device(&svi->vfd);
	v4l2_device_put(&svi->v4l2);
}
