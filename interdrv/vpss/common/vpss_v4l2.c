// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2 memory-to-memory scaler and colour converter on the SG200x VPSS.
 *
 * "soph-vpss" scales, crops (OUTPUT crop), places the picture in the frame
 * (CAPTURE compose; black outside), flips and converts between the YUV and
 * RGB formats in svp_fmts. While both queues stream, a context owns one
 * VPSS group with one channel. The group is a kernel group the character
 * device (cvi_mpi) cannot address.
 *
 * A job queues the CAPTURE buffer to the channel and the OUTPUT buffer to
 * the group as VB blocks, the way the vendor's SendChnFrame and SendFrame
 * do; the VPSS thread reports the frame end through vpss_v4l2_job_done().
 * Buffers are vb2 ION buffers (onekvm_vb2_ion.h) or imported contiguous
 * dma-bufs such as soph-vi capture buffers.
 */
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include <linux/cvi_defines.h>
#include <linux/cvi_buffer.h>
#include <vb.h>
#include <vpss_cb.h>
#include "vpss.h"
#include "vpss_v4l2.h"
#include "onekvm_vb2_ion.h"

#define SVP_NAME	"soph-vpss"
#define SVP_MIN_DIM	32
#define SVP_MAX_W	2880	/* VPSS_MAX_IMAGE_WIDTH, sc_v1 */
#define SVP_MAX_H	4096	/* VPSS_MAX_IMAGE_HEIGHT */
#define SVP_DEF_W	1920
#define SVP_DEF_H	1080
#define SVP_MAX_BUFS	16	/* per queue */
#define SVP_ADDR_ALIGN	64	/* plane addresses */
#define SVP_VPSS_DEV	1	/* img_v: every channel in single mode */
#define SVP_MAX_SHRINK	32	/* VPSS_MAX_ZOOMOUT, exclusive */
/* The VPSS thread resets the hardware after 500 ms; give up after that. */
#define SVP_TIMEOUT_MS	1000

struct svp_fmt {
	u32 fourcc;
	PIXEL_FORMAT_E pix;
	u8 planes;		/* colour planes, one after another in the buffer */
	u8 cdiv;		/* luma stride / chroma stride */
	u8 vsub;		/* luma rows / chroma rows */
	u8 wstep, hstep;
	bool packed_yuv;
	bool rgb;
};

#define SVP_FMT(f, p, n, cd, vs, ws, hs, pk, r) \
	{ .fourcc = (f), .pix = (p), .planes = (n), .cdiv = (cd), .vsub = (vs), \
	  .wstep = (ws), .hstep = (hs), .packed_yuv = (pk), .rgb = (r) }

static const struct svp_fmt svp_fmts[] = {
	SVP_FMT(V4L2_PIX_FMT_NV12, PIXEL_FORMAT_NV12, 2, 1, 2, 2, 2, false, false),
	SVP_FMT(V4L2_PIX_FMT_NV21, PIXEL_FORMAT_NV21, 2, 1, 2, 2, 2, false, false),
	SVP_FMT(V4L2_PIX_FMT_NV16, PIXEL_FORMAT_NV16, 2, 1, 1, 2, 1, false, false),
	SVP_FMT(V4L2_PIX_FMT_NV61, PIXEL_FORMAT_NV61, 2, 1, 1, 2, 1, false, false),
	SVP_FMT(V4L2_PIX_FMT_YUV420, PIXEL_FORMAT_YUV_PLANAR_420, 3, 2, 2, 2, 2, false, false),
	SVP_FMT(V4L2_PIX_FMT_UYVY, PIXEL_FORMAT_UYVY, 1, 1, 1, 2, 1, true, false),
	SVP_FMT(V4L2_PIX_FMT_YUYV, PIXEL_FORMAT_YUYV, 1, 1, 1, 2, 1, true, false),
	SVP_FMT(V4L2_PIX_FMT_VYUY, PIXEL_FORMAT_VYUY, 1, 1, 1, 2, 1, true, false),
	SVP_FMT(V4L2_PIX_FMT_YVYU, PIXEL_FORMAT_YVYU, 1, 1, 1, 2, 1, true, false),
	SVP_FMT(V4L2_PIX_FMT_GREY, PIXEL_FORMAT_YUV_400, 1, 1, 1, 1, 1, false, false),
	SVP_FMT(V4L2_PIX_FMT_RGB24, PIXEL_FORMAT_RGB_888, 1, 1, 1, 1, 1, false, true),
	SVP_FMT(V4L2_PIX_FMT_BGR24, PIXEL_FORMAT_BGR_888, 1, 1, 1, 1, 1, false, true),
};

#define SVP_DEF_CAP	0	/* NV12, what the H.264 encoder takes */
#define SVP_DEF_OUT	5	/* UYVY, what soph-vi captures */

struct svp_pix {
	const struct svp_fmt *fmt;
	u32 width, height, bpl, sizeimage;
	u32 colorspace, ycbcr_enc, quantization, xfer_func;
};

enum svp_job_state { SVP_IDLE, SVP_RUNNING, SVP_DONE };

struct svp_dev {
	struct device *dev;
	struct cvi_vip_dev *vip;
	struct mutex lock;
	struct v4l2_device v4l2;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *wq;
	struct work_struct run_work, done_work;
	struct delayed_work timeout_work;
	/* The running job; svp_lock, shared with the VPSS thread. */
	enum svp_job_state job_state;
	int job_grp;
	bool job_ok;
	u64 job_start_ns, job_end_ns;
	atomic64_t frames, errors, timeouts, process_ns, latency_ns;
	u64 process_max_ns, latency_max_ns;	/* this stream's worst */
};

struct svp_buf {
	struct v4l2_m2m_buffer m2m;
	u64 queued_ns;
};

struct svp_ctx {
	struct v4l2_fh fh;
	struct svp_dev *svp;
	struct v4l2_ctrl_handler hdl;
	struct svp_pix src, dst;
	u32 osequence, csequence;

	/* Set by ioctls, applied by the job worker before the next job. */
	spinlock_t attr_lock;
	struct v4l2_rect crop, compose;
	bool hflip, vflip;
	atomic_t attr_dirty;

	/* session: both queues stream */
	int grp, chn;
	struct vb_s *blk[2];	/* the job's OUTPUT and CAPTURE blocks */
	bool own[2];		/* created for the job */
};

static DEFINE_SPINLOCK(svp_lock);
static struct svp_dev *svp_devp;

static struct svp_ctx *file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct svp_ctx, fh);
}

static const struct svp_fmt *svp_find(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(svp_fmts); i++)
		if (svp_fmts[i].fourcc == fourcc)
			return &svp_fmts[i];
	return NULL;
}

/* Smallest luma line VPSS reads (OUTPUT) or the line it writes (CAPTURE). */
static u32 svp_min_bpl(const struct svp_fmt *f, u32 w, bool output)
{
	VB_CAL_CONFIG_S cal;

	/* Packed YUV input lines need 16-byte alignment, as soph-vi writes them. */
	if (output && f->packed_yuv)
		return ALIGN(w * 2, 16);
	COMMON_GetPicBufferConfig(w, 2, f->pix, DATA_BITWIDTH_8, COMPRESS_MODE_NONE,
				  DEFAULT_ALIGN, &cal);
	return cal.u32MainStride;
}

static void svp_fill(struct svp_pix *p, const struct v4l2_pix_format_mplane *req, bool output)
{
	const struct svp_fmt *f = svp_find(req->pixelformat) ?:
				  &svp_fmts[output ? SVP_DEF_OUT : SVP_DEF_CAP];
	u32 w = clamp_t(u32, req->width, SVP_MIN_DIM, SVP_MAX_W);
	u32 h = clamp_t(u32, req->height, SVP_MIN_DIM, SVP_MAX_H);
	u32 min, bpl, want = req->plane_fmt[0].bytesperline;

	w = round_down(w, f->wstep);
	h = round_down(h, f->hstep);
	min = svp_min_bpl(f, w, output);
	bpl = min;
	/* VPSS writes CAPTURE lines at its own stride; OUTPUT may be wider. */
	if (output && want > min && want <= 2 * min)
		bpl = ALIGN(want, f->packed_yuv ? 16 : SVP_ADDR_ALIGN * f->cdiv);
	*p = (struct svp_pix){
		.fmt = f, .width = w, .height = h, .bpl = bpl,
		.sizeimage = bpl * h + (f->planes - 1) * (bpl / f->cdiv) * (h / f->vsub),
		.colorspace = req->colorspace, .ycbcr_enc = req->ycbcr_enc,
		.quantization = req->quantization, .xfer_func = req->xfer_func,
	};
	if (p->colorspace != V4L2_COLORSPACE_DEFAULT)
		return;
	if (f->rgb) {
		p->colorspace = V4L2_COLORSPACE_SRGB;
		p->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		p->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		p->xfer_func = V4L2_XFER_FUNC_SRGB;
	} else {
		p->colorspace = V4L2_COLORSPACE_REC709;
		p->ycbcr_enc = V4L2_YCBCR_ENC_709;
		p->quantization = V4L2_QUANTIZATION_LIM_RANGE;
		p->xfer_func = V4L2_XFER_FUNC_709;
	}
}

/*
 * VPSS converts between YUV and RGB with the BT.601 matrix and keeps the
 * value range: limited-range YUV gives limited-range RGB and full-range RGB
 * gives full-range YUV.
 */
static void svp_dst_colorimetry(struct svp_pix *dst, const struct svp_pix *src)
{
	dst->colorspace = src->colorspace;
	dst->xfer_func = src->xfer_func;
	dst->quantization = src->quantization;
	if (dst->fmt->rgb)
		dst->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	else if (src->fmt->rgb)
		dst->ycbcr_enc = V4L2_YCBCR_ENC_601;
	else
		dst->ycbcr_enc = src->ycbcr_enc;
}

static void svp_to_mp(const struct svp_pix *p, struct v4l2_pix_format_mplane *mp)
{
	*mp = (struct v4l2_pix_format_mplane){
		.width = p->width, .height = p->height, .pixelformat = p->fmt->fourcc,
		.field = V4L2_FIELD_NONE, .colorspace = p->colorspace, .num_planes = 1,
		.ycbcr_enc = p->ycbcr_enc, .quantization = p->quantization,
		.xfer_func = p->xfer_func,
		.plane_fmt[0] = { .sizeimage = p->sizeimage, .bytesperline = p->bpl },
	};
}

static struct v4l2_rect svp_full(const struct svp_pix *p)
{
	return (struct v4l2_rect){ .width = p->width, .height = p->height };
}

/* ---- session and jobs --------------------------------------------------- */

static int svp_apply(struct svp_ctx *ctx)
{
	VPSS_CROP_INFO_S crop = { .enCropCoordinate = VPSS_CROP_ABS_COOR };
	VPSS_CHN_ATTR_S attr = {
		.u32Width = ctx->dst.width, .u32Height = ctx->dst.height,
		.enVideoFormat = VIDEO_FORMAT_LINEAR, .enPixelFormat = ctx->dst.fmt->pix,
		.stFrameRate = { .s32SrcFrameRate = -1, .s32DstFrameRate = -1 },
		/* Black outside the compose rectangle. */
		.stAspectRatio = { .enMode = ASPECT_RATIO_MANUAL, .bEnableBgColor = CVI_TRUE },
	};
	struct v4l2_rect c, r;

	spin_lock(&ctx->attr_lock);
	c = ctx->crop;
	r = ctx->compose;
	attr.bMirror = ctx->hflip;
	attr.bFlip = ctx->vflip;
	spin_unlock(&ctx->attr_lock);

	/* The scaler stalls at 1/32 and below; S_FMT can still ask for it. */
	if (c.width >= r.width * SVP_MAX_SHRINK || c.height >= r.height * SVP_MAX_SHRINK)
		return -EINVAL;
	crop.bEnable = c.left || c.top || c.width != ctx->src.width || c.height != ctx->src.height;
	crop.stCropRect = (RECT_S){ .s32X = c.left, .s32Y = c.top,
				    .u32Width = c.width, .u32Height = c.height };
	attr.stAspectRatio.stVideoRect = (RECT_S){ .s32X = r.left, .s32Y = r.top,
						   .u32Width = r.width, .u32Height = r.height };
	if (vpss_set_chn_crop(ctx->grp, ctx->chn, &crop) != CVI_SUCCESS ||
	    vpss_set_chn_attr(ctx->grp, ctx->chn, &attr) != CVI_SUCCESS)
		return -EINVAL;
	return 0;
}

/* Releases the blocks created for the job; queue references are VPSS's. */
static void svp_detach(struct svp_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->blk); i++) {
		if (ctx->blk[i] && ctx->own[i])
			vb_release_block((VB_BLK)(uintptr_t)ctx->blk[i]);
		ctx->blk[i] = NULL;
		ctx->own[i] = false;
	}
}

static void svp_session_stop(struct svp_ctx *ctx)
{
	if (ctx->grp < 0)
		return;
	/* Destroying the group drops the blocks its queues still hold. */
	vpss_destroy_kernel_grp(ctx->grp);
	ctx->grp = -1;
	svp_detach(ctx);
	vb_kernel_put();
	vpss_core_close(ctx->svp->vip);
}

static int svp_session_start(struct svp_ctx *ctx)
{
	struct svp_dev *svp = ctx->svp;
	VPSS_GRP_ATTR_S attr = {
		.u32MaxW = ctx->src.width, .u32MaxH = ctx->src.height,
		.enPixelFormat = ctx->src.fmt->pix,
		.stFrameRate = { .s32SrcFrameRate = -1, .s32DstFrameRate = -1 },
		.u8VpssDev = SVP_VPSS_DEV,
	};
	int ret;

	ret = vpss_core_open(svp->vip);
	if (ret)
		return ret;
	ret = vb_kernel_get();
	if (ret)
		goto err_core;
	ret = vpss_create_kernel_grp(&attr);
	if (ret < 0)
		goto err_vb;
	ctx->grp = ret;
	/* In single mode channel 0 is sc_d, which writes at most 1920 pixels. */
	ctx->chn = vpss_get_mode() == VPSS_MODE_SINGLE && ctx->dst.width > SC_D_MAX_LIMIT;
	atomic_set(&ctx->attr_dirty, 0);
	ret = svp_apply(ctx);
	if (!ret && vpss_enable_chn(ctx->grp, ctx->chn) != CVI_SUCCESS)
		ret = -EIO;
	if (!ret && vpss_start_grp(ctx->grp) != CVI_SUCCESS)
		ret = -EIO;
	if (ret)
		svp_session_stop(ctx);
	return ret;
err_vb:
	vb_kernel_put();
err_core:
	vpss_core_close(svp->vip);
	return ret;
}

static void svp_fill_buffer(const struct svp_pix *p, u64 y, struct cvi_buffer *b)
{
	const struct svp_fmt *f = p->fmt;
	u32 ysize = p->bpl * p->height, cbpl = p->bpl / f->cdiv;
	u32 csize = cbpl * (p->height / f->vsub);
	unsigned int i;

	memset(b, 0, sizeof(*b));
	b->size.u32Width = p->width;
	b->size.u32Height = p->height;
	b->enPixelFormat = f->pix;
	b->phy_addr[0] = y;
	b->stride[0] = p->bpl;
	b->length[0] = ysize;
	for (i = 1; i < f->planes; i++) {
		b->phy_addr[i] = y + ysize + (i - 1) * csize;
		b->stride[i] = cbpl;
		b->length[i] = csize;
	}
}

/* The block VPSS knows this bus address by, created when there is none. */
static int svp_attach(struct svp_ctx *ctx, unsigned int i, struct vb2_v4l2_buffer *vbuf,
		      const struct svp_pix *p)
{
	struct vb2_buffer *vb = &vbuf->vb2_buf;
	u64 y = ovb_plane_paddr(vb, 0) + vb->planes[0].data_offset;
	VB_BLK blk;

	if (!y || (y & (SVP_ADDR_ALIGN - 1)))
		return -EINVAL;
	blk = vb_physAddr2Handle(y);
	if (blk == VB_INVALID_HANDLE) {
		blk = vb_create_block(y, NULL, VB_EXTERNAL_POOLID, true);
		if (blk == VB_INVALID_HANDLE)
			return -ENOMEM;
		ctx->own[i] = true;
	}
	ctx->blk[i] = (struct vb_s *)(uintptr_t)blk;
	svp_fill_buffer(p, y, &ctx->blk[i]->buf);
	ctx->blk[i]->buf.u64PTS = div_u64(vb->timestamp, NSEC_PER_USEC);
	return 0;
}

/* CAPTURE to the channel first: queuing OUTPUT posts the job. */
static int svp_queue(struct svp_ctx *ctx)
{
	MMF_CHN_S in = { .enModId = CVI_ID_VPSS, .s32DevId = ctx->grp, .s32ChnId = 0 };
	MMF_CHN_S out = { .enModId = CVI_ID_VPSS, .s32DevId = ctx->grp, .s32ChnId = ctx->chn };
	struct vb_jobs_t *jobs = base_get_jobs_by_chn(out, CHN_TYPE_OUT);
	struct vb_s *dst = ctx->blk[1];

	if (!jobs)
		return -EIO;
	mutex_lock(&jobs->lock);
	if (FIFO_FULL(&jobs->waitq)) {
		mutex_unlock(&jobs->lock);
		return -EBUSY;
	}
	atomic_inc(&dst->usr_cnt);
	FIFO_PUSH(&jobs->waitq, dst);
	mutex_unlock(&jobs->lock);
	return vb_qbuf(in, CHN_TYPE_IN, (VB_BLK)(uintptr_t)ctx->blk[0]) == CVI_SUCCESS ? 0 : -EIO;
}

static void svp_finish(struct svp_ctx *ctx, bool ok)
{
	struct svp_dev *svp = ctx->svp;
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_src_buf_remove(m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(m2m_ctx);
	enum vb2_buffer_state state = ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	src->sequence = ctx->osequence++;
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->csequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ok ? ctx->dst.sizeimage : 0);
	if (ok) {
		u64 lat = ktime_get_ns() - container_of(src, struct svp_buf, m2m.vb)->queued_ns;

		atomic64_inc(&svp->frames);
		atomic64_add(lat, &svp->latency_ns);
		if (lat > READ_ONCE(svp->latency_max_ns))
			WRITE_ONCE(svp->latency_max_ns, lat);
	} else {
		atomic64_inc(&svp->errors);
	}
	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(svp->m2m, m2m_ctx);
}

static void svp_run(struct work_struct *work)
{
	struct svp_dev *svp = container_of(work, struct svp_dev, run_work);
	struct svp_ctx *ctx = v4l2_m2m_get_curr_priv(svp->m2m);
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned long flags;
	int ret = 0;

	if (!ctx)
		return;
	m2m_ctx = ctx->fh.m2m_ctx;
	/* A timeout destroyed the group; the next job starts a new one. */
	if (ctx->grp < 0)
		ret = svp_session_start(ctx);
	else if (atomic_xchg(&ctx->attr_dirty, 0))
		ret = svp_apply(ctx);
	if (!ret)
		ret = svp_attach(ctx, 0, v4l2_m2m_next_src_buf(m2m_ctx), &ctx->src);
	if (!ret)
		ret = svp_attach(ctx, 1, v4l2_m2m_next_dst_buf(m2m_ctx), &ctx->dst);
	if (!ret) {
		spin_lock_irqsave(&svp_lock, flags);
		svp->job_state = SVP_RUNNING;
		svp->job_grp = ctx->grp;
		svp->job_start_ns = ktime_get_ns();
		spin_unlock_irqrestore(&svp_lock, flags);
		ret = svp_queue(ctx);
		if (ret) {
			spin_lock_irqsave(&svp_lock, flags);
			svp->job_state = SVP_IDLE;
			spin_unlock_irqrestore(&svp_lock, flags);
			/* The CAPTURE block may wait in the channel; start clean. */
			svp_session_stop(ctx);
		}
	}
	if (ret) {
		dev_warn_ratelimited(svp->dev, "job not started: %d\n", ret);
		svp_detach(ctx);
		svp_finish(ctx, false);
		return;
	}
	queue_delayed_work(svp->wq, &svp->timeout_work, msecs_to_jiffies(SVP_TIMEOUT_MS));
}

static void svp_done(struct work_struct *work)
{
	struct svp_dev *svp = container_of(work, struct svp_dev, done_work);
	struct svp_ctx *ctx;
	unsigned long flags;
	u64 ns;
	bool ok;

	spin_lock_irqsave(&svp_lock, flags);
	if (svp->job_state != SVP_DONE) {
		spin_unlock_irqrestore(&svp_lock, flags);
		return;
	}
	svp->job_state = SVP_IDLE;
	ok = svp->job_ok;
	ns = svp->job_end_ns - svp->job_start_ns;
	spin_unlock_irqrestore(&svp_lock, flags);

	cancel_delayed_work(&svp->timeout_work);
	atomic64_add(ns, &svp->process_ns);
	if (ns > READ_ONCE(svp->process_max_ns))
		WRITE_ONCE(svp->process_max_ns, ns);
	ctx = v4l2_m2m_get_curr_priv(svp->m2m);
	svp_detach(ctx);
	svp_finish(ctx, ok);
}

static void svp_timeout(struct work_struct *work)
{
	struct svp_dev *svp = container_of(to_delayed_work(work), struct svp_dev, timeout_work);
	struct svp_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&svp_lock, flags);
	if (svp->job_state != SVP_RUNNING) {
		spin_unlock_irqrestore(&svp_lock, flags);
		return;
	}
	svp->job_state = SVP_IDLE;
	spin_unlock_irqrestore(&svp_lock, flags);

	ctx = v4l2_m2m_get_curr_priv(svp->m2m);
	atomic64_inc(&svp->timeouts);
	dev_warn_ratelimited(svp->dev, "VPSS group %d timed out\n", ctx->grp);
	svp_session_stop(ctx);
	svp_finish(ctx, false);
}

void vpss_v4l2_job_done(int grp, bool ok)
{
	struct svp_dev *svp;
	unsigned long flags;

	spin_lock_irqsave(&svp_lock, flags);
	svp = svp_devp;
	if (svp && svp->job_state == SVP_RUNNING && svp->job_grp == grp) {
		svp->job_state = SVP_DONE;
		svp->job_ok = ok;
		svp->job_end_ns = ktime_get_ns();
		queue_work(svp->wq, &svp->done_work);
	}
	spin_unlock_irqrestore(&svp_lock, flags);
}

static void svp_device_run(void *priv)
{
	struct svp_ctx *ctx = priv;

	queue_work(ctx->svp->wq, &ctx->svp->run_work);
}

static const struct v4l2_m2m_ops svp_m2m_ops = {
	.device_run = svp_device_run,
};

/* ---- vb2 ---------------------------------------------------------------- */

static int svp_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct svp_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->src.sizeimage : ctx->dst.sizeimage;
	unsigned int have = vb2_get_num_buffers(q);

	if (have >= SVP_MAX_BUFS)
		return -ENOBUFS;
	*nbufs = min(*nbufs, SVP_MAX_BUFS - have);
	if (*nplanes)
		return *nplanes != 1 || sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int svp_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int svp_buf_prepare(struct vb2_buffer *vb)
{
	struct svp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		u32 off = vb->planes[0].data_offset, size = ctx->src.sizeimage;

		if (vb2_plane_size(vb, 0) < (u64)size + off || (off & (SVP_ADDR_ALIGN - 1)) ||
		    vb2_get_plane_payload(vb, 0) < (u64)size + off)
			return -EINVAL;
	} else if (vb2_plane_size(vb, 0) < ctx->dst.sizeimage) {
		return -EINVAL;
	}
	return 0;
}

static void svp_buf_queue(struct vb2_buffer *vb)
{
	struct svp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		container_of(vbuf, struct svp_buf, m2m.vb)->queued_ns = ktime_get_ns();
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void svp_return_bufs(struct svp_ctx *ctx, u32 type, enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *b;

	while ((b = V4L2_TYPE_IS_OUTPUT(type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		    v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(b, state);
}

static int svp_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct svp_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_queue *other = V4L2_TYPE_IS_OUTPUT(q->type) ?
				  v4l2_m2m_get_dst_vq(m2m_ctx) : v4l2_m2m_get_src_vq(m2m_ctx);
	int ret = 0;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->osequence = 0;
		WRITE_ONCE(ctx->svp->latency_max_ns, 0);
		WRITE_ONCE(ctx->svp->process_max_ns, 0);
	} else {
		ctx->csequence = 0;
	}
	/* The group exists while both queues stream. */
	if (vb2_is_streaming(other) && ctx->grp < 0)
		ret = svp_session_start(ctx);
	if (ret)
		svp_return_bufs(ctx, q->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void svp_stop_streaming(struct vb2_queue *q)
{
	struct svp_ctx *ctx = vb2_get_drv_priv(q);

	/* m2m STREAMOFF has already waited for a running job. */
	svp_return_bufs(ctx, q->type, VB2_BUF_STATE_ERROR);
	svp_session_stop(ctx);
}

static const struct vb2_ops svp_qops = {
	.queue_setup = svp_queue_setup, .buf_out_validate = svp_buf_out_validate,
	.buf_prepare = svp_buf_prepare, .buf_queue = svp_buf_queue,
	.start_streaming = svp_start_streaming, .stop_streaming = svp_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare, .wait_finish = vb2_ops_wait_finish,
};

static int svp_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct svp_ctx *ctx = priv;
	struct vb2_queue *q;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	for (q = src; q; q = q == src ? dst : NULL) {
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		/* Write-combined; V4L2_MEMORY_FLAG_NON_COHERENT asks for cached. */
		ovb_queue_init(q, false);
		q->allow_cache_hints = 1;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct svp_buf);
		q->ops = &svp_qops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->svp->lock;
		q->dev = ctx->svp->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

/* ---- ioctls ------------------------------------------------------------- */

static int svp_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, SVP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "SG200x VPSS scaler", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", SVP_NAME);
	return 0;
}

static int svp_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(svp_fmts))
		return -EINVAL;
	f->pixelformat = svp_fmts[f->index].fourcc;
	return 0;
}

static int svp_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	const struct svp_fmt *f = svp_find(fs->pixel_format);

	if (fs->index || !f)
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){
		.min_width = SVP_MIN_DIM, .max_width = SVP_MAX_W, .step_width = f->wstep,
		.min_height = SVP_MIN_DIM, .max_height = SVP_MAX_H, .step_height = f->hstep,
	};
	return 0;
}

static int svp_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct svp_ctx *ctx = file_ctx(file);

	svp_to_mp(V4L2_TYPE_IS_OUTPUT(f->type) ? &ctx->src : &ctx->dst, &f->fmt.pix_mp);
	return 0;
}

static int svp_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct svp_ctx *ctx = file_ctx(file);
	bool out = V4L2_TYPE_IS_OUTPUT(f->type);
	struct svp_pix p;

	svp_fill(&p, &f->fmt.pix_mp, out);
	if (!out)
		svp_dst_colorimetry(&p, &ctx->src);
	svp_to_mp(&p, &f->fmt.pix_mp);
	return 0;
}

static int svp_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct svp_ctx *ctx = file_ctx(file);
	bool out = V4L2_TYPE_IS_OUTPUT(f->type);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	svp_fill(out ? &ctx->src : &ctx->dst, &f->fmt.pix_mp, out);
	svp_dst_colorimetry(&ctx->dst, &ctx->src);
	/* A new size resets the rectangle on its side. */
	spin_lock(&ctx->attr_lock);
	if (out)
		ctx->crop = svp_full(&ctx->src);
	else
		ctx->compose = svp_full(&ctx->dst);
	spin_unlock(&ctx->attr_lock);
	svp_to_mp(out ? &ctx->src : &ctx->dst, &f->fmt.pix_mp);
	return 0;
}

static int svp_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct svp_ctx *ctx = file_ctx(file);
	bool out = s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;

	if (!out && s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		if (!out)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		if (out)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}
	s->r = svp_full(out ? &ctx->src : &ctx->dst);
	spin_lock(&ctx->attr_lock);
	if (s->target == V4L2_SEL_TGT_CROP)
		s->r = ctx->crop;
	else if (s->target == V4L2_SEL_TGT_COMPOSE)
		s->r = ctx->compose;
	spin_unlock(&ctx->attr_lock);
	return 0;
}

/* Takes effect from the next frame, also while streaming. */
static int svp_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct svp_ctx *ctx = file_ctx(file);
	bool out = s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT;
	const struct svp_pix *p = out ? &ctx->src : &ctx->dst;
	struct v4l2_rect r = s->r;

	if (out ? s->target != V4L2_SEL_TGT_CROP :
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE || s->target != V4L2_SEL_TGT_COMPOSE)
		return -EINVAL;
	spin_lock(&ctx->attr_lock);
	/* Even positions and sizes keep subsampled chroma aligned. */
	r.width = clamp_t(u32, round_down(r.width, 2), SVP_MIN_DIM, p->width);
	r.height = clamp_t(u32, round_down(r.height, 2), SVP_MIN_DIM, p->height);
	/* Keep the scale above 1/SVP_MAX_SHRINK. */
	if (out) {
		r.width = min(r.width, ctx->compose.width * SVP_MAX_SHRINK - 2);
		r.height = min(r.height, ctx->compose.height * SVP_MAX_SHRINK - 2);
	} else {
		r.width = min(max(r.width, round_up(ctx->crop.width / SVP_MAX_SHRINK + 1, 2)),
			      p->width);
		r.height = min(max(r.height, round_up(ctx->crop.height / SVP_MAX_SHRINK + 1, 2)),
			       p->height);
	}
	r.left = clamp_t(s32, r.left & ~1, 0, p->width - r.width);
	r.top = clamp_t(s32, r.top & ~1, 0, p->height - r.height);
	if (out)
		ctx->crop = r;
	else
		ctx->compose = r;
	spin_unlock(&ctx->attr_lock);
	atomic_set(&ctx->attr_dirty, 1);
	s->r = r;
	return 0;
}

static const struct v4l2_ioctl_ops svp_ioctl_ops = {
	.vidioc_querycap = svp_querycap,
	.vidioc_enum_fmt_vid_out = svp_enum_fmt, .vidioc_enum_fmt_vid_cap = svp_enum_fmt,
	.vidioc_enum_framesizes = svp_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = svp_g_fmt, .vidioc_g_fmt_vid_cap_mplane = svp_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = svp_try_fmt, .vidioc_try_fmt_vid_cap_mplane = svp_try_fmt,
	.vidioc_s_fmt_vid_out_mplane = svp_s_fmt, .vidioc_s_fmt_vid_cap_mplane = svp_s_fmt,
	.vidioc_g_selection = svp_g_selection, .vidioc_s_selection = svp_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs, .vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf, .vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon, .vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- controls ----------------------------------------------------------- */

static int svp_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct svp_ctx *ctx = container_of(ctrl->handler, struct svp_ctx, hdl);

	spin_lock(&ctx->attr_lock);
	if (ctrl->id == V4L2_CID_HFLIP)
		ctx->hflip = ctrl->val;
	else
		ctx->vflip = ctrl->val;
	spin_unlock(&ctx->attr_lock);
	atomic_set(&ctx->attr_dirty, 1);
	return 0;
}

static const struct v4l2_ctrl_ops svp_ctrl_ops = { .s_ctrl = svp_s_ctrl };

/* ---- file --------------------------------------------------------------- */

static int svp_open(struct file *file)
{
	struct svp_dev *svp = video_drvdata(file);
	struct v4l2_pix_format_mplane req = { .width = SVP_DEF_W, .height = SVP_DEF_H };
	struct svp_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->svp = svp;
	ctx->grp = -1;
	spin_lock_init(&ctx->attr_lock);
	req.pixelformat = svp_fmts[SVP_DEF_OUT].fourcc;
	svp_fill(&ctx->src, &req, true);
	req.pixelformat = svp_fmts[SVP_DEF_CAP].fourcc;
	svp_fill(&ctx->dst, &req, false);
	svp_dst_colorimetry(&ctx->dst, &ctx->src);
	ctx->crop = svp_full(&ctx->src);
	ctx->compose = svp_full(&ctx->dst);

	v4l2_ctrl_handler_init(&ctx->hdl, 2);
	v4l2_ctrl_new_std(&ctx->hdl, &svp_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->hdl, &svp_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	ret = ctx->hdl.error;
	if (ret)
		goto err_ctrl;

	v4l2_fh_init(&ctx->fh, &svp->vfd);
	ctx->fh.ctrl_handler = &ctx->hdl;
	file->private_data = &ctx->fh;
	mutex_lock(&svp->lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(svp->m2m, ctx, svp_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&svp->lock);
		v4l2_fh_exit(&ctx->fh);
		goto err_ctrl;
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&svp->lock);
	return 0;
err_ctrl:
	v4l2_ctrl_handler_free(&ctx->hdl);
	kfree(ctx);
	return ret;
}

static int svp_release(struct file *file)
{
	struct svp_ctx *ctx = file_ctx(file);
	struct svp_dev *svp = ctx->svp;

	mutex_lock(&svp->lock);
	/* Stops both queues, which destroys the group. */
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&svp->lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations svp_fops = {
	.owner = THIS_MODULE, .open = svp_open, .release = svp_release,
	.poll = v4l2_m2m_fop_poll, .unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- device ------------------------------------------------------------- */

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct svp_dev *svp = video_get_drvdata(to_video_device(dev));
	u64 frames = atomic64_read(&svp->frames);
	u64 proc = atomic64_read(&svp->process_ns), lat = atomic64_read(&svp->latency_ns);

	/* Totals (*_sum) give a test window's averages from deltas. */
	return sysfs_emit(buf,
			  "frames %llu\nerrors %lld\ntimeouts %lld\n"
			  "process_us_avg %llu\nprocess_us_sum %llu\nprocess_us_max %llu\n"
			  "latency_us_avg %llu\nlatency_us_sum %llu\nlatency_us_max %llu\n",
			  frames, atomic64_read(&svp->errors), atomic64_read(&svp->timeouts),
			  frames ? div64_u64(proc, frames * 1000) : 0, div64_u64(proc, 1000),
			  div64_u64(READ_ONCE(svp->process_max_ns), 1000),
			  frames ? div64_u64(lat, frames * 1000) : 0, div64_u64(lat, 1000),
			  div64_u64(READ_ONCE(svp->latency_max_ns), 1000));
}
static DEVICE_ATTR_RO(stats);

/* Last reference: the node is gone and no file is open. */
static void svp_v4l2_release(struct v4l2_device *v4l2)
{
	struct svp_dev *svp = container_of(v4l2, struct svp_dev, v4l2);

	v4l2_device_unregister(&svp->v4l2);
	v4l2_m2m_release(svp->m2m);
	cancel_delayed_work_sync(&svp->timeout_work);
	destroy_workqueue(svp->wq);
	mutex_destroy(&svp->lock);
	kfree(svp);
}

void vpss_v4l2_register(struct device *dev, struct cvi_vip_dev *vip)
{
	struct svp_dev *svp;
	int ret;

	svp = kzalloc(sizeof(*svp), GFP_KERNEL);
	if (!svp)
		return;
	svp->dev = dev;
	svp->vip = vip;
	mutex_init(&svp->lock);
	INIT_WORK(&svp->run_work, svp_run);
	INIT_WORK(&svp->done_work, svp_done);
	INIT_DELAYED_WORK(&svp->timeout_work, svp_timeout);
	svp->wq = alloc_ordered_workqueue("%s", WQ_HIGHPRI, SVP_NAME);
	if (!svp->wq) {
		ret = -ENOMEM;
		goto err_free;
	}
	svp->m2m = v4l2_m2m_init(&svp_m2m_ops);
	if (IS_ERR(svp->m2m)) {
		ret = PTR_ERR(svp->m2m);
		goto err_wq;
	}
	strscpy(svp->v4l2.name, SVP_NAME, sizeof(svp->v4l2.name));
	ret = v4l2_device_register(dev, &svp->v4l2);
	if (ret)
		goto err_m2m;
	svp->v4l2.release = svp_v4l2_release;
	strscpy(svp->vfd.name, SVP_NAME, sizeof(svp->vfd.name));
	svp->vfd.v4l2_dev = &svp->v4l2;
	svp->vfd.fops = &svp_fops;
	svp->vfd.ioctl_ops = &svp_ioctl_ops;
	svp->vfd.release = video_device_release_empty;
	svp->vfd.lock = &svp->lock;
	svp->vfd.vfl_dir = VFL_DIR_M2M;
	svp->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&svp->vfd, svp);
	ret = video_register_device(&svp->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "V4L2 scaler not registered: %d\n", ret);
		v4l2_device_put(&svp->v4l2);	/* frees through the release */
		return;
	}
	if (device_create_file(&svp->vfd.dev, &dev_attr_stats))
		dev_warn(dev, "%s: no stats attribute\n", SVP_NAME);
	spin_lock_irq(&svp_lock);
	svp_devp = svp;
	spin_unlock_irq(&svp_lock);
	dev_info(dev, "V4L2 scaler as %s\n", video_device_node_name(&svp->vfd));
	return;
err_m2m:
	v4l2_m2m_release(svp->m2m);
err_wq:
	destroy_workqueue(svp->wq);
err_free:
	mutex_destroy(&svp->lock);
	kfree(svp);
	dev_err(dev, "V4L2 scaler not registered: %d\n", ret);
}

void vpss_v4l2_unregister(void)
{
	struct svp_dev *svp;

	spin_lock_irq(&svp_lock);
	svp = svp_devp;
	svp_devp = NULL;
	spin_unlock_irq(&svp_lock);
	if (!svp)
		return;
	device_remove_file(&svp->vfd.dev, &dev_attr_stats);
	/* Open files keep their context until they close. */
	v4l2_device_disconnect(&svp->v4l2);
	video_unregister_device(&svp->vfd);
	v4l2_device_put(&svp->v4l2);
}
