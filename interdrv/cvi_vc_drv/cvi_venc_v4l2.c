// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2 memory-to-memory encoders on the SG200x VENC channel layer.
 *
 *   soph-venc      NV12/NV21 to H.264/H.265; H.265 also takes UYVY/YUYV
 *   soph-jpegenc   NV12/NV21/UYVY/YUYV to JPEG
 *
 * While both queues stream, a context owns one VENC channel and drives it
 * in manual mode: SendFrame with the OUTPUT buffer's bus address, then
 * GetStream until the picture is complete, copying the access unit into the
 * CAPTURE buffer. The engines read OUTPUT buffers in place (ION memory or a
 * contiguous dma-buf); CAPTURE buffers are kernel memory the CPU fills.
 */
#include <linux/bitmap.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "cvi_venc.h"
#include "cvi_venc_v4l2.h"
#include "onekvm_vb2_ion.h"

#define SVE_MAX_BUFS		16	/* per queue */
#define SVE_MAX_PACKS		32	/* MAX_NUM_PACKS */
#define SVE_MIN_DIM		64
#define SVE_H26X_MAX_W		2880
#define SVE_H26X_MAX_H		1620
#define SVE_JPEG_MAX_W		4096
#define SVE_JPEG_MAX_H		4096
#define SVE_DEF_W		1920
#define SVE_DEF_H		1080
#define SVE_MAX_FPS		240
#define SVE_STRIDE_ALIGN	32
#define SVE_SEND_MS		500
#define SVE_GET_MS		1000
#define SVE_GET_TRIES		4	/* parameter sets may precede the picture */
#define SVE_CAP_MIN		SZ_64K
#define SVE_CAP_MAX		SZ_16M

/* Rate control defaults shared with the cvi_mpi backend. */
#define SVE_STAT_TIME		1
#define SVE_DEF_MIN_QP		12
#define SVE_DEF_MAX_QP		48
#define SVE_DEF_I_QP		22
#define SVE_DEF_P_QP		24
#define SVE_AVBR_MIN_STILL	90
#define SVE_AVBR_MAX_STILL_QP	40
#define SVE_AVBR_MOTION		100

enum sve_kind { SVE_H26X, SVE_JPEG };

enum {
	SVE_CODEC_H264 = BIT(0),
	SVE_CODEC_HEVC = BIT(1),
	SVE_CODEC_JPEG = BIT(2),
};

struct sve_fmt {
	u32 fourcc;
	PIXEL_FORMAT_E pix;
	u8 cpp;			/* bytes per pixel in the first plane */
	bool chroma;		/* a half-height CbCr plane follows */
	u8 codecs;
};

static const struct sve_fmt sve_raw[] = {
	{ V4L2_PIX_FMT_NV12, PIXEL_FORMAT_NV12, 1, true,
	  SVE_CODEC_H264 | SVE_CODEC_HEVC | SVE_CODEC_JPEG },
	{ V4L2_PIX_FMT_NV21, PIXEL_FORMAT_NV21, 1, true,
	  SVE_CODEC_H264 | SVE_CODEC_HEVC | SVE_CODEC_JPEG },
	{ V4L2_PIX_FMT_UYVY, PIXEL_FORMAT_UYVY, 2, false, SVE_CODEC_HEVC | SVE_CODEC_JPEG },
	{ V4L2_PIX_FMT_YUYV, PIXEL_FORMAT_YUYV, 2, false, SVE_CODEC_HEVC | SVE_CODEC_JPEG },
};

struct sve_dev {
	struct device *dev;
	enum sve_kind kind;
	struct mutex lock;
	struct v4l2_device v4l2;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *wq;
	struct work_struct work;
	atomic64_t frames, bytes, errors, timeouts, skipped, resets, encode_ns, latency_ns;
	u64 latency_max_ns;		/* this stream's worst, OUTPUT QBUF to done */
	/* OUTPUT QBUF to done in 0.5 ms buckets; the last one is open-ended. */
	atomic_t latency_hist[64];
};

struct sve_buf {
	struct v4l2_m2m_buffer m2m;
	u64 queued_ns;
};

struct sve_ctx {
	struct v4l2_fh fh;
	struct sve_dev *sve;
	struct v4l2_ctrl_handler hdl;
	struct v4l2_pix_format src, dst;
	const struct sve_fmt *sfmt;
	struct v4l2_fract tpf;
	u32 osequence, csequence;
	bool dst_size_set;		/* CAPTURE sizeimage chosen by the client */

	/* session: both queues stream; used by the job worker */
	int chn;
	bool h26x_counted;
	bool broken;			/* the channel cannot be destroyed safely */
	VENC_PACK_S packs[SVE_MAX_PACKS];

	/* fixed while a session runs */
	struct v4l2_ctrl *locked[3];
	u32 rc_mode, h264_profile;
	bool rc_enable;

	/* control values, read by the worker */
	u32 bitrate, gop, quality, frame_skip;
	u32 min_qp[2], max_qp[2], i_qp[2], p_qp[2];	/* [0] H.264, [1] HEVC */
	atomic_t force_idr, attr_dirty, param_dirty;
};

static DEFINE_MUTEX(sve_session_lock);
static unsigned int sve_h26x_sessions;
static struct sve_dev *sve_devs[2];

static const struct v4l2_event sve_eos_event = { .type = V4L2_EVENT_EOS };

static struct sve_ctx *file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct sve_ctx, fh);
}

static unsigned int sve_codec(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		return SVE_CODEC_H264;
	case V4L2_PIX_FMT_HEVC:
		return SVE_CODEC_HEVC;
	default:
		return SVE_CODEC_JPEG;
	}
}

static bool sve_hevc(const struct sve_ctx *ctx)
{
	return ctx->dst.pixelformat == V4L2_PIX_FMT_HEVC;
}

static u32 sve_fps(const struct sve_ctx *ctx)
{
	return clamp_t(u32, DIV_ROUND_CLOSEST(ctx->tpf.denominator, ctx->tpf.numerator),
		       1, SVE_MAX_FPS);
}

static const struct sve_fmt *sve_find_raw(u32 fourcc, unsigned int codec)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sve_raw); i++)
		if (sve_raw[i].fourcc == fourcc && (sve_raw[i].codecs & codec))
			return &sve_raw[i];
	return NULL;
}

/* Size of the channel's bitstream buffer; one access unit fits in it. */
static u32 sve_stream_size(const struct sve_dev *sve, u32 w, u32 h)
{
	u32 size = w * h / 2;

	if (sve->kind == SVE_JPEG)
		return ALIGN(clamp_t(u32, size, SZ_512K, SZ_4M), SZ_64K);
	return ALIGN(clamp_t(u32, size, SZ_1M, SZ_4M), SZ_64K);
}

static void sve_fill_src(const struct sve_dev *sve, struct v4l2_pix_format *p,
			 const struct v4l2_pix_format_mplane *req, unsigned int codec)
{
	const struct sve_fmt *f = sve_find_raw(req->pixelformat, codec) ?: &sve_raw[0];
	u32 max_w = sve->kind == SVE_JPEG ? SVE_JPEG_MAX_W : SVE_H26X_MAX_W;
	u32 max_h = sve->kind == SVE_JPEG ? SVE_JPEG_MAX_H : SVE_H26X_MAX_H;
	u32 w = clamp_t(u32, req->width, SVE_MIN_DIM, max_w) & ~1u;
	u32 h = clamp_t(u32, req->height, SVE_MIN_DIM, max_h) & ~1u;
	u32 min_bpl = ALIGN(w * f->cpp, SVE_STRIDE_ALIGN);
	u32 bpl = req->plane_fmt[0].bytesperline;

	/* Accept a wider 16-byte aligned stride, as the capture path writes. */
	bpl = bpl < w * f->cpp || bpl > 2 * min_bpl ? min_bpl : ALIGN(bpl, 16);
	*p = (struct v4l2_pix_format){
		.width = w, .height = h, .pixelformat = f->fourcc, .field = V4L2_FIELD_NONE,
		.bytesperline = bpl, .sizeimage = f->chroma ? bpl * h * 3 / 2 : bpl * h,
		.colorspace = req->colorspace, .ycbcr_enc = req->ycbcr_enc,
		.quantization = req->quantization, .xfer_func = req->xfer_func,
	};
	if (p->colorspace == V4L2_COLORSPACE_DEFAULT) {
		p->colorspace = V4L2_COLORSPACE_REC709;
		p->ycbcr_enc = V4L2_YCBCR_ENC_709;
		p->quantization = V4L2_QUANTIZATION_LIM_RANGE;
		p->xfer_func = V4L2_XFER_FUNC_709;
	}
}

static void sve_fill_dst(const struct sve_dev *sve, struct v4l2_pix_format *p,
			 const struct v4l2_pix_format *src, u32 fourcc, u32 size)
{
	u32 def = sve_stream_size(sve, src->width, src->height);

	*p = *src;
	if (sve->kind == SVE_JPEG)
		p->pixelformat = V4L2_PIX_FMT_JPEG;
	else
		p->pixelformat = fourcc == V4L2_PIX_FMT_HEVC ? V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	p->bytesperline = 0;
	p->sizeimage = size ? clamp_t(u32, ALIGN(size, SZ_4K), SVE_CAP_MIN, SVE_CAP_MAX) : def;
}

static void sve_to_mp(const struct v4l2_pix_format *p, struct v4l2_pix_format_mplane *mp)
{
	*mp = (struct v4l2_pix_format_mplane){
		.width = p->width, .height = p->height, .pixelformat = p->pixelformat,
		.field = p->field, .colorspace = p->colorspace, .num_planes = 1,
		.ycbcr_enc = p->ycbcr_enc, .quantization = p->quantization,
		.xfer_func = p->xfer_func,
		.plane_fmt[0] = { .sizeimage = p->sizeimage, .bytesperline = p->bytesperline },
	};
}

/* ---- channel setup (stream on/off, job worker) -------------------------- */

static void sve_qp_bounds(struct sve_ctx *ctx, u32 *lo, u32 *hi, u32 *i_hi, u32 *first)
{
	bool hevc = sve_hevc(ctx);

	*lo = min_t(u32, READ_ONCE(ctx->min_qp[hevc]), 51);
	*hi = clamp_t(u32, READ_ONCE(ctx->max_qp[hevc]), *lo, 51);
	/* I frames may go 2 below the P limit, as the backend's presets. */
	*i_hi = max_t(u32, *hi >= 2 ? *hi - 2 : *hi, *lo);
	*first = clamp_t(u32, READ_ONCE(ctx->i_qp[hevc]), *lo, *hi);
}

static void sve_rc_attr(struct sve_ctx *ctx, VENC_RC_ATTR_S *rc)
{
	bool hevc = sve_hevc(ctx);
	u32 fps = sve_fps(ctx), gop = READ_ONCE(ctx->gop);
	u32 kbps = clamp_t(u32, DIV_ROUND_CLOSEST(READ_ONCE(ctx->bitrate), 1000), 2, 409600);

	memset(rc, 0, sizeof(*rc));
	if (ctx->sve->kind == SVE_JPEG) {
		rc->enRcMode = VENC_RC_MODE_MJPEGFIXQP;
		rc->stMjpegFixQp.u32SrcFrameRate = fps;
		rc->stMjpegFixQp.fr32DstFrameRate = fps;
		rc->stMjpegFixQp.u32Qfactor = READ_ONCE(ctx->quality);
	} else if (!ctx->rc_enable) {
		VENC_H264_FIXQP_S *q = hevc ? &rc->stH265FixQp : &rc->stH264FixQp;

		rc->enRcMode = hevc ? VENC_RC_MODE_H265FIXQP : VENC_RC_MODE_H264FIXQP;
		q->u32Gop = gop;
		q->u32SrcFrameRate = fps;
		q->fr32DstFrameRate = fps;
		q->u32IQp = min_t(u32, READ_ONCE(ctx->i_qp[hevc]), 51);
		q->u32PQp = min_t(u32, READ_ONCE(ctx->p_qp[hevc]), 51);
	} else if (ctx->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) {
		VENC_H264_CBR_S *c = hevc ? &rc->stH265Cbr : &rc->stH264Cbr;

		rc->enRcMode = hevc ? VENC_RC_MODE_H265CBR : VENC_RC_MODE_H264CBR;
		c->u32Gop = gop;
		c->u32StatTime = SVE_STAT_TIME;
		c->u32SrcFrameRate = fps;
		c->fr32DstFrameRate = fps;
		c->u32BitRate = kbps;
	} else if (hevc) {
		/* Coda H.264 AVBR never updates its motion level; HEVC uses AVBR. */
		rc->enRcMode = VENC_RC_MODE_H265AVBR;
		rc->stH265AVbr.u32Gop = gop;
		rc->stH265AVbr.u32StatTime = SVE_STAT_TIME;
		rc->stH265AVbr.u32SrcFrameRate = fps;
		rc->stH265AVbr.fr32DstFrameRate = fps;
		rc->stH265AVbr.u32MaxBitRate = kbps;
	} else {
		rc->enRcMode = VENC_RC_MODE_H264VBR;
		rc->stH264Vbr.u32Gop = gop;
		rc->stH264Vbr.u32StatTime = SVE_STAT_TIME;
		rc->stH264Vbr.u32SrcFrameRate = fps;
		rc->stH264Vbr.fr32DstFrameRate = fps;
		rc->stH264Vbr.u32MaxBitRate = kbps;
	}
}

/* FRAME_SKIP_MODE BUF_LIMIT: the vendor RC codes a skipped P picture while
 * its leaky bucket (bits over the per-frame target, starting at 0.4 s of
 * target) exceeds the threshold, so the long-run rate stays under the cap
 * even when QP is already at its maximum. The threshold follows the vendor
 * defaults (1.1 s of the cap for H.264, 1.2 s for H.265). */
static int sve_frame_lost(struct sve_ctx *ctx)
{
	u32 bps = READ_ONCE(ctx->bitrate);
	VENC_FRAMELOST_S fl = {
		.bFrmLostOpen = ctx->rc_enable && READ_ONCE(ctx->frame_skip) ==
				V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_BUF_LIMIT,
		.enFrmLostMode = FRMLOST_PSKIP,
		.u32EncFrmGaps = 0,	/* no limit on consecutive skips */
		.u32FrmLostBpsThr = max_t(u32, bps / 10 * (sve_hevc(ctx) ? 12 : 11), 64000),
	};

	return CVI_VENC_SetFrameLostStrategy(ctx->chn, &fl);
}

static int sve_rc_param(struct sve_ctx *ctx)
{
	VENC_RC_PARAM_S p;
	u32 lo, hi, i_hi, first;
	int ret;

	ret = CVI_VENC_GetRcParam(ctx->chn, &p);
	if (ret)
		return ret;
	sve_qp_bounds(ctx, &lo, &hi, &i_hi, &first);
	p.s32FirstFrameStartQp = first;
	p.s32InitialDelay = 1000;
	if (!ctx->rc_enable) {
		/* fixed QP: the attributes carry the QPs */
	} else if (ctx->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR) {
		if (sve_hevc(ctx)) {
			VENC_PARAM_H265_CBR_S *c = &p.stParamH265Cbr;

			c->u32MinIprop = 1;
			c->u32MaxIprop = 100;
			c->s32MaxReEncodeTimes = 0;
			c->u32MaxQp = hi;
			c->u32MinQp = lo;
			c->u32MaxIQp = i_hi;
			c->u32MinIQp = lo;
		} else {
			VENC_PARAM_H264_CBR_S *c = &p.stParamH264Cbr;

			c->u32MinIprop = 1;
			c->u32MaxIprop = 100;
			c->s32MaxReEncodeTimes = 0;
			c->u32MaxQp = hi;
			c->u32MinQp = lo;
			c->u32MaxIQp = i_hi;
			c->u32MinIQp = lo;
		}
	} else if (sve_hevc(ctx)) {
		VENC_PARAM_H265_AVBR_S *a = &p.stParamH265AVbr;

		a->s32ChangePos = 90;
		a->u32MinIprop = 1;
		a->u32MaxIprop = 100;
		a->s32MaxReEncodeTimes = 0;
		a->u32MaxQp = hi;
		a->u32MinQp = lo;
		a->u32MaxIQp = i_hi;
		a->u32MinIQp = lo;
		a->s32MinStillPercent = SVE_AVBR_MIN_STILL;
		/* The create default (1) pins the still bitrate whatever the target. */
		a->u32MaxStillQP = clamp_t(u32, SVE_AVBR_MAX_STILL_QP, lo, i_hi);
		a->u32MotionSensitivity = SVE_AVBR_MOTION;
		a->s32AvbrFrmLostOpen = 0;
		a->s32AvbrFrmGap = 0;
		a->s32AvbrPureStillThr = 4;
	} else {
		VENC_PARAM_H264_VBR_S *v = &p.stParamH264Vbr;

		v->s32ChangePos = 90;
		v->u32MinIprop = 1;
		v->u32MaxIprop = 100;
		v->s32MaxReEncodeTimes = 0;
		v->u32MaxQp = hi;
		v->u32MinQp = lo;
		v->u32MaxIQp = i_hi;
		v->u32MinIQp = lo;
	}
	return CVI_VENC_SetRcParam(ctx->chn, &p);
}

static int sve_jpeg_quality(struct sve_ctx *ctx)
{
	VENC_JPEG_PARAM_S p;
	int ret;

	ret = CVI_VENC_GetJpegParam(ctx->chn, &p);
	if (ret)
		return ret;
	p.u32Qfactor = READ_ONCE(ctx->quality);
	return CVI_VENC_SetJpegParam(ctx->chn, &p);
}

static void sve_chn_attr(struct sve_ctx *ctx, VENC_CHN_ATTR_S *attr)
{
	VENC_ATTR_S *v = &attr->stVencAttr;
	bool jpeg = ctx->sve->kind == SVE_JPEG;

	memset(attr, 0, sizeof(*attr));
	v->enType = jpeg ? PT_JPEG : sve_hevc(ctx) ? PT_H265 : PT_H264;
	v->u32MaxPicWidth = v->u32PicWidth = ctx->src.width;
	v->u32MaxPicHeight = v->u32PicHeight = ctx->src.height;
	v->u32BufSize = sve_stream_size(ctx->sve, ctx->src.width, ctx->src.height);
	v->bByFrame = CVI_TRUE;
	if (v->enType == PT_H264)
		v->u32Profile = ctx->h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH ?
				H264E_PROFILE_HIGH :
				ctx->h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN ?
				H264E_PROFILE_MAIN : H264E_PROFILE_BASELINE;
	/* H.26x: no bind thread; GetStream waits for the submitted picture. */
	v->bEsBufQueueEn = !jpeg;
	v->bIsoSendFrmEn = !jpeg;
	if (!jpeg) {
		attr->stGopAttr.enGopMode = VENC_GOPMODE_NORMALP;
		attr->stGopAttr.stNormalP.s32IPQpDelta = 2;
	}
	sve_rc_attr(ctx, &attr->stRcAttr);
}

static void sve_chn_release(struct sve_ctx *ctx)
{
	if (ctx->chn < 0)
		return;
	if (ctx->broken) {
		/* A wedged channel may still hold the codec lock that DestroyChn
		 * takes; keep it claimed rather than hang the caller. */
		dev_err(ctx->sve->dev, "VENC channel %d left allocated after a failure\n",
			ctx->chn);
	} else {
		CVI_VENC_StopRecvFrame(ctx->chn);
		CVI_VENC_ResetChn(ctx->chn);
		CVI_VENC_DestroyChn(ctx->chn);
		cvi_vc_drv_venc_unclaim(ctx->chn);
	}
	ctx->chn = -1;
	ctx->broken = false;
}

static void sve_session_stop(struct sve_ctx *ctx)
{
	unsigned int i;

	sve_chn_release(ctx);
	if (ctx->h26x_counted) {
		mutex_lock(&sve_session_lock);
		sve_h26x_sessions--;
		mutex_unlock(&sve_session_lock);
		ctx->h26x_counted = false;
	}
	for (i = 0; i < ARRAY_SIZE(ctx->locked); i++)
		if (ctx->locked[i])
			v4l2_ctrl_grab(ctx->locked[i], false);
}

static int sve_session_start(struct sve_ctx *ctx)
{
	struct sve_dev *sve = ctx->sve;
	VENC_RECV_PIC_PARAM_S recv = { .s32RecvPicNum = -1 };
	VENC_CHN_ATTR_S attr;
	unsigned int i;
	int ret, chn;

	if (!(ctx->sfmt->codecs & sve_codec(ctx->dst.pixelformat)))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ctx->locked); i++)
		if (ctx->locked[i])
			v4l2_ctrl_grab(ctx->locked[i], true);
	if (sve->kind == SVE_H26X) {
		/* Concurrent H.26x channels have locked up the vendor driver. */
		mutex_lock(&sve_session_lock);
		ret = sve_h26x_sessions ? -EBUSY : 0;
		if (!ret)
			sve_h26x_sessions++;
		mutex_unlock(&sve_session_lock);
		if (ret)
			goto fail;
		ctx->h26x_counted = true;
	}
	chn = cvi_vc_drv_venc_claim();
	if (chn < 0) {
		ret = chn;
		goto fail;
	}
	ctx->chn = chn;
	ctx->broken = false;
	sve_chn_attr(ctx, &attr);
	ret = CVI_VENC_CreateChn(chn, &attr);
	if (ret == CVI_SUCCESS && sve->kind == SVE_JPEG) {
		/* Some SG2002 driver revisions leave a fresh JPEG channel stale;
		 * the vendor sequence recreates it once. */
		ret = CVI_VENC_ResetChn(chn);
		if (ret == CVI_SUCCESS)
			ret = CVI_VENC_DestroyChn(chn);
		if (ret == CVI_SUCCESS)
			ret = CVI_VENC_CreateChn(chn, &attr);
		else
			CVI_VENC_DestroyChn(chn);
	}
	if (ret != CVI_SUCCESS) {
		dev_err(sve->dev, "VENC channel %d create failed: %#x\n", chn, ret);
		cvi_vc_drv_venc_unclaim(chn);
		ctx->chn = -1;
		ret = -EBUSY;
		goto fail;
	}
	if (sve->kind == SVE_JPEG) {
		ret = sve_jpeg_quality(ctx);
	} else {
		ret = sve_rc_param(ctx);
		if (ret == CVI_SUCCESS)
			ret = sve_frame_lost(ctx);
		if (ret == CVI_SUCCESS && !sve_hevc(ctx)) {
			VENC_H264_ENTROPY_S e = {};
			u32 mode = ctx->h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN ||
				   ctx->h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH ?
				   H264E_ENTROPY_CABAC : H264E_ENTROPY_CAVLC;

			e.u32EntropyEncModeI = e.u32EntropyEncModeP = e.u32EntropyEncModeB = mode;
			ret = CVI_VENC_SetH264Entropy(chn, &e);
		}
	}
	if (ret == CVI_SUCCESS)
		ret = CVI_VENC_StartRecvFrame(chn, &recv);
	if (ret != CVI_SUCCESS) {
		dev_err(sve->dev, "VENC channel %d setup failed: %#x\n", chn, ret);
		ret = -EINVAL;
		goto fail;
	}
	atomic_set(&ctx->force_idr, 0);	/* a new channel starts with an IDR */
	atomic_set(&ctx->attr_dirty, 0);
	atomic_set(&ctx->param_dirty, 0);
	return 0;
fail:
	sve_session_stop(ctx);
	return ret;
}

/* Reset after a failed picture; the next one is an IDR. */
static void sve_chn_recover(struct sve_ctx *ctx)
{
	VENC_RECV_PIC_PARAM_S recv = { .s32RecvPicNum = -1 };
	int ret;

	atomic64_inc(&ctx->sve->resets);
	CVI_VENC_StopRecvFrame(ctx->chn);
	ret = CVI_VENC_ResetChn(ctx->chn);
	if (ret == CVI_SUCCESS && ctx->sve->kind == SVE_JPEG)
		ret = sve_jpeg_quality(ctx);
	if (ret == CVI_SUCCESS)
		ret = CVI_VENC_StartRecvFrame(ctx->chn, &recv);
	if (ret != CVI_SUCCESS) {
		dev_err(ctx->sve->dev, "VENC channel %d reset failed: %#x\n", ctx->chn, ret);
		ctx->broken = true;
	}
}

/* ---- frame encode (job worker only) ------------------------------------- */

static void sve_fill_frame(struct sve_ctx *ctx, struct vb2_v4l2_buffer *src,
			   VIDEO_FRAME_INFO_S *info)
{
	VIDEO_FRAME_S *f = &info->stVFrame;
	u64 y = ovb_plane_paddr(&src->vb2_buf, 0) + src->vb2_buf.planes[0].data_offset;
	u32 bpl = ctx->src.bytesperline, h = ctx->src.height;

	memset(info, 0, sizeof(*info));
	f->u32Width = ctx->src.width;
	f->u32Height = h;
	f->enPixelFormat = ctx->sfmt->pix;
	f->u32Stride[0] = bpl;
	f->u64PhyAddr[0] = y;
	f->u32Length[0] = bpl * h;
	if (ctx->sfmt->chroma) {
		f->u32Stride[1] = bpl;
		f->u64PhyAddr[1] = y + bpl * h;
		f->u32Length[1] = bpl * h / 2;
	}
	f->u64PTS = div_u64(src->vb2_buf.timestamp, NSEC_PER_USEC);
	f->u32TimeRef = ctx->osequence * 2;
	info->u32PoolId = VB_INVALID_POOLID;
}

/* Marks a picture (VCL) NAL and a random access point in an Annex B run. */
static void sve_scan(const u8 *p, u32 len, bool hevc, bool *vcl, bool *key)
{
	u32 i;

	for (i = 0; i + 3 < len && !*vcl; i++) {
		u8 t;

		if (p[i] || p[i + 1] || p[i + 2] != 1)
			continue;
		if (hevc) {
			t = (p[i + 3] >> 1) & 0x3f;
			*vcl = t < 32;
			*key |= t >= 16 && t <= 23;
		} else {
			t = p[i + 3] & 0x1f;
			*vcl = t >= 1 && t <= 5;
			*key |= t == 5;
		}
		i += 3;
	}
}

static int sve_encode(struct sve_ctx *ctx, struct vb2_v4l2_buffer *src,
		      struct vb2_v4l2_buffer *dst, u32 *bytes, bool *key)
{
	struct sve_dev *sve = ctx->sve;
	bool jpeg = sve->kind == SVE_JPEG, hevc = sve_hevc(ctx), vcl = false, full = false;
	u8 *out = vb2_plane_vaddr(&dst->vb2_buf, 0);
	size_t cap = vb2_plane_size(&dst->vb2_buf, 0);
	VIDEO_FRAME_INFO_S frame;
	VENC_STREAM_S stream;
	u32 len = 0, i;
	int ret, tries;
	u64 t0;

	if (ctx->chn < 0 || ctx->broken || !out)
		return -EIO;
	if (jpeg) {
		if (atomic_xchg(&ctx->param_dirty, 0))
			sve_jpeg_quality(ctx);
	} else {
		if (atomic_xchg(&ctx->attr_dirty, 0)) {
			VENC_CHN_ATTR_S attr;

			ret = CVI_VENC_GetChnAttr(ctx->chn, &attr);
			if (ret == CVI_SUCCESS) {
				sve_rc_attr(ctx, &attr.stRcAttr);
				ret = CVI_VENC_SetChnAttr(ctx->chn, &attr);
			}
			/* The skip threshold follows the bitrate. */
			if (ret == CVI_SUCCESS)
				ret = sve_frame_lost(ctx);
			if (ret != CVI_SUCCESS)
				dev_warn_ratelimited(sve->dev, "rate control update failed: %#x\n", ret);
		}
		if (atomic_xchg(&ctx->param_dirty, 0)) {
			ret = sve_rc_param(ctx);
			if (ret != CVI_SUCCESS)
				dev_warn_ratelimited(sve->dev, "QP update failed: %#x\n", ret);
		}
		if (atomic_xchg(&ctx->force_idr, 0))
			CVI_VENC_RequestIDR(ctx->chn, CVI_TRUE);
	}

	sve_fill_frame(ctx, src, &frame);
	t0 = ktime_get_ns();
	ret = CVI_VENC_SendFrame(ctx->chn, &frame, SVE_SEND_MS);
	if (ret == CVI_ERR_VENC_FRC_NO_ENC)
		return -EAGAIN;
	if (ret != CVI_SUCCESS) {
		/* The engine may have started on the frame: reset before the
		 * OUTPUT buffer goes back. */
		dev_err_ratelimited(sve->dev, "frame %u: SendFrame failed: %#x\n",
				    ctx->osequence, ret);
		if (ret == CVI_ERR_VENC_BUSY)
			atomic64_inc(&sve->timeouts);
		sve_chn_recover(ctx);
		return -EIO;
	}

	/* H.26x may hand out standalone parameter sets first; keep reading
	 * until the picture itself. JPEG is one pack. */
	for (tries = 0; tries < SVE_GET_TRIES && !vcl; tries++) {
		memset(&stream, 0, sizeof(stream));
		ret = CVI_VENC_GetStreamInto(ctx->chn, &stream, SVE_GET_MS, ctx->packs,
					     ARRAY_SIZE(ctx->packs));
		if (ret != CVI_SUCCESS)
			break;
		for (i = 0; i < stream.u32PackCount; i++) {
			const VENC_PACK_S *pk = &stream.pstPack[i];
			u32 n;

			if (!pk->pu8Addr || pk->u32Offset > pk->u32Len)
				continue;
			n = pk->u32Len - pk->u32Offset;
			if (jpeg)
				vcl = true;
			else
				sve_scan(pk->pu8Addr + pk->u32Offset, n, hevc, &vcl, key);
			if (len + n > cap) {
				full = true;
				continue;
			}
			memcpy(out + len, pk->pu8Addr + pk->u32Offset, n);
			len += n;
		}
		ret = CVI_VENC_ReleaseStream(ctx->chn, &stream);
		if (ret != CVI_SUCCESS)
			break;
		if (jpeg)
			vcl = true;
	}
	if (ret != CVI_SUCCESS || !vcl) {
		dev_err_ratelimited(sve->dev, "frame %u: no picture from VENC: %#x\n",
				    ctx->osequence, ret);
		atomic64_inc(&sve->timeouts);
		sve_chn_recover(ctx);
		return -EIO;
	}
	atomic64_add(ktime_get_ns() - t0, &sve->encode_ns);
	if (full) {
		dev_warn_ratelimited(sve->dev, "frame %u: access unit exceeds %zu bytes\n",
				     ctx->osequence, cap);
		return -ENOSPC;
	}
	*bytes = len;
	*key |= jpeg;
	return 0;
}

static void sve_work(struct work_struct *work)
{
	struct sve_dev *sve = container_of(work, struct sve_dev, work);
	struct sve_ctx *ctx = v4l2_m2m_get_curr_priv(sve->m2m);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m_ctx);
	u32 bytes = 0;
	bool key = false, last;
	int ret;

	ret = sve_encode(ctx, src, dst, &bytes, &key);
	if (ret == -EAGAIN) {
		atomic64_inc(&sve->skipped);
	} else if (ret) {
		/* Later pictures must not reference the lost one. */
		atomic_set(&ctx->force_idr, 1);
		atomic64_inc(&sve->errors);
	} else {
		u64 lat = ktime_get_ns() -
			  container_of(src, struct sve_buf, m2m.vb)->queued_ns;

		atomic64_inc(&sve->frames);
		atomic64_add(bytes, &sve->bytes);
		atomic64_add(lat, &sve->latency_ns);
		if (lat > READ_ONCE(sve->latency_max_ns))
			WRITE_ONCE(sve->latency_max_ns, lat);
		atomic_inc(&sve->latency_hist[min_t(u64, div_u64(lat, 500000),
						    ARRAY_SIZE(sve->latency_hist) - 1)]);
	}

	src = v4l2_m2m_src_buf_remove(m2m_ctx);
	src->sequence = ctx->osequence++;
	last = v4l2_m2m_is_last_draining_src_buf(m2m_ctx, src);
	if (ret && !last) {
		/* A skipped or failed frame leaves the CAPTURE buffer queued. */
		v4l2_m2m_buf_done(src, ret == -EAGAIN ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(sve->m2m, m2m_ctx);
		return;
	}
	dst = v4l2_m2m_dst_buf_remove(m2m_ctx);
	v4l2_m2m_buf_copy_metadata(src, dst, false);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (!ret)
		dst->flags |= key ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->csequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : bytes);
	if (last) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_event_queue_fh(&ctx->fh, &sve_eos_event);
		v4l2_m2m_mark_stopped(m2m_ctx);
	}
	v4l2_m2m_buf_done(src, ret && ret != -EAGAIN ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	v4l2_m2m_job_finish(sve->m2m, m2m_ctx);
}

static void sve_device_run(void *priv)
{
	struct sve_ctx *ctx = priv;

	queue_work(ctx->sve->wq, &ctx->sve->work);
}

static const struct v4l2_m2m_ops sve_m2m_ops = {
	.device_run = sve_device_run,
};

/* ---- vb2 ---------------------------------------------------------------- */

static int sve_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct sve_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->src.sizeimage : ctx->dst.sizeimage;
	unsigned int have = vb2_get_num_buffers(q);

	/* OUTPUT buffers come from the shared multimedia heap. */
	if (have >= SVE_MAX_BUFS)
		return -ENOBUFS;
	*nbufs = min(*nbufs, SVE_MAX_BUFS - have);
	if (*nplanes)
		return *nplanes != 1 || sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int sve_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int sve_buf_prepare(struct vb2_buffer *vb)
{
	struct sve_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		u32 off = vb->planes[0].data_offset, size = ctx->src.sizeimage;

		if (vb2_plane_size(vb, 0) < (u64)size + off || (off & 15) ||
		    vb2_get_plane_payload(vb, 0) < (u64)size + off)
			return -EINVAL;
	} else if (vb2_plane_size(vb, 0) < SVE_CAP_MIN) {
		return -EINVAL;
	}
	return 0;
}

static void sve_buf_queue(struct vb2_buffer *vb)
{
	struct sve_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->csequence++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &sve_eos_event);
		return;
	}
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		container_of(vbuf, struct sve_buf, m2m.vb)->queued_ns = ktime_get_ns();
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void sve_return_bufs(struct sve_ctx *ctx, u32 type, enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *b;

	while ((b = V4L2_TYPE_IS_OUTPUT(type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		    v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(b, state);
}

static int sve_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct sve_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_queue *other = V4L2_TYPE_IS_OUTPUT(q->type) ?
				  v4l2_m2m_get_dst_vq(m2m_ctx) : v4l2_m2m_get_src_vq(m2m_ctx);
	int ret = 0;

	v4l2_m2m_update_start_streaming_state(m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->osequence = 0;
		WRITE_ONCE(ctx->sve->latency_max_ns, 0);
	} else {
		ctx->csequence = 0;
	}
	/* The channel exists while both queues stream; a new one starts
	 * with an IDR. */
	if (vb2_is_streaming(other) && ctx->chn < 0)
		ret = sve_session_start(ctx);
	if (ret)
		sve_return_bufs(ctx, q->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void sve_stop_streaming(struct vb2_queue *q)
{
	struct sve_ctx *ctx = vb2_get_drv_priv(q);

	/* m2m STREAMOFF has already waited for a running job. */
	sve_return_bufs(ctx, q->type, VB2_BUF_STATE_ERROR);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	sve_session_stop(ctx);
	if (V4L2_TYPE_IS_OUTPUT(q->type) && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &sve_eos_event);
}

static const struct vb2_ops sve_qops = {
	.queue_setup = sve_queue_setup, .buf_out_validate = sve_buf_out_validate,
	.buf_prepare = sve_buf_prepare, .buf_queue = sve_buf_queue,
	.start_streaming = sve_start_streaming, .stop_streaming = sve_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare, .wait_finish = vb2_ops_wait_finish,
};

static int sve_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct sve_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	/* The engines read OUTPUT in place: contiguous, write-combined. */
	ovb_queue_init(src, false);
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP;
	/* The CPU copies access units into CAPTURE. */
	dst->mem_ops = &vb2_vmalloc_memops;
	for (struct vb2_queue *q = src; q; q = q == src ? dst : NULL) {
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct sve_buf);
		q->ops = &sve_qops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->sve->lock;
		q->dev = ctx->sve->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

/* ---- ioctls ------------------------------------------------------------- */

static int sve_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct sve_dev *sve = video_drvdata(file);

	strscpy(cap->driver, "soph-venc", sizeof(cap->driver));
	strscpy(cap->card, sve->kind == SVE_JPEG ? "SG200x JPEG encoder" :
		"SG200x H.264/H.265 encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", sve->vfd.name);
	return 0;
}

static int sve_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct sve_ctx *ctx = file_ctx(file);
	unsigned int i, n = 0, codec = sve_codec(ctx->dst.pixelformat);

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		/* Raw formats the current coded format accepts. */
		for (i = 0; i < ARRAY_SIZE(sve_raw); i++) {
			if (!(sve_raw[i].codecs & codec))
				continue;
			if (n++ == f->index) {
				f->pixelformat = sve_raw[i].fourcc;
				return 0;
			}
		}
		return -EINVAL;
	}
	if (ctx->sve->kind == SVE_JPEG) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_JPEG;
	} else {
		if (f->index > 1)
			return -EINVAL;
		f->pixelformat = f->index ? V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	}
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int sve_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	struct sve_ctx *ctx = file_ctx(file);
	bool jpeg = ctx->sve->kind == SVE_JPEG;
	unsigned int codec = sve_codec(ctx->dst.pixelformat);

	if (fs->index)
		return -EINVAL;
	if (fs->pixel_format != ctx->dst.pixelformat &&
	    !(jpeg && fs->pixel_format == V4L2_PIX_FMT_JPEG) &&
	    !(!jpeg && (fs->pixel_format == V4L2_PIX_FMT_H264 ||
			fs->pixel_format == V4L2_PIX_FMT_HEVC)) &&
	    !sve_find_raw(fs->pixel_format, codec))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){
		SVE_MIN_DIM, jpeg ? SVE_JPEG_MAX_W : SVE_H26X_MAX_W, 2,
		SVE_MIN_DIM, jpeg ? SVE_JPEG_MAX_H : SVE_H26X_MAX_H, 2,
	};
	return 0;
}

static int sve_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sve_ctx *ctx = file_ctx(file);

	sve_to_mp(V4L2_TYPE_IS_OUTPUT(f->type) ? &ctx->src : &ctx->dst, &f->fmt.pix_mp);
	return 0;
}

static int sve_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sve_ctx *ctx = file_ctx(file);
	struct v4l2_pix_format_mplane *mp = &f->fmt.pix_mp;
	struct v4l2_pix_format p;

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		sve_fill_src(ctx->sve, &p, mp, sve_codec(ctx->dst.pixelformat));
	else
		/* The coded size follows OUTPUT. */
		sve_fill_dst(ctx->sve, &p, &ctx->src, mp->pixelformat, mp->plane_fmt[0].sizeimage);
	sve_to_mp(&p, mp);
	return 0;
}

static void sve_set_src(struct sve_ctx *ctx, const struct v4l2_pix_format_mplane *mp)
{
	sve_fill_src(ctx->sve, &ctx->src, mp, sve_codec(ctx->dst.pixelformat));
	ctx->sfmt = sve_find_raw(ctx->src.pixelformat, SVE_CODEC_H264 | SVE_CODEC_HEVC |
				 SVE_CODEC_JPEG);
}

static int sve_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct sve_ctx *ctx = file_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct v4l2_pix_format_mplane *mp = &f->fmt.pix_mp;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m_ctx, f->type)))
		return -EBUSY;
	sve_try_fmt(file, priv, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		sve_set_src(ctx, mp);
		/* Keep a CAPTURE size the client chose or allocated. */
		sve_fill_dst(ctx->sve, &ctx->dst, &ctx->src, ctx->dst.pixelformat,
			     ctx->dst_size_set || vb2_is_busy(v4l2_m2m_get_dst_vq(m2m_ctx)) ?
			     ctx->dst.sizeimage : 0);
		return 0;
	}
	ctx->dst_size_set = mp->plane_fmt[0].sizeimage != 0;
	sve_fill_dst(ctx->sve, &ctx->dst, &ctx->src, mp->pixelformat, mp->plane_fmt[0].sizeimage);
	/* A raw format the new codec does not take falls back to NV12. */
	if (!(ctx->sfmt->codecs & sve_codec(ctx->dst.pixelformat)) &&
	    !vb2_is_busy(v4l2_m2m_get_src_vq(m2m_ctx))) {
		struct v4l2_pix_format_mplane req;

		sve_to_mp(&ctx->src, &req);
		req.pixelformat = V4L2_PIX_FMT_NV12;
		req.plane_fmt[0].bytesperline = 0;
		sve_set_src(ctx, &req);
	}
	return 0;
}

static int sve_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct sve_ctx *ctx = file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ 0, 0, ctx->src.width, ctx->src.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int sve_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct sve_ctx *ctx = file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	/* The whole input frame is encoded. */
	s->r = (struct v4l2_rect){ 0, 0, ctx->src.width, ctx->src.height };
	return 0;
}

static int sve_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct sve_ctx *ctx = file_ctx(file);

	/* Rate of the raw input; the coded rate is the same. */
	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;
	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe = ctx->tpf;
	return 0;
}

static int sve_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct sve_ctx *ctx = file_ctx(file);
	struct v4l2_fract *t = &a->parm.output.timeperframe;

	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;
	if (t->numerator && t->denominator) {
		if (t->denominator > (u64)t->numerator * SVE_MAX_FPS)
			*t = (struct v4l2_fract){ 1, SVE_MAX_FPS };
		else if (t->denominator < t->numerator)
			*t = (struct v4l2_fract){ 1, 1 };
		ctx->tpf = *t;
		/* Rate control follows from the next frame. */
		atomic_set(&ctx->attr_dirty, 1);
	}
	return sve_g_parm(file, priv, a);
}

static int sve_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *ec)
{
	struct sve_ctx *ctx = file_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret < 0)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))
		return 0;
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret < 0)
		return ret;
	if (ec->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &sve_eos_event);
	if (ec->cmd == V4L2_ENC_CMD_START)
		atomic_set(&ctx->force_idr, 1);
	return 0;
}

static int sve_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static const struct v4l2_ioctl_ops sve_ioctl_ops = {
	.vidioc_querycap = sve_querycap,
	.vidioc_enum_fmt_vid_out = sve_enum_fmt, .vidioc_enum_fmt_vid_cap = sve_enum_fmt,
	.vidioc_enum_framesizes = sve_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = sve_g_fmt, .vidioc_g_fmt_vid_cap_mplane = sve_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = sve_try_fmt, .vidioc_try_fmt_vid_cap_mplane = sve_try_fmt,
	.vidioc_s_fmt_vid_out_mplane = sve_s_fmt, .vidioc_s_fmt_vid_cap_mplane = sve_s_fmt,
	.vidioc_g_selection = sve_g_selection, .vidioc_s_selection = sve_s_selection,
	.vidioc_g_parm = sve_g_parm, .vidioc_s_parm = sve_s_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs, .vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf, .vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon, .vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = sve_encoder_cmd,
	.vidioc_subscribe_event = sve_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- controls ----------------------------------------------------------- */

static int sve_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sve_ctx *ctx = container_of(ctrl->handler, struct sve_ctx, hdl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		WRITE_ONCE(ctx->bitrate, ctrl->val);
		atomic_set(&ctx->attr_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_SKIP_MODE:
		WRITE_ONCE(ctx->frame_skip, ctrl->val);
		atomic_set(&ctx->attr_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		WRITE_ONCE(ctx->gop, ctrl->val);
		atomic_set(&ctx->attr_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->rc_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->rc_enable = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		ctx->h264_profile = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		atomic_set(&ctx->force_idr, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
		WRITE_ONCE(ctx->min_qp[ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP], ctrl->val);
		atomic_set(&ctx->param_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
		WRITE_ONCE(ctx->max_qp[ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP], ctrl->val);
		atomic_set(&ctx->param_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		/* Fixed QP: the I QP. Rate control: the first frame's QP. */
		WRITE_ONCE(ctx->i_qp[ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP], ctrl->val);
		atomic_set(&ctx->attr_dirty, 1);
		atomic_set(&ctx->param_dirty, 1);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		WRITE_ONCE(ctx->p_qp[ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP], ctrl->val);
		atomic_set(&ctx->attr_dirty, 1);
		break;
	case V4L2_CID_JPEG_COMPRESSION_QUALITY:
		/* Q 50 selects the custom tables; 100 is out of range. */
		WRITE_ONCE(ctx->quality, ctrl->val == 50 ? 51 : min(ctrl->val, 99));
		atomic_set(&ctx->param_dirty, 1);
		break;
	default:
		/* fixed: B frames, header mode, HEVC profile */
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops sve_ctrl_ops = { .s_ctrl = sve_s_ctrl };

static int sve_ctrls_init(struct sve_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;
	const struct v4l2_ctrl_ops *ops = &sve_ctrl_ops;
	static const u32 qp_ids[2][4] = {
		{ V4L2_CID_MPEG_VIDEO_H264_MIN_QP, V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
		  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP },
		{ V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
		  V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP },
	};
	static const s32 qp_def[4] = { SVE_DEF_MIN_QP, SVE_DEF_MAX_QP, SVE_DEF_I_QP, SVE_DEF_P_QP };
	unsigned int c, i;

	v4l2_ctrl_handler_init(hdl, 20);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 1, 1, 1);
	if (ctx->sve->kind == SVE_JPEG) {
		v4l2_ctrl_new_std(hdl, ops, V4L2_CID_JPEG_COMPRESSION_QUALITY, 1, 100, 1, 85);
		goto done;
	}
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE, 16000, 409600000, 1, 4000000);
	ctx->locked[0] = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
						 V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
						 V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	ctx->locked[1] = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
					    0, 1, 1, 1);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 65535, 1, 150);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_FRAME_SKIP_MODE,
			       V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_BUF_LIMIT,
			       BIT(V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_LEVEL_LIMIT),
			       V4L2_MPEG_VIDEO_FRAME_SKIP_MODE_DISABLED);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       BIT(V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 1, 1, 1, 1);
	ctx->locked[2] = v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
						 V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
						 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
						 V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	for (c = 0; c < 2; c++)
		for (i = 0; i < 4; i++)
			v4l2_ctrl_new_std(hdl, ops, qp_ids[c][i], 0, 51, 1, qp_def[i]);
done:
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	return v4l2_ctrl_handler_setup(hdl);
}

/* ---- file operations ---------------------------------------------------- */

static int sve_open(struct file *file)
{
	struct sve_dev *sve = video_drvdata(file);
	struct sve_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->sve = sve;
	ctx->chn = -1;
	ctx->dst.pixelformat = sve->kind == SVE_JPEG ? V4L2_PIX_FMT_JPEG : V4L2_PIX_FMT_H264;
	sve_set_src(ctx, &(struct v4l2_pix_format_mplane){
		.width = SVE_DEF_W, .height = SVE_DEF_H, .pixelformat = V4L2_PIX_FMT_NV12 });
	sve_fill_dst(sve, &ctx->dst, &ctx->src, ctx->dst.pixelformat, 0);
	ctx->tpf = (struct v4l2_fract){ 1, 30 };
	ret = sve_ctrls_init(ctx);
	if (ret) {
		kfree(ctx);
		return ret;
	}
	v4l2_fh_init(&ctx->fh, &sve->vfd);
	ctx->fh.ctrl_handler = &ctx->hdl;
	file->private_data = &ctx->fh;
	mutex_lock(&sve->lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(sve->m2m, ctx, sve_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&sve->lock);
		v4l2_fh_exit(&ctx->fh);
		v4l2_ctrl_handler_free(&ctx->hdl);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&sve->lock);
	return 0;
}

static int sve_release(struct file *file)
{
	struct sve_ctx *ctx = file_ctx(file);
	struct sve_dev *sve = ctx->sve;

	mutex_lock(&sve->lock);
	/* Stops both queues, which ends the session. */
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&sve->lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations sve_fops = {
	.owner = THIS_MODULE, .open = sve_open, .release = sve_release,
	.poll = v4l2_m2m_fop_poll, .unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- device ------------------------------------------------------------- */

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sve_dev *sve = video_get_drvdata(to_video_device(dev));
	u64 frames = atomic64_read(&sve->frames);
	u64 enc = atomic64_read(&sve->encode_ns), lat = atomic64_read(&sve->latency_ns);
	int len, i;

	/* Totals (*_sum, the histogram) give a test window's figures from deltas. */
	len = sysfs_emit(buf,
			 "frames %llu\nbytes %llu\nerrors %lld\ntimeouts %lld\nskipped %lld\n"
			 "resets %lld\nencode_us_avg %llu\nencode_us_sum %llu\n"
			 "latency_us_avg %llu\nlatency_us_sum %llu\nlatency_us_max %llu\n",
			 frames, (u64)atomic64_read(&sve->bytes),
			 atomic64_read(&sve->errors), atomic64_read(&sve->timeouts),
			 atomic64_read(&sve->skipped), atomic64_read(&sve->resets),
			 frames ? div64_u64(enc, frames * 1000) : 0, div64_u64(enc, 1000),
			 frames ? div64_u64(lat, frames * 1000) : 0, div64_u64(lat, 1000),
			 div64_u64(READ_ONCE(sve->latency_max_ns), 1000));
	len += sysfs_emit_at(buf, len, "latency_hist_500us");
	for (i = 0; i < ARRAY_SIZE(sve->latency_hist); i++)
		len += sysfs_emit_at(buf, len, " %d", atomic_read(&sve->latency_hist[i]));
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}
static DEVICE_ATTR_RO(stats);

/* Last reference: the node is gone and no file is open. */
static void sve_v4l2_release(struct v4l2_device *v4l2)
{
	struct sve_dev *sve = container_of(v4l2, struct sve_dev, v4l2);

	v4l2_device_unregister(&sve->v4l2);
	v4l2_m2m_release(sve->m2m);
	destroy_workqueue(sve->wq);
	mutex_destroy(&sve->lock);
	kfree(sve);
}

static struct sve_dev *sve_create(struct device *dev, enum sve_kind kind)
{
	const char *name = kind == SVE_JPEG ? "soph-jpegenc" : "soph-venc";
	struct sve_dev *sve;
	int ret;

	sve = kzalloc(sizeof(*sve), GFP_KERNEL);
	if (!sve)
		return ERR_PTR(-ENOMEM);
	sve->dev = dev;
	sve->kind = kind;
	mutex_init(&sve->lock);
	INIT_WORK(&sve->work, sve_work);
	sve->wq = alloc_ordered_workqueue("%s", WQ_HIGHPRI, name);
	if (!sve->wq) {
		ret = -ENOMEM;
		goto err_free;
	}
	sve->m2m = v4l2_m2m_init(&sve_m2m_ops);
	if (IS_ERR(sve->m2m)) {
		ret = PTR_ERR(sve->m2m);
		goto err_wq;
	}
	/* Two nodes share the codec device; name them apart. */
	strscpy(sve->v4l2.name, name, sizeof(sve->v4l2.name));
	ret = v4l2_device_register(dev, &sve->v4l2);
	if (ret)
		goto err_m2m;
	sve->v4l2.release = sve_v4l2_release;
	strscpy(sve->vfd.name, name, sizeof(sve->vfd.name));
	sve->vfd.v4l2_dev = &sve->v4l2;
	sve->vfd.fops = &sve_fops;
	sve->vfd.ioctl_ops = &sve_ioctl_ops;
	sve->vfd.release = video_device_release_empty;
	sve->vfd.lock = &sve->lock;
	sve->vfd.vfl_dir = VFL_DIR_M2M;
	sve->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&sve->vfd, sve);
	ret = video_register_device(&sve->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_put(&sve->v4l2);	/* frees through the release */
		return ERR_PTR(ret);
	}
	if (device_create_file(&sve->vfd.dev, &dev_attr_stats))
		dev_warn(dev, "%s: no stats attribute\n", name);
	dev_info(dev, "V4L2 %s encoder as %s\n", kind == SVE_JPEG ? "JPEG" : "H.264/H.265",
		 video_device_node_name(&sve->vfd));
	return sve;
err_m2m:
	v4l2_m2m_release(sve->m2m);
err_wq:
	destroy_workqueue(sve->wq);
err_free:
	mutex_destroy(&sve->lock);
	kfree(sve);
	return ERR_PTR(ret);
}

void cvi_venc_v4l2_register(struct device *dev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sve_devs); i++) {
		struct sve_dev *sve = sve_create(dev, i ? SVE_JPEG : SVE_H26X);

		if (IS_ERR(sve)) {
			dev_err(dev, "V4L2 encoder %u not registered: %ld\n", i, PTR_ERR(sve));
			continue;
		}
		sve_devs[i] = sve;
	}
}

void cvi_venc_v4l2_unregister(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sve_devs); i++) {
		struct sve_dev *sve = sve_devs[i];

		if (!sve)
			continue;
		sve_devs[i] = NULL;
		device_remove_file(&sve->vfd.dev, &dev_attr_stats);
		/* Open files keep their context until they close. */
		v4l2_device_disconnect(&sve->v4l2);
		video_unregister_device(&sve->vfd);
		v4l2_device_put(&sve->v4l2);
	}
}
