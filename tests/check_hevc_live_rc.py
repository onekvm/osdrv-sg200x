#!/usr/bin/env python3
"""Run the driver's live HEVC rate controller with a recording VPU stub."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1] / "interdrv/cvi_vc_drv"
SOURCE = (ROOT / "vcodec/sample/main_enc_cvitest.c").read_text()


def function(name, source=SOURCE):
    """Select the definition, skipping prototypes and commented legacy code."""
    match = re.search(r"^(?:static (?:void|int)|CVI_S32) " + name + r"\([^;{}]*\)\s*\{.*?^\}",
                      source, re.MULTILINE | re.DOTALL)
    if not match:
        raise ValueError(f"missing {name}")
    return match.group()


CHANNEL = r"""
#include <stdio.h>
#include <stdint.h>
typedef uint32_t VB_POOL;
#include <linux/cvi_comm_venc.h>
#undef CVI_VENC_API
#undef CVI_VENC_ERR
#define CVI_VENC_API(...) ((void)0)
#define CVI_VENC_ERR(...) ((void)0)
static int hevc_live_intra_qp = 1;
typedef struct { int bAttrChange; } Variables;
typedef struct {
    VENC_CHN_ATTR_S *pChnAttr;
    Variables *pChnVars;
    int chnMutex;
} venc_chn_context;
static VENC_CHN_ATTR_S current = {
    .stVencAttr.enType = PT_H265, .stRcAttr.enRcMode = VENC_RC_MODE_H265AVBR,
    .stGopAttr.enGopMode = VENC_GOPMODE_NORMALP,
    .stGopAttr.stNormalP.s32IPQpDelta = 2
};
static Variables vars;
static venc_chn_context channel = {&current, &vars, 0};
static struct { venc_chn_context *chn_handle[1]; } channels = {{&channel}}, *handle = &channels;
#define check_chn_handle(ch) ((ch) == 0 ? CVI_SUCCESS : CVI_FAILURE)
#define MUTEX_LOCK(p) (assert(!*(p)), (*(p))++)
#define MUTEX_UNLOCK(p) assert((*(p))-- == 1)
"""

SHIM = r"""
#include <assert.h>
#include <string.h>
typedef int BOOL, RetCode;
typedef unsigned Uint32;
enum { FALSE, TRUE, STD_AVC, STD_HEVC, RC_MODE_CBR, RC_MODE_AVBR, RC_MODE_QPMAP,
       RC_MODE_UBR, E_BITRATE, E_FRAMERATE, OPT_COMMON, ENC_SET_PARA_CHANGE,
       ENC_SET_BITRATE, MAX_TRANSRATE, AVBR_MAX_BITRATE_WIN = 20 };
enum { ENC_RC_TRANS_RATE_CHANGE=1, ENC_RC_TARGET_RATE_CHANGE=2,
       ENC_FRAME_RATE_CHANGE=4, ENC_RC_MIN_MAX_QP_CHANGE=8, ENC_RC_PARAM_CHANGE=16 };
#define RETCODE_SUCCESS 0
#define CVI_VC_IF(...) ((void)0)
#define CVI_VC_ERR(...) ((void)0)
#define CVI_VC_INFO(...) ((void)0)
#define CVI_VC_TRACE(...) ((void)0)
#define CLIP3(a,b,n) ((n)<(a)?(a):(n)>(b)?(b):(n))
#define osal_memset memset
typedef struct {
    int cuLevelRCEnable, hvsQPEnable, hvsQpScaleEnable, hvsQpScale;
    int bitAllocMode, initBufLevelx8, maxDeltaQp, intraQpOffset;
    int enable_option, rcEnable, initialRcQp, initialDelay, changeParaMode;
    int bitRate, transRate, frameRate, maxQp, minQp;
} EncChangeParam, EncHevcParam;
typedef struct {
    int bitstreamFormat, userQpMaxI, userQpMaxP, userQpMinI, userQpMinP;
    int initialDelay, rcMode, statTime, bitRate, frameRateInfo;
    struct { EncHevcParam hevcParam; } EncStdParam;
} EncOpenParam;
typedef struct {
    int rcMode, rcEnable, targetBitrate, maximumBitrate, framerate;
    int lastFwTargetBitrate, lastFwMaxQp, lastFwIntraQpOffset, lastPicQp;
    int fwRcRetryFrames, fwFpsPending, periodMotionLvRaw, resetCtuLevelRC, avbrChangeBrEn;
} stRcInfo;
typedef struct { stRcInfo rcInfo; } Instance, *EncHandle;
typedef struct { int is_i_period, idr_request; } EncParam;
typedef struct { struct { int timing_info_present_flag, time_scale, num_units_in_tick; }
                 timing_info; } cviH265Vui, cviH264Vui;
typedef struct {
    struct { int s32IPQpDelta; cviH265Vui h265Vui; cviH264Vui h264Vui; } cviEc;
} TestEncConfig;
typedef struct { EncOpenParam encOP; TestEncConfig encConfig; } stTestEncoder;

static int calls, fail, skipChecks, motion;
static EncChangeParam cmd;
static int VPU_EncGiveCommand(EncHandle h, int op, void *arg) {
    assert(h && op == ENC_SET_PARA_CHANGE);
    cmd = *(EncChangeParam *)arg;
    calls++;
    return fail;
}
static int cviEncRc_GetParam(stRcInfo *r, int what) {
    return what == E_BITRATE ? r->maximumBitrate : r->framerate;
}
static void cviEncRc_SetParam(stRcInfo *r, EncOpenParam *p, int what) {
    if (what == E_BITRATE) {
        r->maximumBitrate = p->bitRate;
        r->targetBitrate = p->bitRate * 9 / 10;
    } else r->framerate = p->frameRateInfo;
}
#define cviEnc_Avbr_PicCtrl(...) motion
#define cviEncRc_Avbr_GetQpDelta(...) 0
#define setMinMaxQpByDelta(...) assert(0)
#define cviEncRc_UpdateFrameSkipSetting(...) (++skipChecks)
#define cviEncRc_ChkFrameSkipByBitrate(...) 0
#define cviEncRc_Avbr_CheckFrameSkip(...) 0
#define cviForcePicTypeCtrl(p,e,i,s,f) ((void)(f))
"""

TEST = r"""
static Instance vpu = {.rcInfo = {
    .rcMode=RC_MODE_AVBR, .rcEnable=1, .maximumBitrate=6000, .targetBitrate=5400,
    .lastFwTargetBitrate=5400, .lastFwMaxQp=46, .lastFwIntraQpOffset=-2,
    .lastPicQp=48, .framerate=60
}};
static stTestEncoder enc = {.encOP = {
    .bitstreamFormat=STD_HEVC, .rcMode=RC_MODE_AVBR, .userQpMaxI=46, .userQpMaxP=46,
    .userQpMinI=12, .userQpMinP=12, .EncStdParam.hevcParam.intraQpOffset=-2
}};
static EncParam pic;

static void update(int cap, int delta, int fps) {
    VENC_CHN_ATTR_S next = current;
    cviVidChnAttr a = {0};
    next.stRcAttr.stH265AVbr.u32MaxBitRate = cap;
    next.stRcAttr.stH265AVbr.fr32DstFrameRate = fps;
    next.stGopAttr.stNormalP.s32IPQpDelta = delta;
    vars.bAttrChange = 0;
    assert(CVI_VENC_SetChnAttr(0, &next) == CVI_SUCCESS);
    assert(vars.bAttrChange && !channel.chnMutex);
    assert(_cvi_h26x_trans_chn_attr(&current, &a) == CVI_SUCCESS);
    assert(a.updateIntraQp == hevc_live_intra_qp);
    assert(cviVEncOpSetChnAttr(&enc, &a) == 0);
}

static void reject(int delta) {
    VENC_CHN_ATTR_S next = current;
    next.stRcAttr.stH265AVbr.u32MaxBitRate = 1000;
    next.stGopAttr.stNormalP.s32IPQpDelta = delta;
    vars.bAttrChange = 0;
    assert(CVI_VENC_SetChnAttr(0, &next) == CVI_ERR_VENC_GOP_ATTR);
    assert(!vars.bAttrChange && !channel.chnMutex);
    assert(current.stRcAttr.stH265AVbr.u32MaxBitRate == 6000);
    assert(current.stGopAttr.stNormalP.s32IPQpDelta == 2);
}
static void frame(void) {
    static unsigned index;
    cviPicParamChangeCtrl(&vpu, &enc.encConfig, &enc.encOP, &pic, ++index);
    assert(skipChecks == (int)index && !pic.idr_request);
}

int main(void) {
    update(6000, 2, 60);
    frame();
    assert(!calls);
    reject(-11);
    reject(31);
    hevc_live_intra_qp = 0;
    update(6000, -8, 60);
    frame();
    assert(!calls && current.stGopAttr.stNormalP.s32IPQpDelta == 2);
    hevc_live_intra_qp = 1;
    // No motion trigger. A new ceiling must still reach the VPU immediately.
    update(2000, 2, 60);
    frame();
    assert(calls == 1 && cmd.bitRate == 1800);
    assert(!(cmd.enable_option & ENC_RC_MIN_MAX_QP_CHANGE));
    update(2000, -8, 60);
    frame();
    assert(calls == 2 && cmd.intraQpOffset == 8);
    assert(cmd.enable_option == (ENC_RC_MIN_MAX_QP_CHANGE | ENC_RC_PARAM_CHANGE));
    assert(cmd.minQp == 12 && cmd.maxQp == 46);
    motion = 1;
    for (int n = 0; n < 100; n++) frame();
    assert(calls == 2);
    motion = 0;
    update(4000, 2, 60);
    frame();
    assert(calls == 3 && cmd.bitRate == 3600 && cmd.intraQpOffset == -2);
    assert(cmd.enable_option & ENC_RC_MIN_MAX_QP_CHANGE);

    // Fail a joint update. The cached settings must describe the last success.
    fail = 1;
    pic.is_i_period = 1;
    vpu.rcInfo.periodMotionLvRaw = 80;
    update(1600, -8, 30);
    frame();
    assert(calls == 4 && cmd.initialRcQp == 51 && cmd.intraQpOffset == 8);
    assert(vpu.rcInfo.lastFwTargetBitrate == 3600 && vpu.rcInfo.lastFwIntraQpOffset == -2);
    fail = 0;
    pic.is_i_period = 0;
    update(1500, -8, 30);
    for (int n = 1; n < AVBR_MAX_BITRATE_WIN; n++) frame();
    assert(calls == 4);
    frame();
    assert(calls == 5 && cmd.frameRate == 30 && cmd.bitRate == 1350);
    assert(cmd.intraQpOffset == 8 && (cmd.enable_option & ENC_FRAME_RATE_CHANGE));
    frame();
    assert(calls == 5);

    // The full NormalP range is signed. Clamp the initial QP at both ends.
    vpu.rcInfo.periodMotionLvRaw = 0;
    vpu.rcInfo.lastPicQp = 5;
    pic.is_i_period = 1;
    update(1500, 30, 30);
    frame();
    assert(calls == 6 && cmd.initialRcQp == 0 && cmd.intraQpOffset == -30);
    update(1500, -10, 30);
    frame();
    assert(calls == 7 && cmd.intraQpOffset == 10);
    update(1500, 0, 30);
    frame();
    assert(calls == 8 && cmd.intraQpOffset == 0);

    // An unrelated codec must not change the HEVC settings.
    enc.encOP.bitstreamFormat = STD_AVC;
    update(1500, 2, 30);
    assert(enc.encOP.EncStdParam.hevcParam.intraQpOffset == 0);
    return 0;
}
"""


def main():
    interface = (ROOT / "vcodec/sample/cvi_h265_interface.h").read_text()
    attr = interface[interface.index("typedef struct _cviVidChnAttr_"):
                     interface.index("} cviVidChnAttr;") + len("} cviVidChnAttr;")]
    channel = (ROOT / "module/src/cvi_venc.c").read_text()
    bounds = [line for line in (ROOT / "include/cvi_venc.h").read_text().splitlines()
              if line.startswith("#define CVI_H26X_NORMALP_IP_QP_DELTA_")]
    functions = [function("CVI_VENC_SetChnAttr", channel),
                 function("_cvi_h26x_trans_chn_attr", channel)]
    functions += [function(name) for name in (
        "setInitRcQp", "avbrFwMaxQp", "issueFwRcChange",
        "cviPicParamChangeCtrl", "cviVEncOpSetChnAttr",
    )]
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "hevc-rc"
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Werror",
                        "-D__CV181X__", "-I", ROOT.parent / "include/common/uapi",
                        "-x", "c", "-", "-o", binary], check=True, text=True,
                       input="\n".join([SHIM, attr, CHANNEL, *bounds, *functions, TEST]))
        subprocess.run([binary], check=True)
    print("HEVC live rate control passed")


if __name__ == "__main__":
    main()
