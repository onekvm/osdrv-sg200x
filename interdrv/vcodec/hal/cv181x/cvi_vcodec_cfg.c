/*
 * Copyright (C) Cvitek Co., Ltd. 2019-2021. All rights reserved.
 *
 * File Name: cfg_cv182x.c
 * Description: camera interface driver
 */

#include <linux/module.h>
#include <linux/cdev.h>
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/io.h>
#include "cvi_vcodec.h"
#include "vcodec_common.h"

static void vpu_cfg_clk_enable(struct cvi_vpu_device *vdev, int mask);
static int vpu_cfg_clk_get(struct cvi_vpu_device *vdev);
static void vpu_fpga_init(struct cvi_vpu_device *vdev, int mask);

const struct vpu_ops asic_vpu_ops = {
	.clk_get = vpu_cfg_clk_get,
	.clk_put = NULL,
	.clk_enable = vpu_cfg_clk_enable,
	.clk_disable = NULL,
	.config_ddr = NULL,
	.clk_get_rate = vpu_clk_get_rate,
};

const struct vpu_ops fpga_vpu_ops = {
	.clk_get = NULL,
	.clk_put = NULL,
	.clk_enable = vpu_fpga_init,
	.clk_disable = NULL,
	.config_ddr = NULL,
	.clk_get_rate = NULL,
};

static const struct vpu_pltfm_data fpga_vpu_pdata = {
	.ops = &fpga_vpu_ops,
	.quirks = VCDOEC_QUIRK_SUPPORT_FPGA          |
		  VCODEC_QUIRK_SUPPORT_VC_CTRL_REG   |
		  VCODEC_QUIRK_SUPPORT_VC_SBM        |
		  VCODEC_QUIRK_SUPPORT_VC_ADDR_REMAP,
	.version = 0x1821A,
};

static const struct vpu_pltfm_data pxp_vpu_pdata = {
	.ops = NULL,
	.quirks = VCODEC_QUIRK_SUPPORT_VC_CTRL_REG |
		  VCODEC_QUIRK_SUPPORT_VC_SBM      |
		  VCODEC_QUIRK_SUPPORT_VC_ADDR_REMAP,
	.version = 0x1821A,
};

static const struct vpu_pltfm_data asic_vpu_pdata = {
	.ops = &asic_vpu_ops,
	.quirks = VCODEC_QUIRK_SUPPORT_CLOCK_CONTROL |
		  VCODEC_QUIRK_SUPPORT_VC_CTRL_REG   |
		  VCODEC_QUIRK_SUPPORT_VC_SBM        |
		  VCODEC_QUIRK_SUPPORT_VC_ADDR_REMAP,
	.version = 0x1821A,
};

const struct of_device_id cvi_vpu_match_table[] = {
	{ .compatible = "cvitek,fpga-vcodec", .data = &fpga_vpu_pdata},  // for fpga
	{ .compatible = "cvitek,pxp-vcodec",  .data = &pxp_vpu_pdata},   // for pxp
	{ .compatible = "cvitek,asic-vcodec", .data = &asic_vpu_pdata},  // for asic
	{},
};

MODULE_DEVICE_TABLE(of, cvi_vpu_match_table);

static void sram_share_config(vpudrv_buffer_t *pReg, int mask)
{
	if (mask & BIT(H264_CORE_IDX)) {
		// devmem 0xb030024 32 1
		writel(0x1, pReg->virt_addr + 0x24);
	} else if (mask & BIT(H265_CORE_IDX)) {
		// devmem 0xb030024 32 2
		writel(0x2, pReg->virt_addr + 0x24);
	}
}

/*
 * CV181x deliberately keeps codec clocks running between commands. Own a
 * single reference per clock for the device lifetime instead of acquiring
 * another one each time VDI toggles its software clock_state. JPEG holds its
 * own references to the three shared clocks through CCF.
 */
static void vpu_cfg_clk_release(void *data)
{
	struct cvi_vpu_device *vdev = data;

	clk_bulk_disable_unprepare(ARRAY_SIZE(vdev->persistent_clks),
				   vdev->persistent_clks);
}

static int vpu_cfg_clk_get(struct cvi_vpu_device *vdev)
{
	static const char * const names[] = {
		"clk_vc_src0", "clk_cfg_reg_vc", "clk_axi_video_codec",
		"clk_h264c", "clk_apb_h264c", "clk_h265c", "clk_apb_h265c",
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(names); i++)
		vdev->persistent_clks[i].id = names[i];

	ret = devm_clk_bulk_get(vdev->dev, ARRAY_SIZE(vdev->persistent_clks),
				vdev->persistent_clks);
	if (ret)
		return dev_err_probe(vdev->dev, ret, "failed to get VPU clocks\n");

	/* bulk prepare/enable unwinds partial acquisition on any failure. */
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(vdev->persistent_clks),
				     vdev->persistent_clks);
	if (ret)
		return dev_err_probe(vdev->dev, ret, "failed to enable VPU clocks\n");

	vdev->clk_vc_src0 = vdev->persistent_clks[0].clk;
	return devm_add_action_or_reset(vdev->dev, vpu_cfg_clk_release, vdev);
}

static void vpu_cfg_clk_enable(struct cvi_vpu_device *vdev, int mask)
{
	/* The combined mask is used by PM for shared registers, not to select
	 * an SRAM owner. Single-core requests must still select SRAM on every
	 * command, including H.264/H.265 switches. Both core clocks stay on.
	 */
	if (mask == BIT(H264_CORE_IDX) || mask == BIT(H265_CORE_IDX))
		sram_share_config(&vcodec_dev.ctrl_register, mask);
}

static void vpu_fpga_init(struct cvi_vpu_device *vdev, int mask)
{
	vpudrv_buffer_t *pReg = &vcodec_dev.ctrl_register;

	VCODEC_DBG_TRACE("mask = 0x%X\n", mask);

	sram_share_config(pReg, mask);

	writel(0xF8, pReg->virt_addr + 0x8);    // reg_dummy
#if 0
	writel(0xFF, pReg->virt_addr + 0x30);   // reg_dis_fab_lp_opt, bus low power control off
#endif
}
