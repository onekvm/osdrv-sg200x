/*
 * Copyright (C) Cvitek Co., Ltd. 2019-2021. All rights reserved.
 *
 * File Name: cv182x_jpeg_cfg.c
 * Description: jpeg cv182x implementation
 */

#include <linux/module.h>
#include <linux/clk.h>
#include <linux/of.h>
#include "cvi_jpeg.h"
#include "jpeg_common.h"

static int jpu_cfg_clk_get(struct cvi_jpu_device *jdev);
// static void jpu_fpga_init(struct cvi_jpu_device *jdev);

const struct jpu_ops asic_jpu_ops = {
	.clk_get = jpu_cfg_clk_get,
	.clk_put = NULL,
	.clk_enable = NULL,
	.clk_disable = NULL,
	.config_pll = NULL,
};
#if 0

const struct jpu_ops fpga_jpu_ops = {
	.clk_get = NULL,
	.clk_put = NULL,
	.clk_enable = jpu_fpga_init,
	.clk_disable = NULL,
	.config_pll = NULL,
};

static const struct jpu_pltfm_data fpga_jpu_pdata = {
	.ops = &fpga_jpu_ops,
	.quirks = JPU_QUIRK_SUPPORT_FPGA,
	.version = 0x1821A,
};

static const struct jpu_pltfm_data pxp_jpu_pdata = {
	.ops = NULL,
	.quirks = 0,
	.version = 0x1821A,
};
#endif
static const struct jpu_pltfm_data asic_jpu_pdata = {
	.ops = &asic_jpu_ops,
	.quirks = JPU_QUIRK_SUPPORT_CLOCK_CONTROL,
	.version = 0x1821A,
};

const struct of_device_id cvi_jpu_match_table[] = {
#if 0
	{ .compatible = "cvitek,fpga-jpeg", .data = &fpga_jpu_pdata},  // for fpga
	{ .compatible = "cvitek,pxp-jpeg",  .data = &pxp_jpu_pdata},   // for pxp
#endif
	{ .compatible = "cvitek,asic-jpeg", .data = &asic_jpu_pdata},  // for asic
	{},
};

MODULE_DEVICE_TABLE(of, cvi_jpu_match_table);

/* Match VPU's always-on policy, with independent CCF ownership. */
static void jpu_cfg_clk_release(void *data)
{
	struct cvi_jpu_device *jdev = data;

	clk_bulk_disable_unprepare(ARRAY_SIZE(jdev->persistent_clks),
				   jdev->persistent_clks);
}

static int jpu_cfg_clk_get(struct cvi_jpu_device *jdev)
{
	static const char * const names[] = {
		"clk_vc_src0", "clk_cfg_reg_vc", "clk_axi_video_codec",
		"clk_jpeg", "clk_apb_jpeg",
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(names); i++)
		jdev->persistent_clks[i].id = names[i];

	ret = devm_clk_bulk_get(jdev->dev, ARRAY_SIZE(jdev->persistent_clks),
				jdev->persistent_clks);
	if (ret)
		return dev_err_probe(jdev->dev, ret, "failed to get JPEG clocks\n");

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(jdev->persistent_clks),
				     jdev->persistent_clks);
	if (ret)
		return dev_err_probe(jdev->dev, ret, "failed to enable JPEG clocks\n");

	return devm_add_action_or_reset(jdev->dev, jpu_cfg_clk_release, jdev);
}
#if 0
static void jpu_fpga_init(struct cvi_jpu_device *jdev)
{
#if 0
	jpudrv_buffer_t *pReg = &jdev->jpu_control_register;

	writel(0xFF, pReg->virt_addr + 0x30); // reg_dis_fab_lp_opt, bus low power control off
#endif
}
#endif