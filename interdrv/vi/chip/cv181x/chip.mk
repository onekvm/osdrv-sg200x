soph_vi-objs += chip/$(CVIARCH_L)/vi.o
soph_vi-objs += chip/$(CVIARCH_L)/vi_ext.o
soph_vi-objs += chip/$(CVIARCH_L)/cmdq.o
soph_vi-objs += chip/$(CVIARCH_L)/vi_sdk_layer.o
soph_vi-objs += chip/$(CVIARCH_L)/vi_isp_buf_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vi_raw_dump.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_drv.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_subsys_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_fe_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_be_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_raw_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_rgb_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_yuv_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_tun_ip_ctrl.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_ip_test_case.o
soph_vi-objs += chip/$(CVIARCH_L)/vip/vi_perf_chk.o
soph_vi-objs += chip/$(CVIARCH_L)/proc/vi_proc.o
soph_vi-objs += chip/$(CVIARCH_L)/proc/vi_dbg_proc.o
soph_vi-objs += chip/$(CVIARCH_L)/proc/vi_isp_proc.o

ifneq ($(filter y m,$(CONFIG_VIDEOBUF2_V4L2)),)
soph_vi-objs += chip/$(CVIARCH_L)/vi_v4l2.o
ccflags-y += -DCVI_VI_V4L2
endif
