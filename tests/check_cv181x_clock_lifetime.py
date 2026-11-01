#!/usr/bin/env python3
"""Exercise the real CV181x HAL with a host CCF/devres test double."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SHIM = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(n) (1U << (n))
#define MODULE_DEVICE_TABLE(a, b)
#define VCODEC_DBG_TRACE(...) ((void)0)
#define H264_CORE_IDX 1
#define H265_CORE_IDX 0
#define VCDOEC_QUIRK_SUPPORT_FPGA 1
#define VCODEC_QUIRK_SUPPORT_VC_CTRL_REG 2
#define VCODEC_QUIRK_SUPPORT_VC_SBM 4
#define VCODEC_QUIRK_SUPPORT_VC_ADDR_REMAP 8
#define VCODEC_QUIRK_SUPPORT_CLOCK_CONTROL 16
#define JPU_QUIRK_SUPPORT_CLOCK_CONTROL 1
struct clk { const char *name; int refs; };
struct clk_bulk_data { const char *id; struct clk *clk; };
struct device { void (*release)(void *); void *data; };
struct cvi_vpu_device {
 struct device *dev;
 struct clk_bulk_data persistent_clks[7];
 struct clk *clk_vc_src0;
};
struct cvi_jpu_device {
 struct device *dev;
 struct clk_bulk_data persistent_clks[5];
};
struct vpu_ops {
 int (*clk_get)(struct cvi_vpu_device *);
 void (*clk_put)(struct cvi_vpu_device *);
 void (*clk_enable)(struct cvi_vpu_device *, int);
 void (*clk_disable)(struct cvi_vpu_device *, int);
 void (*config_ddr)(struct cvi_vpu_device *);
 unsigned long (*clk_get_rate)(struct cvi_vpu_device *);
};
struct jpu_ops {
 int (*clk_get)(struct cvi_jpu_device *);
 void (*clk_put)(struct cvi_jpu_device *);
 void (*clk_enable)(struct cvi_jpu_device *);
 void (*clk_disable)(struct cvi_jpu_device *);
 void (*config_pll)(struct cvi_jpu_device *);
};
struct vpu_pltfm_data { const struct vpu_ops *ops; unsigned quirks, version; };
struct jpu_pltfm_data { const struct jpu_ops *ops; unsigned quirks, version; };
struct of_device_id { const char *compatible; const void *data; };
typedef struct { unsigned char *virt_addr; } vpudrv_buffer_t;
static uint32_t registers[32];
static struct { vpudrv_buffer_t ctrl_register; } vcodec_dev = {
 .ctrl_register = { .virt_addr = (unsigned char *)registers }
};
static void writel(uint32_t v, void *p) { *(uint32_t *)p = v; }
static unsigned long vpu_clk_get_rate(struct cvi_vpu_device *v) { return 0; }
static int dev_err_probe(struct device *d, int err, const char *fmt) { return err; }
static struct clk clocks[] = {
 {"clk_vc_src0"}, {"clk_cfg_reg_vc"}, {"clk_axi_video_codec"},
 {"clk_h264c"}, {"clk_apb_h264c"}, {"clk_h265c"}, {"clk_apb_h265c"},
 {"clk_jpeg"}, {"clk_apb_jpeg"}
};
static int fail_get, fail_enable = -1, fail_action, prepare_calls;
static int devm_clk_bulk_get(struct device *d, int n, struct clk_bulk_data *bulk)
{
 if (fail_get) return -2;
 for (int i=0; i<n; i++) {
  int j;
  for (j=0; j<ARRAY_SIZE(clocks); j++)
   if (!strcmp(clocks[j].name, bulk[i].id)) break;
  assert(j < ARRAY_SIZE(clocks)); bulk[i].clk = &clocks[j];
 }
 return 0;
}
static void clk_bulk_disable_unprepare(int n, struct clk_bulk_data *bulk)
{
 while (n--) { assert(bulk[n].clk->refs > 0); bulk[n].clk->refs--; }
}
static int clk_bulk_prepare_enable(int n, struct clk_bulk_data *bulk)
{
 prepare_calls++;
 for (int i=0; i<n; i++) {
  if (i == fail_enable) { clk_bulk_disable_unprepare(i, bulk); return -3; }
  bulk[i].clk->refs++;
 }
 return 0;
}
static int devm_add_action_or_reset(struct device *d, void (*fn)(void *), void *p)
{
 if (fail_action) { fn(p); return -4; }
 d->release=fn; d->data=p; return 0;
}
static void release(struct device *d)
{
 assert(d->release); d->release(d->data); d->release=NULL;
}
static void zero_refs(void)
{
 for (int i=0; i<ARRAY_SIZE(clocks); i++) assert(clocks[i].refs == 0);
}
'''
TEST = r'''
int main(void)
{
 struct device vd={0}, jd={0};
 struct cvi_vpu_device v={.dev=&vd};
 struct cvi_jpu_device j={.dev=&jd};
 for (int order=0; order<2; order++) {
  assert(asic_vpu_ops.clk_get(&v)==0);
  assert(asic_jpu_ops.clk_get(&j)==0);
  assert(v.clk_vc_src0==&clocks[0]);
  assert(!asic_vpu_ops.clk_disable && !asic_jpu_ops.clk_disable);
  assert(!asic_jpu_ops.clk_enable);
  int before=prepare_calls;
  for (int frame=0; frame<100000; frame++) {
   asic_vpu_ops.clk_enable(&v, BIT(H264_CORE_IDX));
   assert(registers[0x24/4]==1);
   asic_vpu_ops.clk_enable(&v, BIT(H264_CORE_IDX)|BIT(H265_CORE_IDX));
   assert(registers[0x24/4]==1);
   asic_vpu_ops.clk_enable(&v, BIT(H265_CORE_IDX));
   assert(registers[0x24/4]==2);
   asic_vpu_ops.clk_enable(&v, BIT(H264_CORE_IDX)|BIT(H265_CORE_IDX));
   assert(registers[0x24/4]==2);
  }
  assert(prepare_calls==before);
  for (int i=0; i<ARRAY_SIZE(clocks); i++) assert(clocks[i].refs==(i<3?2:1));
  release(order?&vd:&jd);
  for (int i=0; i<3; i++) assert(clocks[i].refs==1);
  release(order?&jd:&vd); zero_refs();
 }
 /* Missing clocks, every partial bulk enable, and action allocation failure. */
 fail_get=1;
 assert(asic_vpu_ops.clk_get(&v)==-2); assert(asic_jpu_ops.clk_get(&j)==-2);
 zero_refs(); fail_get=0;
 for (int i=0; i<7; i++) {
  fail_enable=i; assert(asic_vpu_ops.clk_get(&v)==-3); zero_refs();
  if (i<5) { assert(asic_jpu_ops.clk_get(&j)==-3); zero_refs(); }
 }
 fail_enable=-1; fail_action=1;
 assert(asic_vpu_ops.clk_get(&v)==-4); zero_refs();
 assert(asic_jpu_ops.clk_get(&j)==-4); zero_refs();
 puts("PASS: 800000 core/PM requests, shared ownership, both teardown orders, probe failures");
 return 0;
}
'''

def main():
    source = SHIM
    for relative in (
        "interdrv/vcodec/hal/cv181x/cvi_vcodec_cfg.c",
        "interdrv/jpeg/hal/cv181x/cvi_jpeg_cfg.c",
    ):
        source += re.sub(r"^#include .*\n", "", (ROOT / relative).read_text(), flags=re.M)
    source += TEST
    with tempfile.TemporaryDirectory(prefix="cv181x-clock-test-") as directory:
        cfile = Path(directory) / "test.c"
        binary = Path(directory) / "test"
        cfile.write_text(source)
        subprocess.run([os.environ.get("CC", "cc"), "-std=gnu11", str(cfile), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)

if __name__ == "__main__":
    main()
