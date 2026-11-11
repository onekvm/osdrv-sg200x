/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Physically contiguous vb2 buffers for the SG200x V4L2 drivers.
 *
 * The kernel has neither videobuf2-dma-contig nor a default CMA area: the
 * multimedia memory is the ION heap the vendor modules use (lazy-cma first,
 * the reserved carveout on older device trees). Buffers come from
 * cvi_ion_alloc_nofd() and are exported as dma-bufs whose single
 * scatterlist entry carries the bus address. Imports accept any dma-buf that
 * maps to one contiguous bus range below 4 GiB, which covers buffers exported
 * by the other SG200x V4L2 nodes and ION/lazy-cma allocations.
 *
 * Mappings are write-combined unless the queue asks for cached buffers
 * (ovb_queue_init(q, true)). Cached buffers are cleaned before the device
 * uses them and, on capture queues, invalidated before user space sees them.
 * Imported buffers are synchronized by their exporter.
 *
 * Include this file from exactly one source file of each module.
 */
#ifndef ONEKVM_VB2_ION_H
#define ONEKVM_VB2_ION_H

#include <linux/dma-buf.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/refcount.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include <media/videobuf2-memops.h>
#include <media/videobuf2-v4l2.h>

/* -I$(srctree)/drivers/staging/android, as soph_sys uses. */
#include "ion/ion.h"
#include "ion/cvitek/cvitek_ion_alloc.h"

MODULE_IMPORT_NS("DMA_BUF");

/* soph_sys: dma_sync_single_* on the SYS device. */
extern int sys_cache_invalidate(u64 addr_p, void *addr_v, u32 len);
extern int sys_cache_flush(u64 addr_p, void *addr_v, u32 len);

struct ovb_buf {
	struct device *dev;
	unsigned long size;
	phys_addr_t paddr;
	enum dma_data_direction dir;
	bool cached;

	/* own allocation */
	struct ion_buffer *ion;
	void *vaddr;
	refcount_t refcount;
	struct vb2_vmarea_handler handler;

	/* import */
	struct dma_buf *db;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	struct iosys_map map;
};

struct ovb_attachment {
	struct sg_table sgt;
};

/* The queue's drv_priv is the driver's; the cache policy travels in an
 * otherwise unused dma_attrs bit. */
#define OVB_ATTR_CACHED		(1UL << 30)

static inline void ovb_clean(struct ovb_buf *buf)
{
	if (buf->cached)
		sys_cache_flush(buf->paddr, buf->vaddr, buf->size);
}

static inline void ovb_invalidate(struct ovb_buf *buf)
{
	if (buf->cached)
		sys_cache_invalidate(buf->paddr, buf->vaddr, buf->size);
}

static void *ovb_kmap(struct ovb_buf *buf)
{
	if (!buf->vaddr && buf->ion && !ion_buf_begin_cpu_access(buf->ion))
		buf->vaddr = buf->ion->vaddr;
	return buf->vaddr;
}

static void ovb_put(void *buf_priv);

/* ---- exporter ----------------------------------------------------------- */

static int ovb_dmabuf_attach(struct dma_buf *dbuf, struct dma_buf_attachment *att)
{
	struct ovb_buf *buf = dbuf->priv;
	unsigned long pfn = PHYS_PFN(buf->paddr);
	struct ovb_attachment *a;

	a = kzalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	if (sg_alloc_table(&a->sgt, 1, GFP_KERNEL)) {
		kfree(a);
		return -ENOMEM;
	}
	/* The vendor carveout is no-map memory without struct pages. */
	sg_set_page(a->sgt.sgl, pfn_valid(pfn) ? pfn_to_page(pfn) : NULL, buf->size, 0);
	/* No IOMMU: the bus address is the physical address. */
	sg_dma_address(a->sgt.sgl) = buf->paddr;
	sg_dma_len(a->sgt.sgl) = buf->size;
	att->priv = a;
	return 0;
}

static void ovb_dmabuf_detach(struct dma_buf *dbuf, struct dma_buf_attachment *att)
{
	struct ovb_attachment *a = att->priv;

	sg_free_table(&a->sgt);
	kfree(a);
}

static struct sg_table *ovb_dmabuf_map(struct dma_buf_attachment *att,
				       enum dma_data_direction dir)
{
	return &((struct ovb_attachment *)att->priv)->sgt;
}

static void ovb_dmabuf_unmap(struct dma_buf_attachment *att, struct sg_table *sgt,
			     enum dma_data_direction dir)
{
}

static void ovb_dmabuf_release(struct dma_buf *dbuf)
{
	ovb_put(dbuf->priv);
}

static int ovb_dmabuf_begin_cpu_access(struct dma_buf *dbuf, enum dma_data_direction dir)
{
	ovb_invalidate(dbuf->priv);
	return 0;
}

static int ovb_dmabuf_end_cpu_access(struct dma_buf *dbuf, enum dma_data_direction dir)
{
	ovb_clean(dbuf->priv);
	return 0;
}

static int ovb_dmabuf_vmap(struct dma_buf *dbuf, struct iosys_map *map)
{
	void *vaddr = ovb_kmap(dbuf->priv);

	if (!vaddr)
		return -ENOMEM;
	iosys_map_set_vaddr(map, vaddr);
	return 0;
}

static int ovb_remap(struct ovb_buf *buf, struct vm_area_struct *vma)
{
	unsigned long size = vma->vm_end - vma->vm_start;

	if (vma->vm_pgoff || size > PAGE_ALIGN(buf->size))
		return -EINVAL;
	if (!buf->cached)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return remap_pfn_range(vma, vma->vm_start, PHYS_PFN(buf->paddr), size,
			       vma->vm_page_prot);
}

static int ovb_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	return ovb_remap(dbuf->priv, vma);
}

static const struct dma_buf_ops ovb_dmabuf_ops = {
	.attach = ovb_dmabuf_attach,
	.detach = ovb_dmabuf_detach,
	.map_dma_buf = ovb_dmabuf_map,
	.unmap_dma_buf = ovb_dmabuf_unmap,
	.begin_cpu_access = ovb_dmabuf_begin_cpu_access,
	.end_cpu_access = ovb_dmabuf_end_cpu_access,
	.vmap = ovb_dmabuf_vmap,
	.mmap = ovb_dmabuf_mmap,
	.release = ovb_dmabuf_release,
};

/* ---- vb2 memory operations ---------------------------------------------- */

static void *ovb_alloc(struct vb2_buffer *vb, struct device *dev, unsigned long size)
{
	struct vb2_queue *q = vb->vb2_queue;
	/* REQBUFS with V4L2_MEMORY_FLAG_NON_COHERENT also asks for cached memory. */
	bool cached = (q->dma_attrs & OVB_ATTR_CACHED) || q->non_coherent_mem;
	struct ovb_buf *buf;
	char *name;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	size = PAGE_ALIGN(size);
	buf->ion = cvi_ion_alloc_nofd(ION_HEAP_TYPE_CUSTOM, size, cached);
	if (IS_ERR(buf->ion))
		buf->ion = cvi_ion_alloc_nofd(ION_HEAP_TYPE_CARVEOUT, size, cached);
	if (IS_ERR(buf->ion)) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	/* The heaps vfree() the name. */
	name = vmalloc(MAX_ION_BUFFER_NAME);
	if (name) {
		strscpy(name, dev_name(dev), MAX_ION_BUFFER_NAME);
		buf->ion->name = name;
	}
	buf->dev = dev;
	buf->size = size;
	buf->paddr = buf->ion->paddr;
	buf->dir = q->dma_dir;
	buf->cached = cached;
	refcount_set(&buf->refcount, 1);
	buf->handler.refcount = &buf->refcount;
	buf->handler.put = ovb_put;
	buf->handler.arg = buf;
	return buf;
}

static void ovb_put(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (!refcount_dec_and_test(&buf->refcount))
		return;
	if (buf->vaddr)
		ion_buf_end_cpu_access(buf->ion);
	cvi_ion_free_nofd(buf->ion);
	kfree(buf);
}

static struct dma_buf *ovb_get_dmabuf(struct vb2_buffer *vb, void *buf_priv,
				      unsigned long flags)
{
	struct ovb_buf *buf = buf_priv;
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct dma_buf *dbuf;

	info.ops = &ovb_dmabuf_ops;
	info.size = buf->size;
	info.flags = flags;
	info.priv = buf;
	dbuf = dma_buf_export(&info);
	if (IS_ERR(dbuf))
		return NULL;
	refcount_inc(&buf->refcount);
	return dbuf;
}

static int ovb_mmap(void *buf_priv, struct vm_area_struct *vma)
{
	struct ovb_buf *buf = buf_priv;
	int ret;

	ret = ovb_remap(buf, vma);
	if (ret)
		return ret;
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_private_data = &buf->handler;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_ops->open(vma);
	return 0;
}

static void ovb_prepare(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (buf->ion)
		ovb_clean(buf);
}

static void ovb_finish(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (buf->ion && buf->dir != DMA_TO_DEVICE)
		ovb_invalidate(buf);
}

static void *ovb_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (buf->ion)
		return ovb_kmap(buf);
	if (!buf->sgt)
		return NULL;
	if (!iosys_map_is_set(&buf->map) && dma_buf_vmap_unlocked(buf->db, &buf->map))
		return NULL;
	return buf->map.is_iomem ? NULL : buf->map.vaddr;
}

static void *ovb_cookie(struct vb2_buffer *vb, void *buf_priv)
{
	return &((struct ovb_buf *)buf_priv)->paddr;
}

static unsigned int ovb_num_users(void *buf_priv)
{
	return refcount_read(&((struct ovb_buf *)buf_priv)->refcount);
}

static void *ovb_attach_dmabuf(struct vb2_buffer *vb, struct device *dev,
			       struct dma_buf *dbuf, unsigned long size)
{
	struct dma_buf_attachment *att;
	struct ovb_buf *buf;

	if (dbuf->size < size)
		return ERR_PTR(-EFAULT);
	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	att = dma_buf_attach(dbuf, dev);
	if (IS_ERR(att)) {
		kfree(buf);
		return ERR_CAST(att);
	}
	buf->dev = dev;
	buf->db = dbuf;
	buf->attach = att;
	buf->size = size;
	buf->dir = vb->vb2_queue->dma_dir;
	return buf;
}

static void ovb_detach_dmabuf(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (iosys_map_is_set(&buf->map))
		dma_buf_vunmap_unlocked(buf->db, &buf->map);
	if (buf->sgt)
		dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, buf->dir);
	dma_buf_detach(buf->db, buf->attach);
	kfree(buf);
}

static int ovb_map_dmabuf(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;
	struct scatterlist *sg;
	struct sg_table *sgt;
	unsigned long len = 0;
	dma_addr_t next;
	unsigned int i;

	sgt = dma_buf_map_attachment_unlocked(buf->attach, buf->dir);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	/* The engines take one base address: the range must be contiguous. */
	next = sg_dma_address(sgt->sgl);
	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (sg_dma_address(sg) != next)
			break;
		next += sg_dma_len(sg);
		len += sg_dma_len(sg);
	}
	if (len < buf->size || (u64)sg_dma_address(sgt->sgl) + buf->size > SZ_4G) {
		dma_buf_unmap_attachment_unlocked(buf->attach, sgt, buf->dir);
		return -EFAULT;
	}
	buf->sgt = sgt;
	buf->paddr = sg_dma_address(sgt->sgl);
	return 0;
}

static void ovb_unmap_dmabuf(void *buf_priv)
{
	struct ovb_buf *buf = buf_priv;

	if (iosys_map_is_set(&buf->map)) {
		dma_buf_vunmap_unlocked(buf->db, &buf->map);
		iosys_map_clear(&buf->map);
	}
	dma_buf_unmap_attachment_unlocked(buf->attach, buf->sgt, buf->dir);
	buf->sgt = NULL;
	buf->paddr = 0;
}

static const struct vb2_mem_ops ovb_memops = {
	.alloc = ovb_alloc,
	.put = ovb_put,
	.get_dmabuf = ovb_get_dmabuf,
	.prepare = ovb_prepare,
	.finish = ovb_finish,
	.attach_dmabuf = ovb_attach_dmabuf,
	.detach_dmabuf = ovb_detach_dmabuf,
	.map_dmabuf = ovb_map_dmabuf,
	.unmap_dmabuf = ovb_unmap_dmabuf,
	.vaddr = ovb_vaddr,
	.cookie = ovb_cookie,
	.num_users = ovb_num_users,
	.mmap = ovb_mmap,
};

/* Bus address of a plane; valid while the buffer is queued to the driver. */
static inline phys_addr_t ovb_plane_paddr(struct vb2_buffer *vb, unsigned int plane)
{
	phys_addr_t *p = vb2_plane_cookie(vb, plane);

	return p ? *p : 0;
}

static inline void ovb_queue_init(struct vb2_queue *q, bool cached)
{
	q->mem_ops = &ovb_memops;
	q->dma_attrs = cached ? OVB_ATTR_CACHED : 0;
}

#endif
