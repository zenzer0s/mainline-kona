// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/dma-map-ops.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/xarray.h>

#include "qcomtee.h"

/**
 * define MAX_OUTBOUND_BUFFER_SIZE - Maximum size of outbound buffers.
 *
 * The size of outbound buffer depends on QTEE callback requests.
 */
#define MAX_OUTBOUND_BUFFER_SIZE SZ_4K

/**
 * define MAX_INBOUND_BUFFER_SIZE - Maximum size of the inbound buffer.
 *
 * The size of the inbound buffer depends on the user's requests,
 * specifically the number of IB and OB arguments. If an invocation
 * requires a size larger than %MAX_INBOUND_BUFFER_SIZE, the user should
 * consider using another form of shared memory with QTEE.
 */
#define MAX_INBOUND_BUFFER_SIZE SZ_4M

/**
 * qcomtee_msg_buffers_alloc() - Allocate inbound and outbound buffers.
 * @oic: context to use for the current invocation.
 * @u: array of arguments for the current invocation.
 *
 * It calculates the size of inbound and outbound buffers based on the
 * arguments in @u. It allocates the buffers from the teedev pool.
 *
 * Return: On success, returns 0. On error, returns < 0.
 */
int qcomtee_msg_buffers_alloc(struct qcomtee_object_invoke_ctx *oic,
			      struct qcomtee_arg *u)
{
	struct tee_context *ctx = oic->ctx;
	struct tee_shm *shm;
	size_t size;
	int i;

	/* Start offset in a message for buffer arguments. */
	size = qcomtee_msg_buffer_args(struct qcomtee_msg_object_invoke,
				       qcomtee_args_len(u));
	if (size > MAX_INBOUND_BUFFER_SIZE)
		return -EINVAL;

	/* Add size of IB arguments. */
	qcomtee_arg_for_each_input_buffer(i, u) {
		size = size_add(size, qcomtee_msg_offset_align(u[i].b.size));
		if (size > MAX_INBOUND_BUFFER_SIZE)
			return -EINVAL;
	}

	/* Add size of OB arguments. */
	qcomtee_arg_for_each_output_buffer(i, u) {
		size = size_add(size, qcomtee_msg_offset_align(u[i].b.size));
		if (size > MAX_INBOUND_BUFFER_SIZE)
			return -EINVAL;
	}

	shm = tee_shm_alloc_priv_buf(ctx, size);
	if (IS_ERR(shm))
		return PTR_ERR(shm);

	/* Allocate inbound buffer. */
	oic->in_shm = shm;
	shm = tee_shm_alloc_priv_buf(ctx, MAX_OUTBOUND_BUFFER_SIZE);
	if (IS_ERR(shm)) {
		tee_shm_free(oic->in_shm);

		return PTR_ERR(shm);
	}
	/* Allocate outbound buffer. */
	oic->out_shm = shm;

	oic->in_msg.addr = tee_shm_get_va(oic->in_shm, 0);
	oic->in_msg.size = tee_shm_get_size(oic->in_shm);
	oic->out_msg.addr = tee_shm_get_va(oic->out_shm, 0);
	oic->out_msg.size = tee_shm_get_size(oic->out_shm);
	/* QTEE assume unused buffers are zeroed. */
	memzero_explicit(oic->in_msg.addr, oic->in_msg.size);
	memzero_explicit(oic->out_msg.addr, oic->out_msg.size);

	return 0;
}

void qcomtee_msg_buffers_free(struct qcomtee_object_invoke_ctx *oic)
{
	tee_shm_free(oic->in_shm);
	tee_shm_free(oic->out_shm);
}

/* Dynamic shared memory pool based on tee_dyn_shm_alloc_helper(). */

static int qcomtee_shm_register(struct tee_context *ctx, struct tee_shm *shm,
				struct page **pages, size_t num_pages,
				unsigned long start)
{
	return qcom_tzmem_shm_bridge_create(shm->paddr, shm->size,
					    &shm->sec_world_id);
}

static int qcomtee_shm_unregister(struct tee_context *ctx, struct tee_shm *shm)
{
	qcom_tzmem_shm_bridge_delete(shm->sec_world_id);

	return 0;
}

/*
 * QTEE needs physically contiguous memory: trusted application images are larger
 * than the page allocator can hand out in one piece and multi-megabyte buffers
 * rarely survive fragmentation, so take those from CMA.
 */
#define QCOMTEE_CMA_MIN_PAGES	(SZ_2M / PAGE_SIZE)

/* Buffers taken from CMA, by page frame number */
static DEFINE_XARRAY(qcomtee_cma_shms);

static int qcomtee_shm_alloc_contig(struct tee_shm *shm, size_t nr_pages)
{
	struct page **pages;
	struct page *page;
	size_t i;
	int rc;

	page = dma_alloc_from_contiguous(NULL, nr_pages, 0, false);
	if (!page)
		return -ENOMEM;

	pages = kcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		rc = -ENOMEM;
		goto err_release;
	}
	for (i = 0; i < nr_pages; i++)
		pages[i] = page + i;

	shm->kaddr = page_address(page);
	shm->paddr = page_to_phys(page);
	shm->size = nr_pages * PAGE_SIZE;
	shm->pages = pages;
	shm->num_pages = nr_pages;
	memset(shm->kaddr, 0, shm->size);

	rc = qcomtee_shm_register(shm->ctx, shm, pages, nr_pages, (unsigned long)shm->kaddr);
	if (rc)
		goto err_free;

	rc = xa_err(xa_store(&qcomtee_cma_shms, page_to_pfn(page), xa_mk_value(1), GFP_KERNEL));
	if (rc) {
		qcomtee_shm_unregister(shm->ctx, shm);
		goto err_free;
	}

	return 0;

err_free:
	kfree(pages);
	shm->pages = NULL;
	shm->kaddr = NULL;
err_release:
	dma_release_from_contiguous(NULL, page, nr_pages);
	return rc;
}

/*
 * Legacy QSEECom TAs (e.g. Goodix FP) pass 32-bit embedded physical addresses
 * (is64 = 0) via IQSEEComCompat::sendRequest, which requires QTEE memory
 * objects to reside below 4 GiB. Allocate from ZONE_DMA32 first (falling back
 * to GFP_KERNEL only if ZONE_DMA32 is exhausted).
 */
static int qcomtee_shm_alloc_dma32(struct tee_shm *shm, size_t size)
{
	size_t nr_pages = DIV_ROUND_UP(size, PAGE_SIZE);
	struct page **pages;
	unsigned int i;
	int rc;

	if (!nr_pages)
		return -EINVAL;

	shm->kaddr = alloc_pages_exact(nr_pages * PAGE_SIZE,
				       GFP_KERNEL | __GFP_ZERO | GFP_DMA32);
	if (!shm->kaddr)
		shm->kaddr = alloc_pages_exact(nr_pages * PAGE_SIZE,
					       GFP_KERNEL | __GFP_ZERO);
	if (!shm->kaddr)
		return -ENOMEM;

	shm->paddr = virt_to_phys(shm->kaddr);
	shm->size = nr_pages * PAGE_SIZE;

	pages = kcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages) {
		rc = -ENOMEM;
		goto err_pages;
	}

	for (i = 0; i < nr_pages; i++)
		pages[i] = virt_to_page((u8 *)shm->kaddr + i * PAGE_SIZE);

	shm->pages = pages;
	shm->num_pages = nr_pages;

	rc = qcomtee_shm_register(shm->ctx, shm, pages, nr_pages,
				  (unsigned long)shm->kaddr);
	if (rc)
		goto err_kfree;

	return 0;

err_kfree:
	kfree(pages);
	shm->pages = NULL;
err_pages:
	free_pages_exact(shm->kaddr, shm->size);
	shm->kaddr = NULL;
	return rc;
}

/*
 * Cache recently freed kernel-private (TEE_SHM_PRIV) message buffers together
 * with their TrustZone SHM bridge handle. Deleting a 2 MiB SHM bridge costs
 * ~22-25 ms in TrustZone on SM8250, which otherwise dominates every QSEECom
 * command (e.g. ~120 ms wasted across 5 commands per fingerprint unlock).
 */
#define QCOMTEE_PRIV_CACHE_MAX		8
#define QCOMTEE_PRIV_CACHE_MAX_PAGES	(SZ_12M / PAGE_SIZE)

struct qcomtee_cached_shm {
	void *kaddr;
	phys_addr_t paddr;
	struct page **pages;
	size_t num_pages;
	u64 sec_world_id;
	bool is_cma;
};

struct qcomtee_shm_pool {
	struct tee_shm_pool pool;
	struct mutex cache_lock;
	struct qcomtee_cached_shm cache[QCOMTEE_PRIV_CACHE_MAX];
	unsigned int cache_count;
	size_t cache_pages;
};

static inline struct qcomtee_shm_pool *to_qcomtee_pool(struct tee_shm_pool *pool)
{
	return container_of(pool, struct qcomtee_shm_pool, pool);
}

static bool qcomtee_priv_cache_get(struct qcomtee_shm_pool *qpool,
				   struct tee_shm *shm, size_t nr_pages)
{
	int best = -1;
	unsigned int i;

	mutex_lock(&qpool->cache_lock);
	for (i = 0; i < qpool->cache_count; i++) {
		size_t np = qpool->cache[i].num_pages;

		if (np >= nr_pages && np <= nr_pages + 16) {
			if (best < 0 || np < qpool->cache[best].num_pages)
				best = i;
		}
	}

	if (best >= 0) {
		struct qcomtee_cached_shm entry = qpool->cache[best];

		qpool->cache[best] = qpool->cache[--qpool->cache_count];
		qpool->cache_pages -= entry.num_pages;
		mutex_unlock(&qpool->cache_lock);

		shm->kaddr = entry.kaddr;
		shm->paddr = entry.paddr;
		shm->size = entry.num_pages * PAGE_SIZE;
		shm->pages = entry.pages;
		shm->num_pages = entry.num_pages;
		shm->sec_world_id = entry.sec_world_id;
		return true;
	}

	mutex_unlock(&qpool->cache_lock);
	return false;
}

static bool qcomtee_priv_cache_put(struct qcomtee_shm_pool *qpool,
				   struct tee_shm *shm, bool is_cma)
{
	mutex_lock(&qpool->cache_lock);
	if (qpool->cache_count < QCOMTEE_PRIV_CACHE_MAX &&
	    qpool->cache_pages + shm->num_pages <= QCOMTEE_PRIV_CACHE_MAX_PAGES) {
		struct qcomtee_cached_shm *entry =
			&qpool->cache[qpool->cache_count++];

		entry->kaddr = shm->kaddr;
		entry->paddr = shm->paddr;
		entry->pages = shm->pages;
		entry->num_pages = shm->num_pages;
		entry->sec_world_id = shm->sec_world_id;
		entry->is_cma = is_cma;
		qpool->cache_pages += shm->num_pages;
		mutex_unlock(&qpool->cache_lock);

		shm->kaddr = NULL;
		shm->pages = NULL;
		return true;
	}
	mutex_unlock(&qpool->cache_lock);
	return false;
}

static int pool_op_alloc(struct tee_shm_pool *pool, struct tee_shm *shm,
			 size_t size, size_t align)
{
	struct qcomtee_shm_pool *qpool = to_qcomtee_pool(pool);
	size_t nr_pages = DIV_ROUND_UP(size, PAGE_SIZE);

	if ((shm->flags & TEE_SHM_PRIV) &&
	    qcomtee_priv_cache_get(qpool, shm, nr_pages))
		return 0;

	if (nr_pages >= QCOMTEE_CMA_MIN_PAGES) {
		int rc = qcomtee_shm_alloc_contig(shm, nr_pages);

		if (rc != -ENOMEM || nr_pages > MAX_ORDER_NR_PAGES)
			return rc;
	}

	return qcomtee_shm_alloc_dma32(shm, size);
}

static void pool_op_free(struct tee_shm_pool *pool, struct tee_shm *shm)
{
	struct qcomtee_shm_pool *qpool = to_qcomtee_pool(pool);
	bool is_cma = false;

	if (shm->kaddr)
		is_cma = xa_load(&qcomtee_cma_shms,
				 page_to_pfn(virt_to_page(shm->kaddr))) != NULL;

	if ((shm->flags & TEE_SHM_PRIV) && shm->kaddr && shm->pages &&
	    shm->num_pages && qcomtee_priv_cache_put(qpool, shm, is_cma))
		return;

	if (is_cma) {
		xa_erase(&qcomtee_cma_shms, page_to_pfn(virt_to_page(shm->kaddr)));
		qcomtee_shm_unregister(shm->ctx, shm);
		dma_release_from_contiguous(NULL, virt_to_page(shm->kaddr), shm->num_pages);
		kfree(shm->pages);
		shm->pages = NULL;
		shm->kaddr = NULL;
		return;
	}

	tee_dyn_shm_free_helper(shm, qcomtee_shm_unregister);
}

static void pool_op_destroy_pool(struct tee_shm_pool *pool)
{
	struct qcomtee_shm_pool *qpool = to_qcomtee_pool(pool);
	unsigned int i;

	mutex_lock(&qpool->cache_lock);
	for (i = 0; i < qpool->cache_count; i++) {
		struct qcomtee_cached_shm *entry = &qpool->cache[i];

		qcom_tzmem_shm_bridge_delete(entry->sec_world_id);
		if (entry->is_cma) {
			xa_erase(&qcomtee_cma_shms,
				 page_to_pfn(virt_to_page(entry->kaddr)));
			dma_release_from_contiguous(NULL,
						    virt_to_page(entry->kaddr),
						    entry->num_pages);
		} else {
			free_pages_exact(entry->kaddr,
					 entry->num_pages * PAGE_SIZE);
		}
		kfree(entry->pages);
	}
	qpool->cache_count = 0;
	qpool->cache_pages = 0;
	mutex_unlock(&qpool->cache_lock);
	mutex_destroy(&qpool->cache_lock);
	kfree(qpool);
}

static const struct tee_shm_pool_ops pool_ops = {
	.alloc = pool_op_alloc,
	.free = pool_op_free,
	.destroy_pool = pool_op_destroy_pool,
};

struct tee_shm_pool *qcomtee_shm_pool_alloc(void)
{
	struct qcomtee_shm_pool *qpool;

	qpool = kzalloc(sizeof(*qpool), GFP_KERNEL);
	if (!qpool)
		return ERR_PTR(-ENOMEM);

	mutex_init(&qpool->cache_lock);
	qpool->pool.ops = &pool_ops;

	return &qpool->pool;
}
