// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <ffa.h>
#include <kernel/delay.h>
#include <kernel/ffa_memory.h>
#include <kernel/thread_spmc.h>
#include <malloc.h>
#include <mm/core_mmu.h>
#include <mm/tee_mm.h>
#include <string.h>

#define FFA_MEMORY_NS		BIT32(6)
#define FFA_MEMORY_RO		1
#define FFA_MEMORY_NX		BIT32(2)

struct ffa_pages {
	struct mobj mobj;
	tee_mm_entry_t *mm;
	paddr_t pages[];
};

static void *pages_get_va(struct mobj *mobj, size_t offset, size_t size)
{
	struct ffa_pages *mem = container_of(mobj, struct ffa_pages, mobj);

	if (!mobj_check_offset_and_len(mobj, offset, size))
		return NULL;
	return (void *)(tee_mm_get_smem(mem->mm) + offset);
}

static TEE_Result pages_get_pa(struct mobj *mobj, size_t offset, size_t granule,
			       paddr_t *pa)
{
	struct ffa_pages *mem = container_of(mobj, struct ffa_pages, mobj);

	if (offset >= mobj->size || (granule && granule != SMALL_PAGE_SIZE))
		return TEE_ERROR_BAD_PARAMETERS;
	*pa = mem->pages[offset / SMALL_PAGE_SIZE];
	if (!granule)
		*pa += offset % SMALL_PAGE_SIZE;
	return TEE_SUCCESS;
}

static bool pages_match(struct mobj *mobj __unused, enum buf_is_attr attr)
{
	return attr == CORE_MEM_NON_SEC;
}

static TEE_Result pages_mem_type(struct mobj *mobj __unused, uint32_t *type)
{
	*type = TEE_MATTR_MEM_TYPE_CACHED;
	return TEE_SUCCESS;
}

static void pages_free(struct mobj *mobj)
{
	struct ffa_pages *mem = container_of(mobj, struct ffa_pages, mobj);

	core_mmu_unmap_pages(tee_mm_get_smem(mem->mm),
			     mobj->size / SMALL_PAGE_SIZE);
	tee_mm_free(mem->mm);
	free(mem);
}

static const struct mobj_ops pages_ops = {
	.get_va = pages_get_va,
	.get_pa = pages_get_pa,
	.matches = pages_match,
	.get_mem_type = pages_mem_type,
	.free = pages_free,
};

struct mobj *ffa_memory_map(const paddr_t *pages, size_t count)
{
	struct ffa_pages *mem = NULL;
	size_t n = 0;

	if (!IS_ENABLED(CFG_CORE_DYN_SHM) ||
	    !count || count > FFA_MEMORY_MAX_PAGES)
		return NULL;
	for (n = 0; n < count; n++) {
		if (!IS_ALIGNED(pages[n], SMALL_PAGE_SIZE) ||
		    !core_pbuf_is(CORE_MEM_NON_SEC, pages[n], SMALL_PAGE_SIZE))
			return NULL;
	}
	mem = calloc(1, sizeof(*mem) + count * sizeof(*pages));
	if (!mem)
		return NULL;
	mem->mobj = (struct mobj){
		.ops = &pages_ops,
		.size = count * SMALL_PAGE_SIZE,
		.phys_granule = SMALL_PAGE_SIZE,
	};
	refcount_set(&mem->mobj.refc, 1);
	memcpy(mem->pages, pages, count * sizeof(*pages));
	mem->mm = tee_mm_alloc(&core_virt_shm_pool, mem->mobj.size);
	if (!mem->mm)
		goto err;
	if (core_mmu_map_pages(tee_mm_get_smem(mem->mm), mem->pages, count,
			       MEM_AREA_NSEC_SHM)) {
		tee_mm_free(mem->mm);
		goto err;
	}
	return &mem->mobj;
err:
	free(mem);
	return NULL;
}

/* BUSY has no effects; retry the original call with a fixed local bound. */
static TEE_Result memory_call(struct thread_smc_args *args, const void *tx,
			      size_t tx_size, void *rx, size_t *rx_size)
{
	struct thread_smc_args original = *args;
	size_t capacity = rx_size ? *rx_size : 0;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	for (n = 0; n < 8; n++) {
		*args = original;
		if (rx_size)
			*rx_size = capacity;
		res = thread_spmc_memory_call(args, tx, tx_size, rx, rx_size);
		if (res || args->a0 != FFA_ERROR ||
		    (int32_t)args->a2 != FFA_BUSY)
			return res;
		udelay(50);
	}
	return TEE_ERROR_BUSY;
}

static TEE_Result memory_result(struct thread_smc_args *args)
{
	if (args->a0 == FFA_SUCCESS_32 || args->a0 == FFA_SUCCESS_64)
		return TEE_SUCCESS;
	if (args->a0 != FFA_ERROR)
		return TEE_ERROR_COMMUNICATION;
	if ((int32_t)args->a2 == FFA_BUSY)
		return TEE_ERROR_BUSY;
	if ((int32_t)args->a2 == FFA_DENIED)
		return TEE_ERROR_ACCESS_DENIED;
	if ((int32_t)args->a2 == FFA_NO_MEMORY)
		return TEE_ERROR_OUT_OF_MEMORY;
	return TEE_ERROR_BAD_PARAMETERS;
}

static void init_transaction(struct ffa_mem_transaction_1_1 *tx,
			     uint16_t sender, uint16_t receiver, uint64_t tag,
			     bool writable)
{
	struct ffa_mem_access_1_2 *access = (void *)(tx + 1);

	*tx = (struct ffa_mem_transaction_1_1){
		.sender_id = sender,
		.mem_reg_attr = FFA_NORMAL_MEM_REG_ATTR,
		.tag = tag,
		.mem_access_size = sizeof(*access),
		.mem_access_count = 1,
		.mem_access_offs = sizeof(*tx),
	};
	*access = (struct ffa_mem_access_1_2){
		.access_perm = {
			.endpoint_id = receiver,
			/* SHARE implies NX; leave instruction access zero. */
			.perm = writable ? FFA_MEM_ACC_RW : FFA_MEMORY_RO,
		},
	};
}

TEE_Result ffa_memory_share(struct mobj *mobj, uint16_t receiver, uint64_t tag,
			    bool writable, uint64_t *handle)
{
	void *buffer = NULL;
	struct ffa_mem_transaction_1_1 *tx = NULL;
	struct ffa_mem_access_1_2 *access = NULL;
	struct ffa_mem_region *region = NULL;
	struct thread_smc_args args = { .a0 = FFA_MEM_SHARE_32 };
	size_t count = mobj->size / SMALL_PAGE_SIZE;
	size_t size = 0;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	if (thread_spmc_get_ffa_version() < FFA_VERSION_1_2)
		return TEE_ERROR_NOT_SUPPORTED;
	if (!mobj_is_nonsec(mobj) || !count || count > FFA_MEMORY_MAX_PAGES ||
	    !IS_ALIGNED(mobj->size, SMALL_PAGE_SIZE))
		return TEE_ERROR_BAD_PARAMETERS;
	size = sizeof(*tx) + sizeof(*access) + sizeof(*region) +
	       count * sizeof(struct ffa_address_range);
	buffer = calloc(1, size);
	if (!buffer)
		return TEE_ERROR_OUT_OF_MEMORY;
	tx = buffer;
	access = (void *)(tx + 1);
	region = (void *)(access + 1);
	init_transaction(tx, thread_spmc_get_endpoint_id(), receiver, tag,
			 writable);
	access->region_offs = (uint8_t *)region - (uint8_t *)tx;
	region->total_page_count = count;
	region->address_range_count = count;
	for (n = 0; n < count; n++) {
		paddr_t pa = 0;

		res = mobj_get_pa(mobj, n * SMALL_PAGE_SIZE,
				  SMALL_PAGE_SIZE, &pa);
		if (res || !IS_ALIGNED(pa, SMALL_PAGE_SIZE) ||
		    !core_pbuf_is(CORE_MEM_NON_SEC, pa, SMALL_PAGE_SIZE)) {
			res = TEE_ERROR_BAD_PARAMETERS;
			goto out;
		}
		region->address_range_array[n].address = pa;
		region->address_range_array[n].page_count = 1;
	}
	args.a1 = size;
	args.a2 = args.a1;
	res = memory_call(&args, tx, args.a1, NULL, NULL);
	if (!res)
		res = memory_result(&args);
	if (!res)
		*handle = reg_pair_to_64(args.a3, args.a2);
out:
	free(buffer);
	return res;
}

TEE_Result ffa_memory_reclaim(uint64_t handle)
{
	struct thread_smc_args args = {
		.a0 = FFA_MEM_RECLAIM,
		.a1 = low32_from_64(handle),
		.a2 = high32_from_64(handle),
	};
	TEE_Result res = memory_call(&args, NULL, 0, NULL, NULL);

	if (!res)
		res = memory_result(&args);
	return res;
}

TEE_Result ffa_memory_relinquish(struct ffa_memory *mem)
{
	struct {
		uint64_t handle;
		uint32_t flags;
		uint32_t count;
		uint16_t endpoint;
	} tx = { .handle = mem->handle, .count = 1,
		 .endpoint = thread_spmc_get_endpoint_id() };
	struct thread_smc_args args = { .a0 = FFA_MEM_RELINQUISH };
	TEE_Result res = TEE_SUCCESS;

	mobj_put(mem->mobj);
	mem->mobj = NULL;
	if (!mem->retrieved)
		return TEE_SUCCESS;
	res = memory_call(&args, &tx, sizeof(tx), NULL, NULL);
	if (!res)
		res = memory_result(&args);
	if (!res)
		mem->retrieved = false;
	return res;
}

/* Validate each constituent before mapping the concatenated page list. */
static TEE_Result append_pages(const void *buffer, size_t size,
			       paddr_t *pages, size_t count, size_t *used)
{
	const struct ffa_address_range *range = buffer;
	size_t n = 0;

	if (size % sizeof(*range))
		return TEE_ERROR_BAD_FORMAT;
	for (n = 0; n < size / sizeof(*range); n++) {
		uint64_t address = range[n].address;
		size_t nr = range[n].page_count;
		size_t k = 0;

		if (!nr || nr > count - *used || range[n].reserved ||
		    !IS_ALIGNED(address, SMALL_PAGE_SIZE))
			return TEE_ERROR_BAD_FORMAT;
		for (k = 0; k < nr; k++) {
			paddr_t pa = address;

			if (pa != address ||
			    !core_pbuf_is(CORE_MEM_NON_SEC, pa,
					  SMALL_PAGE_SIZE) ||
			    ADD_OVERFLOW(address, SMALL_PAGE_SIZE, &address))
				return TEE_ERROR_SECURITY;
			pages[(*used)++] = pa;
		}
	}
	return TEE_SUCCESS;
}

TEE_Result ffa_memory_retrieve(struct ffa_memory *mem, uint16_t sender,
			       uint64_t handle, uint64_t tag, uint32_t count,
			       bool writable)
{
	void *buffer = NULL;
	struct ffa_mem_transaction_1_1 *tx = NULL;
	struct ffa_mem_access_1_2 *access = NULL;
	struct ffa_mem_region *region = NULL;
	struct thread_smc_args args = { .a0 = FFA_MEM_RETRIEVE_REQ_32 };
	paddr_t *pages = NULL;
	size_t size = SMALL_PAGE_SIZE;
	size_t total = 0;
	size_t received = 0;
	size_t used = 0;
	size_t offset = 0;
	TEE_Result res = TEE_SUCCESS;

	if (thread_spmc_get_ffa_version() < FFA_VERSION_1_2)
		return TEE_ERROR_NOT_SUPPORTED;
	if (!count || count > FFA_MEMORY_MAX_PAGES || mem->retrieved)
		return TEE_ERROR_BAD_PARAMETERS;
	buffer = calloc(1, size);
	pages = calloc(count, sizeof(*pages));
	if (!buffer || !pages) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	tx = buffer;
	access = (void *)(tx + 1);
	init_transaction(tx, sender, thread_spmc_get_endpoint_id(), tag,
			 writable);
	tx->global_handle = handle;
	tx->flags = FFA_MEMORY_REGION_TRANSACTION_TYPE_SHARE;
	args.a1 = sizeof(*tx) + sizeof(*access);
	args.a2 = args.a1;
	res = memory_call(&args, tx, args.a1, buffer, &size);
	/* A malformed response may still grant access; retain its handle. */
	if (args.a0 == FFA_MEM_RETRIEVE_RESP) {
		mem->handle = handle;
		mem->retrieved = true;
	}
	if (res)
		goto out;
	if (args.a0 != FFA_MEM_RETRIEVE_RESP) {
		res = TEE_ERROR_COMMUNICATION;
		if (args.a0 == FFA_ERROR)
			res = memory_result(&args);
		goto out;
	}
	total = args.a1;
	received = size;
	/* The SPMC checked the request's tag; the response tag is reserved. */
	if (size < sizeof(*tx) + sizeof(*access) || total < size ||
	    tx->sender_id != sender || tx->global_handle != handle ||
	    tx->tag || tx->mem_access_count != 1 ||
	    tx->mem_access_offs != sizeof(*tx) ||
	    tx->mem_access_size != sizeof(*access) ||
	    tx->mem_reg_attr != (FFA_NORMAL_MEM_REG_ATTR | FFA_MEMORY_NS) ||
	    (tx->flags & FFA_MEMORY_TRANSACTION_TYPE_MASK) !=
	    FFA_MEMORY_TRANSACTION_TYPE_SHARE ||
	    access->access_perm.endpoint_id != thread_spmc_get_endpoint_id() ||
	    access->access_perm.perm != (FFA_MEMORY_NX |
		(writable ? FFA_MEM_ACC_RW : FFA_MEMORY_RO))) {
		res = TEE_ERROR_SECURITY;
		goto out;
	}
	offset = access->region_offs;
	if (!IS_ALIGNED(offset, 16) || offset < sizeof(*tx) + sizeof(*access) ||
	    offset > size || sizeof(*region) > size - offset) {
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	region = (void *)((uint8_t *)buffer + offset);
	offset += sizeof(*region);
	if (region->total_page_count != count || region->reserved ||
	    !region->address_range_count ||
	    region->address_range_count > count ||
	    total != offset + region->address_range_count *
			      sizeof(struct ffa_address_range)) {
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	res = append_pages((uint8_t *)buffer + offset, size - offset, pages,
			   count, &used);
	while (!res && received < total) {
		args = (struct thread_smc_args){
			.a0 = FFA_MEM_FRAG_RX,
			.a1 = low32_from_64(handle),
			.a2 = high32_from_64(handle),
			.a3 = received,
		};
		size = SMALL_PAGE_SIZE;
		res = memory_call(&args, NULL, 0, buffer, &size);
		if (res)
			goto out;
		if (args.a0 == FFA_ERROR) {
			res = memory_result(&args);
			goto out;
		}
		if (args.a0 != FFA_MEM_FRAG_TX || !size ||
		    size > total - received ||
		    reg_pair_to_64(args.a2, args.a1) != handle) {
			res = TEE_ERROR_BAD_FORMAT;
			goto out;
		}
		res = append_pages(buffer, size, pages, count, &used);
		received += size;
	}
	if (res)
		goto out;
	if (used != count) {
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	mem->mobj = ffa_memory_map(pages, count);
	if (!mem->mobj)
		res = TEE_ERROR_OUT_OF_MEMORY;
out:
	free(pages);
	free(buffer);
	return res;
}
