/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __KERNEL_FFA_MEMORY_H
#define __KERNEL_FFA_MEMORY_H

#include <mm/mobj.h>

#define FFA_MEMORY_MAX_PAGES	128U

/* Zero-initialize before retrieval and serialize access to this handle. */
struct ffa_memory {
	struct mobj *mobj;
	uint64_t handle;
	bool retrieved;
};

/* Return an unmapped mobj for pages the caller pins until the last put. */
struct mobj *ffa_memory_from_pages(const paddr_t *pages, size_t count);

/* Retain the backing pages and @mobj until reclaim succeeds. */
TEE_Result ffa_memory_share(struct mobj *mobj, uint16_t receiver, uint64_t tag,
			    bool writable, uint64_t *handle);
TEE_Result ffa_memory_reclaim(uint64_t handle);

/* Return an unmapped mobj in @mem. Relinquish a granted handle on error. */
TEE_Result ffa_memory_retrieve(struct ffa_memory *mem, uint16_t sender,
			       uint64_t handle, uint64_t tag, uint32_t pages,
			       bool writable);
/* Exclude new users first. Extra object refs or active mappings return BUSY. */
TEE_Result ffa_memory_relinquish(struct ffa_memory *mem);

#endif /* __KERNEL_FFA_MEMORY_H */
