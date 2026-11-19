/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __KERNEL_FFA_MEMORY_H
#define __KERNEL_FFA_MEMORY_H

/* Explicit peer memory transactions, independent of Linux RPC sessions. */

#include <mm/mobj.h>

#define FFA_MEMORY_MAX_PAGES	128U

struct ffa_memory {
	struct mobj *mobj;
	uint64_t handle;
	/* Retained if validation or mapping fails after retrieval. */
	bool retrieved;
};

/* Map a pinned non-secure page list; putting the mobj only unmaps it. */
struct mobj *ffa_memory_map(const paddr_t *pages, size_t count);
/* The owner retains @mobj and its backing pages until reclaim succeeds. */
TEE_Result ffa_memory_share(struct mobj *mobj, uint16_t receiver, uint64_t tag,
			    bool writable, uint64_t *handle);
/* On error, @mem may still need ffa_memory_relinquish(). */
TEE_Result ffa_memory_retrieve(struct ffa_memory *mem, uint16_t sender,
			       uint64_t handle, uint64_t tag, uint32_t pages,
			       bool writable);
/* Release local mappings first; retain transaction state on failure. */
TEE_Result ffa_memory_relinquish(struct ffa_memory *mem);
TEE_Result ffa_memory_reclaim(uint64_t handle);

#endif /* __KERNEL_FFA_MEMORY_H */
