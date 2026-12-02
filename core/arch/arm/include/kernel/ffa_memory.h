/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __KERNEL_FFA_MEMORY_H
#define __KERNEL_FFA_MEMORY_H

#include <mm/mobj.h>

#define FFA_MEMORY_MAX_PAGES	128U

/* Return an unmapped mobj for pages the caller pins until the last put. */
struct mobj *ffa_memory_from_pages(const paddr_t *pages, size_t count);

#endif /* __KERNEL_FFA_MEMORY_H */
