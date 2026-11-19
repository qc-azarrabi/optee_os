/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __VIRTIO_VSOCK_PRIVATE_H
#define __VIRTIO_VSOCK_PRIVATE_H

#include <kernel/notif.h>
#ifdef CFG_CORE_FFA
#include <ffa.h>
#include <kernel/thread_private.h>
#endif

enum vsock_work {
	VSOCK_TX_ONLY,
	VSOCK_ALL_QUEUES,
};

static inline bool bottom_half_enabled(void)
{
	return IS_ENABLED(CFG_CORE_ASYNC_NOTIF) &&
	       !IS_ENABLED(CFG_NS_VIRTUALIZATION);
}

/* The start callback signals work queued before notifications were enabled. */
static inline void request_bottom_half(void)
{
	if (notif_async_is_started(0))
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
}

static inline bool can_run_bottom_half(enum notif_event ev)
{
	if (ev != NOTIF_EVENT_DO_BOTTOM_HALF)
		return false;
#ifdef CFG_CORE_FFA
	/* Use the yielding thread supplied by the normal-world scheduler. */
	if (FFA_DST(thread_get_tsd()->rpc_target_info))
		return false;
#endif
	return true;
}

#endif /* __VIRTIO_VSOCK_PRIVATE_H */
