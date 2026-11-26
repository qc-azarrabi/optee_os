// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <drivers/virtio_ffa.h>
#include <drivers/virtio_vsock.h>
#include <initcall.h>
#include <kernel/thread_spmc.h>
#include <util.h>

static_assert(CFG_VIRTIO_FFA_SERVER_ID <= UINT16_MAX);
#ifdef CFG_VIRTIO_FFA_VSOCK
static_assert(CFG_VIRTIO_FFA_VSOCK_PEER_ID <= UINT16_MAX);
static_assert(CFG_VIRTIO_FFA_VSOCK_PEER_ID != CFG_VIRTIO_FFA_SERVER_ID);
#endif

static const struct virtio_ffa_device_config devices[] = {
#ifdef CFG_VIRTIO_FFA_VSOCK
	{ CFG_VIRTIO_FFA_VSOCK_PEER_ID, VIRTIO_VSOCK_BE_NAME },
#endif
};

static TEE_Result init_virtio_ffa_backend(void)
{
	if (!ARRAY_SIZE(devices) ||
	    thread_spmc_get_endpoint_id() != CFG_VIRTIO_FFA_SERVER_ID)
		return TEE_SUCCESS;

	return virtio_ffa_be_init(devices, ARRAY_SIZE(devices));
}
driver_init_late(init_virtio_ffa_backend);
