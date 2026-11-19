// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <drivers/virtio_ffa.h>
#include <initcall.h>
#include <kernel/thread_spmc.h>
#include <util.h>

static_assert(CFG_VIRTIO_FFA_SERVER_ID <= UINT16_MAX);

static const struct virtio_ffa_device_config devices[] = {
};

static TEE_Result init_virtio_ffa_backend(void)
{
	if (!ARRAY_SIZE(devices) ||
	    thread_spmc_get_endpoint_id() != CFG_VIRTIO_FFA_SERVER_ID)
		return TEE_SUCCESS;

	return virtio_ffa_be_init(devices, ARRAY_SIZE(devices));
}
driver_init_late(init_virtio_ffa_backend);
