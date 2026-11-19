// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <kernel/spinlock.h>
#include <malloc.h>

#include "virtio_ffa_private.h"

static struct virtio_ffa_be_peer *to_peer(struct virtio_msg_be_dev *dev)
{
	return container_of(dev->bus, struct virtio_ffa_be_peer, bus);
}

static TEE_Result pin(struct virtio_msg_be_dev *msg, uint64_t address,
		      size_t size, size_t alignment,
		      enum virtio_memory_access access,
		      struct virtio_mem_region *region)
{
	struct virtio_ffa_be_peer *peer = to_peer(msg);

	return virtio_ffa_be_map(peer, address, size, alignment,
				 access, region);
}

static void release(struct virtio_msg_be_dev *msg,
		    struct virtio_mem_region *region)
{
	virtio_ffa_be_unmap(to_peer(msg), region);
}

static TEE_Result send_event(struct virtio_msg_be_dev *msg, const void *event,
			     size_t size)
{
	struct virtio_ffa_be_peer *peer = to_peer(msg);
	uint32_t exceptions = cpu_spin_lock_xsave(&peer->be->lock);
	TEE_Result res = virtio_ffa_be_queue_event(peer, event, size);

	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

	return res;
}

TEE_Result virtio_ffa_bus_be_init(struct virtio_ffa_be_peer *peer)
{
	const struct virtio_msg_bus_config config = {
		.revision = VIRTIO_MSG_REVISION,
		.max_size = VIRTIO_FFA_MAX_SIZE,
	};
	static const struct virtio_msg_be_ops ops = {
		.pin = pin,
		.release = release,
		.send_event = send_event,
	};
	struct virtio_ffa_be *be = peer->be;
	TEE_Result res = TEE_SUCCESS;
	size_t n = 0;
	size_t id = 0;

	res = virtio_msg_bus_be_init(&peer->bus, &config, &ops, true);
	if (res)
		return res;
	peer->devices = calloc(peer->device_count, sizeof(*peer->devices));
	if (!peer->devices) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto err;
	}
	for (n = 0; n < be->config_count; n++) {
		if (be->config[n].peer_id != peer->source)
			continue;
		res = virtio_msg_be_dev_init(&peer->devices[id], &peer->bus,
					     id, be->config[n].type_name);
		if (res)
			goto err;
		id++;
	}
	return TEE_SUCCESS;
err:
	virtio_ffa_bus_be_deinit(peer);
	return res;
}

void virtio_ffa_bus_be_deinit(struct virtio_ffa_be_peer *peer)
{
	virtio_msg_bus_be_deinit(&peer->bus);
	free(peer->devices);
	peer->devices = NULL;
}
