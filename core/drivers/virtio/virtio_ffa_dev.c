// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_ffa.h>
#include <malloc.h>
#include <string.h>
#include <util.h>

#include "virtio_ffa_private.h"

struct virtio_ffa_buffer {
	struct virtio_mem_region allocation;
	void *buffer;
	bool writable;
};

static struct virtio_ffa *to_ffa(struct virtio_msg_dev *dev)
{
	return container_of(dev->bus, struct virtio_ffa, bus);
}

static TEE_Result exchange(struct virtio_msg_bus *bus, void *request,
			   size_t request_size, void *response,
			   size_t *response_size)
{
	struct virtio_ffa *ffa = container_of(bus, struct virtio_ffa, bus);

	return virtio_ffa_request(ffa, request, request_size, response,
				  response_size);
}

static TEE_Result send_event(struct virtio_msg_dev *msg, const void *event,
			     size_t size)
{
	struct virtio_ffa *ffa = to_ffa(msg);
	size_t response_size = 0;

	/* The driver kicks from a yielding context after publishing buffers. */
	return virtio_ffa_request(ffa, event, size, NULL, &response_size);
}

static TEE_Result alloc_mem_region(struct virtio_msg_dev *dev, size_t size,
				   size_t align,
				   struct virtio_mem_region *region)
{
	struct virtio_ffa *ffa = to_ffa(dev);
	struct virtio_ffa_area *area = ffa->device_area;
	TEE_Result res = TEE_SUCCESS;

	if (!IS_POWER_OF_TWO(align))
		return TEE_ERROR_BAD_PARAMETERS;
	if (!area || area->ffa != ffa)
		return TEE_ERROR_BAD_STATE;
	res = virtio_ffa_area_alloc(area, size, region);
	if (res)
		return res;
	if (!region->va || !IS_ALIGNED((uintptr_t)region->va, align) ||
	    !IS_ALIGNED(region->address, align)) {
		virtio_ffa_area_free(area, region);
		return TEE_ERROR_BAD_PARAMETERS;
	}

	return TEE_SUCCESS;
}

static void free_mem_region(struct virtio_msg_dev *dev,
			    struct virtio_mem_region *region)
{
	virtio_ffa_area_free(to_ffa(dev)->device_area, region);
}

static TEE_Result map(struct virtio_msg_dev *msg, void *buffer, size_t size,
		      enum virtio_memory_access access,
		      struct virtio_mem_region *region)
{
	struct virtio_ffa_area *area = to_ffa(msg)->device_area;
	struct virtio_ffa_buffer *mem = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!area || area->ffa != to_ffa(msg) || !area->accepted)
		return TEE_ERROR_BAD_STATE;
	mem = calloc(1, sizeof(*mem));
	if (!mem)
		return TEE_ERROR_OUT_OF_MEMORY;
	res = virtio_ffa_area_alloc(area, size,
				    &mem->allocation);
	if (res) {
		free(mem);
		return res;
	}
	mem->buffer = buffer;
	mem->writable = access == VIRTIO_MEMORY_WRITE;
	if (mem->writable)
		memset(mem->allocation.va, 0, size);
	else
		memcpy(mem->allocation.va, buffer, size);
	*region = mem->allocation;
	region->cookie = mem;
	return TEE_SUCCESS;
}

static void release(struct virtio_msg_dev *msg,
		    struct virtio_mem_region *region)
{
	struct virtio_ffa_buffer *mem = region->cookie;

	if (mem->writable)
		memcpy(mem->buffer, mem->allocation.va, mem->allocation.size);
	virtio_ffa_area_free(to_ffa(msg)->device_area, &mem->allocation);
	free(mem);
}

const struct virtio_msg_ops virtio_ffa_msg_ops = {
	.exchange = exchange,
	.send_event = send_event,
	.alloc_mem_region = alloc_mem_region,
	.free_mem_region = free_mem_region,
	.map = map,
	.release = release,
};

TEE_Result virtio_ffa_deinit_devices(struct virtio_ffa *ffa)
{
	TEE_Result res = TEE_SUCCESS;

	if (ffa->starting_dev) {
		res = virtio_msg_dev_deinit(ffa->starting_dev);
		if (res)
			return res;
		ffa->starting_dev = NULL;
	}
	res = virtio_msg_bus_deinit(&ffa->bus);
	if (res)
		return res;
	free(ffa->devices);
	ffa->devices = NULL;
	ffa->device_area = NULL;
	return TEE_SUCCESS;
}

TEE_Result virtio_ffa_probe_devices(struct virtio_ffa *ffa,
				    struct virtio_ffa_area *area,
				    uint16_t queue_size)
{
	uint16_t *dev_nums = NULL;
	size_t count = 0;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	if (ffa->starting_dev || !TAILQ_EMPTY(&ffa->bus.devices) ||
	    area->ffa != ffa || !area->accepted || !queue_size)
		return TEE_ERROR_BAD_STATE;
	res = virtio_ffa_get_devices(ffa, NULL, &count);
	if (res != TEE_ERROR_SHORT_BUFFER)
		return res;
	dev_nums = calloc(count, sizeof(*dev_nums));
	if (!dev_nums)
		return TEE_ERROR_OUT_OF_MEMORY;
	res = virtio_ffa_get_devices(ffa, dev_nums, &count);
	if (res || !count)
		goto out;
	/* Earlier devices may have been removed individually. */
	free(ffa->devices);
	ffa->devices = calloc(count, sizeof(*ffa->devices));
	if (!ffa->devices) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	ffa->device_area = area;
	for (n = 0; n < count; n++) {
		struct virtio_msg_dev *dev = &ffa->devices[n];

		res = virtio_msg_dev_init(dev, &ffa->bus, dev_nums[n],
					  queue_size);
		if (res)
			break;
		ffa->starting_dev = dev;
		res = virtio_msg_dev_start(dev);
		/* A clean device-local miss leaves other devices usable. */
		if (res == TEE_ERROR_ITEM_NOT_FOUND && !dev->vdev.driver) {
			DMSG("FF-A peer %#x device %u unavailable",
			     ffa->endpoint, dev_nums[n]);
			res = virtio_msg_dev_deinit(dev);
		}
		if (res)
			break;
		ffa->starting_dev = NULL;
	}
	if (res)
		virtio_ffa_deinit_devices(ffa);
out:
	free(dev_nums);
	return res;
}
