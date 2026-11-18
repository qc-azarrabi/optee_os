// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio.h>
#include <drivers/virtio_ring.h>
#include <io.h>
#include <kernel/tee_misc.h>
#include <malloc.h>
#include <string.h>
#include <util.h>

#include "virtio_private.h"

#define VIRTQUEUE_DESC_NONE		UINT16_MAX

static struct virtqueue *allocate_queue(uint16_t size)
{
	struct virtqueue *vq = NULL;
	struct virtqueue_split_ring *split_ring = NULL;
	uint16_t n = 0;

	vq = calloc(1, sizeof(*vq));
	if (!vq)
		return NULL;

	split_ring = &vq->split_ring;
	split_ring->desc_state = calloc(size, sizeof(*split_ring->desc_state));
	if (!split_ring->desc_state) {
		free(vq);
		return NULL;
	}

	vq->size = size;
	/* Link all descriptors into the initial free list. */
	split_ring->num_free = size;
	for (n = 0; n < size; n++)
		split_ring->desc_state[n].next = n + 1;
	split_ring->desc_state[size - 1].next = VIRTQUEUE_DESC_NONE;

	return vq;
}

static TEE_Result alloc_split_regions(struct virtio_device *vdev, uint16_t size,
				      struct vring_split_regions *regions)
{
	const struct virtio_mem_ops *ops = vdev->mem_ops;
	size_t desc_size = 0;
	size_t avail_size = 0;
	size_t used_size = 0;
	TEE_Result res = TEE_SUCCESS;

	res = vring_split_sizes(size, &desc_size, &avail_size, &used_size);
	if (res)
		return res;

	res = ops->alloc(vdev, desc_size, VRING_DESC_ALIGN_SIZE,
			 &regions->desc);
	if (res)
		return res;
	res = ops->alloc(vdev, avail_size, VRING_AVAIL_ALIGN_SIZE,
			 &regions->avail);
	if (res)
		goto free_desc;
	res = ops->alloc(vdev, used_size, VRING_USED_ALIGN_SIZE,
			 &regions->used);
	if (res)
		goto free_avail;

	memset(regions->desc.va, 0, desc_size);
	memset(regions->avail.va, 0, avail_size);
	memset(regions->used.va, 0, used_size);
	virtio_mb();

	return TEE_SUCCESS;

free_avail:
	ops->free(vdev, &regions->avail);
free_desc:
	ops->free(vdev, &regions->desc);

	return res;
}

static void free_split_regions(struct virtio_device *vdev,
			       struct vring_split_regions *regions)
{
	const struct virtio_mem_ops *ops = vdev->mem_ops;

	ops->free(vdev, &regions->used);
	ops->free(vdev, &regions->avail);
	ops->free(vdev, &regions->desc);
}

TEE_Result
virtqueue_create(struct virtio_device *vdev, uint16_t qid, uint16_t size,
		 TEE_Result (*kick)(struct virtqueue *vq),
		 void (*callback)(struct virtqueue *vq),
		 struct virtqueue **vqp)
{
	struct vring_split_regions regions = { };
	struct virtqueue *vq = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!kick)
		return TEE_ERROR_BAD_PARAMETERS;

	res = alloc_split_regions(vdev, size, &regions);
	if (res)
		return res;

	vq = allocate_queue(size);
	if (!vq) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto free_regions;
	}

	vq->qid = qid;
	vq->kick = kick;
	vq->callback = callback;
	vq->split_ring.regions = regions;

	res = virtio_queue_attach(vdev, vq);
	if (res)
		goto free_queue;

	*vqp = vq;

	return TEE_SUCCESS;

free_queue:
	free(vq->split_ring.desc_state);
	free(vq);
free_regions:
	free_split_regions(vdev, &regions);

	return res;
}

void virtqueue_get_config(const struct virtqueue *vq,
			  struct virtio_queue_config *config)
{
	const struct vring_split_regions *regions = &vq->split_ring.regions;

	config->size = vq->size;
	config->desc = regions->desc.address;
	config->avail = regions->avail.address;
	config->used = regions->used.address;
}

void virtqueue_destroy(struct virtqueue *vq)
{
	virtio_queue_detach(vq);
	free_split_regions(vq->vdev, &vq->split_ring.regions);
	free(vq->split_ring.desc_state);
	free(vq);
}

struct virtio_device *virtqueue_get_device(struct virtqueue *vq)
{
	return vq->vdev;
}

uint16_t virtqueue_get_qid(struct virtqueue *vq)
{
	return vq->qid;
}

/* @out_count outgoing buffers come first, then @in_count incoming buffers. */
TEE_Result
virtqueue_add_sgs(struct virtqueue *vq, const struct virtio_sg *segments,
		  size_t out_count, size_t in_count, void *token)
{
	struct virtqueue_split_ring *split_ring = NULL;
	struct vring_desc *desc = NULL;
	struct vring_avail *avail = NULL;
	uint16_t slot = 0;
	uint64_t writable = 0;
	uint16_t head = 0;
	uint16_t id = 0;
	uint16_t last = 0;
	uint16_t next = 0;
	size_t count = out_count + in_count;
	size_t n = 0;

	if (!segments || !token)
		return TEE_ERROR_BAD_PARAMETERS;

	if (vq->broken)
		return TEE_ERROR_BAD_STATE;

	if (!count || count > vq->size)
		return TEE_ERROR_BAD_PARAMETERS;

	split_ring = &vq->split_ring;
	if (count > split_ring->num_free)
		return TEE_ERROR_BUSY;

	for (n = 0; n < count; n++) {
		const struct virtio_mem_region *region = segments[n].region;

		if (!region || !region->va || segments[n].size > region->size)
			return TEE_ERROR_BAD_PARAMETERS;
		if (n >= out_count)
			writable += segments[n].size;
	}

	desc = vring_split_get_desc(&split_ring->regions);
	avail = vring_split_get_avail(&split_ring->regions);
	head = split_ring->free_head;
	/* Build the chain using the buffers' transport addresses. */
	for (n = 0, id = head; n < count; n++, id = next) {
		uint64_t address = segments[n].region->address;
		uint16_t flags = 0;

		next = split_ring->desc_state[id].next;
		desc[id].addr = TEE_U64_TO_LITTLE_ENDIAN(address);
		desc[id].len = TEE_U32_TO_LITTLE_ENDIAN(segments[n].size);
		if (n >= out_count)
			flags |= VRING_DESC_F_WRITE;
		/* All but the last descriptor link to the next. */
		if (n + 1 < count)
			flags |= VRING_DESC_F_NEXT;
		desc[id].flags = TEE_U16_TO_LITTLE_ENDIAN(flags);
		desc[id].next = TEE_U16_TO_LITTLE_ENDIAN(next);

		last = id;
	}

	/* End the request chain and advance the free list past it. */
	split_ring->desc_state[last].next = VIRTQUEUE_DESC_NONE;
	split_ring->free_head = id;
	split_ring->num_free -= count;

	vq->inflight++;
	split_ring->desc_state[head].token = token;
	split_ring->desc_state[head].writable = writable;
	slot = split_ring->last_avail_idx & (vq->size - 1);
	avail->ring[slot] = TEE_U16_TO_LITTLE_ENDIAN(head);
	/* Publish descriptors, payload and head before the available index. */
	virtio_mb();
	split_ring->last_avail_idx++;
	WRITE_ONCE(avail->idx,
		   TEE_U16_TO_LITTLE_ENDIAN(split_ring->last_avail_idx));

	return TEE_SUCCESS;
}

TEE_Result virtqueue_kick(struct virtqueue *vq)
{
	struct vring_used *used = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (vq->broken)
		return TEE_ERROR_BAD_STATE;

	used = vring_split_get_used(&vq->split_ring.regions);
	/* Order index publication before inspecting device suppression. */
	virtio_mb();
	if (TEE_U16_FROM_LITTLE_ENDIAN(READ_ONCE(used->flags)) &
	    VRING_USED_F_NO_NOTIFY)
		return TEE_SUCCESS;

	res = vq->kick(vq);
	if (res)
		vq->broken = true;

	return res;
}

static void release_descriptor_chain(struct virtqueue *vq, uint16_t head)
{
	struct virtqueue_split_ring *split_ring = &vq->split_ring;
	uint16_t id = 0;
	uint16_t last = 0;

	for (id = head; id != VIRTQUEUE_DESC_NONE;
	     id = split_ring->desc_state[id].next) {
		split_ring->num_free++;
		last = id;
	}

	split_ring->desc_state[last].next = split_ring->free_head;
	split_ring->free_head = head;
	split_ring->desc_state[head].token = NULL;

	vq->inflight--;
}

/* On success, return one completion from @vq in @token and @written. */
TEE_Result virtqueue_get_used(struct virtqueue *vq, void **token,
			      uint32_t *written)
{
	struct virtqueue_split_ring *split_ring = NULL;
	struct virtqueue_split_desc_state *state = NULL;
	struct vring_used *used = NULL;
	struct vring_used_elem *elem = NULL;
	uint16_t count = 0;
	uint32_t id = 0;
	uint32_t len = 0;

	if (vq->broken)
		return TEE_ERROR_BAD_STATE;

	split_ring = &vq->split_ring;
	used = vring_split_get_used(&vq->split_ring.regions);
	/* Count unconsumed completions with 16-bit index wraparound. */
	count = TEE_U16_FROM_LITTLE_ENDIAN(READ_ONCE(used->idx)) -
		  split_ring->last_used_idx;
	if (!count)
		return TEE_ERROR_ITEM_NOT_FOUND;

	if (count > vq->inflight)
		goto invalid_completion;

	/* Device publishes payload and used entries before its index. */
	virtio_mb();
	elem = &used->ring[split_ring->last_used_idx & (vq->size - 1)];
	id = TEE_U32_FROM_LITTLE_ENDIAN(READ_ONCE(elem->id));
	len = TEE_U32_FROM_LITTLE_ENDIAN(READ_ONCE(elem->len));
	if (id >= vq->size)
		goto invalid_completion;

	state = &split_ring->desc_state[id];
	if (!state->token || len > state->writable)
		goto invalid_completion;

	*token = state->token;
	*written = len;
	release_descriptor_chain(vq, id);
	split_ring->last_used_idx++;

	return TEE_SUCCESS;

invalid_completion:
	vq->broken = true;

	return TEE_ERROR_SECURITY;
}

TEE_Result
virtqueue_set_notifications(struct virtqueue *vq, bool enable, bool *pending)
{
	struct virtqueue_split_ring *split_ring = NULL;
	struct vring_avail *avail = NULL;
	struct vring_used *used = NULL;
	uint16_t flags = enable ? 0 : VRING_AVAIL_F_NO_INTERRUPT;

	*pending = false;

	if (vq->broken)
		return TEE_ERROR_BAD_STATE;

	split_ring = &vq->split_ring;
	avail = vring_split_get_avail(&vq->split_ring.regions);
	used = vring_split_get_used(&vq->split_ring.regions);
	WRITE_ONCE(avail->flags, TEE_U16_TO_LITTLE_ENDIAN(flags));
	virtio_mb();

	*pending = TEE_U16_FROM_LITTLE_ENDIAN(READ_ONCE(used->idx)) !=
		   split_ring->last_used_idx;

	return TEE_SUCCESS;
}

TEE_Result virtqueue_cancel(struct virtqueue *vq, void **token)
{
	struct virtqueue_split_ring *split_ring = NULL;
	uint16_t id = 0;

	*token = NULL;

	if (!vq->stopped)
		return TEE_ERROR_BAD_STATE;

	split_ring = &vq->split_ring;
	while (split_ring->cancel_id < vq->size) {
		id = split_ring->cancel_id++;
		if (split_ring->desc_state[id].token) {
			*token = split_ring->desc_state[id].token;
			release_descriptor_chain(vq, id);

			return TEE_SUCCESS;
		}
	}

	return TEE_ERROR_ITEM_NOT_FOUND;
}
