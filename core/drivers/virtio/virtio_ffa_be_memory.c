// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <kernel/spinlock.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

/* Caller holds the endpoint spinlock. */
static struct virtio_ffa_be_area *find_area(struct virtio_ffa_be_peer *peer,
					    uint16_t id)
{
	size_t n = 0;

	for (n = 0; n < VIRTIO_FFA_MAX_AREAS; n++)
		if (peer->areas[n].state != FFA_AREA_FREE &&
		    peer->areas[n].id == id)
			return &peer->areas[n];
	return NULL;
}

uint16_t
virtio_ffa_be_share(struct virtio_ffa_be *be, struct virtio_ffa_be_peer *peer,
		    const struct virtio_ffa_msg_area_share_req *req)
{
	uint16_t id = TEE_U16_FROM_LITTLE_ENDIAN(req->id);
	uint64_t handle = TEE_U64_FROM_LITTLE_ENDIAN(req->handle);
	uint32_t pages = TEE_U32_FROM_LITTLE_ENDIAN(req->pages);
	uint32_t attributes = TEE_U32_FROM_LITTLE_ENDIAN(req->attributes);
	struct virtio_ffa_be_area *area = NULL;
	uint32_t exceptions = 0;
	size_t n = 0;
	uint16_t result = FFA_BUS_RESULT_ERROR;

	if (!pages || pages > FFA_MEMORY_MAX_PAGES ||
	    !virtio_ffa_valid_attributes(attributes))
		return FFA_BUS_RESULT_ERROR;
	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (find_area(peer, id))
		goto out;
	for (n = 0; n < VIRTIO_FFA_MAX_AREAS; n++) {
		if (peer->areas[n].state != FFA_AREA_FREE &&
		    peer->areas[n].handle == handle)
			goto out;
		if (peer->areas[n].state == FFA_AREA_FREE)
			area = &peer->areas[n];
	}
	if (!area)
		goto out;
	*area = (struct virtio_ffa_be_area){
		.state = FFA_AREA_SHARED,
		.id = id,
		.handle = handle,
		.tag = TEE_U64_FROM_LITTLE_ENDIAN(req->tag),
		.pages = pages,
		.attributes = attributes,
	};
	result = FFA_BUS_RESULT_SUCCESS;
out:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	return result;
}

/* Caller holds the endpoint spinlock. */
static TEE_Result queue_area_release(struct virtio_ffa_be_peer *peer,
				     uint16_t id)
{
	struct virtio_ffa_msg_area_id *payload = NULL;
	uint8_t data[VIRTIO_MSG_SIZE(sizeof(*payload))];

	payload = virtio_msg_init_bus(data, sizeof(data),
				      FFA_BUS_EVENT_AREA_RELEASE, 0,
				      sizeof(*payload));
	assert(payload);
	payload->id = TEE_U16_TO_LITTLE_ENDIAN(id);

	return virtio_ffa_be_queue_event(peer, data, sizeof(data));
}

/* The caller claims FFA_AREA_RELINQUISHING before dropping the spinlock. */
static TEE_Result relinquish_area(struct virtio_ffa_be_peer *peer,
				  struct virtio_ffa_be_area *area, bool notify)
{
	TEE_Result res = ffa_memory_relinquish(&area->memory);
	uint32_t exceptions = cpu_spin_lock_xsave(&peer->be->lock);

	if (res) {
		/* SPMC failure can leave the unshare pending indefinitely. */
		area->state = FFA_AREA_RELEASE_PENDING;
		if (!notify && res != TEE_ERROR_BUSY) {
			/* The driver can retry a rejected unshare. */
			area->failed = true;
			area->state = FFA_AREA_SHARED;
		}
		goto out;
	}

	if (notify && !(peer->flags & VIRTIO_FFA_PEER_RESETTING)) {
		res = queue_area_release(peer, area->id);
		if (res) {
			peer->flags |= VIRTIO_FFA_PEER_FAULTED;
			area->state = FFA_AREA_RELEASE_PENDING;
			goto out;
		}
	}
	area->state = FFA_AREA_FREE;
out:
	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

	return res;
}

uint16_t virtio_ffa_be_unshare(struct virtio_ffa_be *be,
			       struct virtio_ffa_be_peer *peer, uint16_t id)
{
	uint32_t exceptions = cpu_spin_lock_xsave(&be->lock);
	struct virtio_ffa_be_area *area = find_area(peer, id);
	TEE_Result res = TEE_SUCCESS;

	if (!area || area->state != FFA_AREA_SHARED) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);
		return FFA_BUS_RESULT_ERROR;
	}
	if (area->refs) {
		area->state = FFA_AREA_RELEASE_PENDING;
		cpu_spin_unlock_xrestore(&be->lock, exceptions);
		return FFA_BUS_RESULT_BUSY;
	}
	area->state = FFA_AREA_RELINQUISHING;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	res = relinquish_area(peer, area, false);
	return virtio_ffa_bus_result_from_tee(res);
}

/* Reset releases every area and suppresses per-area events. */
TEE_Result virtio_ffa_be_release_areas(struct virtio_ffa_be_peer *peer)
{
	size_t n = 0;

	for (n = 0; n < VIRTIO_FFA_MAX_AREAS; n++) {
		struct virtio_ffa_be_area *area = &peer->areas[n];
		uint32_t exceptions = cpu_spin_lock_xsave(&peer->be->lock);
		TEE_Result res = TEE_SUCCESS;

		if (area->state == FFA_AREA_FREE) {
			cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);
			continue;
		}
		if (area->refs || area->state == FFA_AREA_RELINQUISHING) {
			cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);
			return TEE_ERROR_BUSY;
		}
		area->state = FFA_AREA_RELINQUISHING;
		cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);
		res = relinquish_area(peer, area, false);
		if (res)
			return res;
	}
	return TEE_SUCCESS;
}

static void put_area(struct virtio_ffa_be_peer *peer,
		     struct virtio_ffa_be_area *area)
{
	uint32_t exceptions = cpu_spin_lock_xsave(&peer->be->lock);

	assert(area->refs);
	area->refs--;
	if (area->refs || area->state != FFA_AREA_RELEASE_PENDING ||
	    (peer->flags & VIRTIO_FFA_PEER_RESETTING)) {
		cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);
		return;
	}
	area->state = FFA_AREA_RELINQUISHING;
	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

	relinquish_area(peer, area, true);
}

TEE_Result virtio_ffa_be_map(struct virtio_ffa_be_peer *peer, uint64_t address,
			     size_t size, size_t alignment,
			     enum virtio_memory_access access,
			     struct virtio_mem_region *region)
{
	struct virtio_ffa_be_area *area = NULL;
	struct virtio_ffa_be *be = peer->be;
	uint64_t offset = address & FFA_BUS_AREA_OFFSET_MASK;
	uint32_t exceptions = 0;
	bool retrieve = false;
	bool retrieval_failed = false;
	void *va = NULL;
	TEE_Result res = TEE_ERROR_ACCESS_DENIED;

	if (!size || !IS_POWER_OF_TWO(alignment) ||
	    (access != VIRTIO_MEMORY_READ && access != VIRTIO_MEMORY_WRITE))
		return TEE_ERROR_BAD_PARAMETERS;
	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (!(peer->flags & VIRTIO_FFA_PEER_NEGOTIATED) ||
	    (peer->flags & (VIRTIO_FFA_PEER_RESETTING |
			    VIRTIO_FFA_PEER_FAULTED)))
		goto out;
	area = find_area(peer, address >> 48);
	if (!area || area->state != FFA_AREA_SHARED || area->failed ||
	    offset >= (uint64_t)area->pages * SMALL_PAGE_SIZE ||
	    size > (uint64_t)area->pages * SMALL_PAGE_SIZE - offset ||
	    size - 1 > FFA_BUS_AREA_OFFSET_MASK - offset ||
	    (access == VIRTIO_MEMORY_WRITE &&
	     !(area->attributes & FFA_BUS_AREA_WRITE)))
		goto out;
	if (area->retrieving) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	if (area->refs == SIZE_MAX) {
		res = TEE_ERROR_OVERFLOW;
		goto out;
	}
	area->refs++;
	retrieve = !area->memory.mobj;
	area->retrieving = retrieve;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	res = TEE_SUCCESS;
	if (retrieve) {
		res = ffa_memory_retrieve(&area->memory, peer->source,
					  area->handle,
					  area->tag, area->pages,
					  area->attributes &
					  FFA_BUS_AREA_WRITE);
		if (res) {
			retrieval_failed = res != TEE_ERROR_BUSY;
			ffa_memory_relinquish(&area->memory);
			retrieval_failed |= area->memory.retrieved;
		}
		exceptions = cpu_spin_lock_xsave(&be->lock);
		area->retrieving = false;
		if (retrieval_failed)
			area->failed = true;
		cpu_spin_unlock_xrestore(&be->lock, exceptions);
	}
	if (!res) {
		va = mobj_get_va(area->memory.mobj, offset, size);
		if (!va || !IS_ALIGNED((uintptr_t)va, alignment) ||
		    !IS_ALIGNED(offset, alignment))
			res = TEE_ERROR_BAD_PARAMETERS;
	}
	if (res) {
		put_area(peer, area);
		return res;
	}
	*region = (struct virtio_mem_region){
		.va = va, .address = address, .size = size, .cookie = area,
	};
	return TEE_SUCCESS;
out:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	return res;
}

void virtio_ffa_be_unmap(struct virtio_ffa_be_peer *peer,
			 struct virtio_mem_region *region)
{
	struct virtio_ffa_be_area *area = region->cookie;

	*region = (struct virtio_mem_region){ };
	put_area(peer, area);
}
