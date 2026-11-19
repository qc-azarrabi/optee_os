// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

static struct virtio_ffa_area *find_area(struct virtio_ffa *ffa, uint16_t id)
{
	struct virtio_ffa_area *area = NULL;

	TAILQ_FOREACH(area, &ffa->areas, link)
		if (area->id == id)
			return area;
	return NULL;
}

/* The association mutex protects both remote ownership and local pool users. */
static TEE_Result reclaim_area(struct virtio_ffa_area *area)
{
	TEE_Result res = TEE_SUCCESS;

	if (!area->reclaimable || area->refs)
		return TEE_ERROR_BUSY;
	res = ffa_memory_reclaim(area->handle);
	if (res)
		return res;
	TAILQ_REMOVE(&area->ffa->areas, area, link);
	tee_mm_final(&area->pool);
	mobj_put(area->mobj);
	area->mobj = NULL;
	area->ffa = NULL;
	return TEE_SUCCESS;
}

TEE_Result virtio_ffa_share(struct virtio_ffa *ffa,
			    struct virtio_ffa_area *area,
			    struct mobj *mobj, uint64_t tag)
{
	struct virtio_ffa_msg_area_share_req *req = NULL;
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	const struct virtio_ffa_msg_area_resp *resp =
		virtio_msg_get_payload(response);
	struct virtio_ffa_area *entry = NULL;
	size_t size = sizeof(response);
	size_t count = 0;
	uint32_t id = 0;
	uint32_t attributes = FFA_BUS_AREA_WRITE |
			      FFA_BUS_AREA_INNER_SHAREABLE |
			      FFA_BUS_AREA_WRITE_BACK | FFA_BUS_AREA_NORMAL |
			      FFA_BUS_AREA_NON_SECURE | FFA_BUS_AREA_RETAIN;
	TEE_Result res = TEE_SUCCESS;

	if (area->ffa)
		return TEE_ERROR_BAD_STATE;
	*area = (struct virtio_ffa_area){ };
	mutex_lock(&ffa->mutex);
	if (!ffa->negotiated || ffa->failed || ffa->pending ||
	    !ffa->events_enabled) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	TAILQ_FOREACH(entry, &ffa->areas, link)
		count++;
	if (count >= ffa->max_areas) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	for (id = 0; id <= UINT16_MAX; id++)
		if (!find_area(ffa, id))
			break;
	if (id > UINT16_MAX ||
	    !tee_mm_init(&area->pool, 0, mobj->size, 4, TEE_MM_POOL_NO_FLAGS)) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	res = ffa_memory_share(mobj, ffa->endpoint, tag, true, &area->handle);
	if (res) {
		tee_mm_final(&area->pool);
		goto out;
	}
	area->id = id;
	area->mobj = mobj_get(mobj);
	area->ffa = ffa;
	TAILQ_INSERT_TAIL(&ffa->areas, area, link);
	req = virtio_msg_init_bus(request, sizeof(request),
				  FFA_BUS_MSG_AREA_SHARE, 0, sizeof(*req));
	if (!req) {
		res = TEE_ERROR_BAD_PARAMETERS;
		goto out;
	}
	req->id = TEE_U16_TO_LITTLE_ENDIAN(area->id);
	req->handle = TEE_U64_TO_LITTLE_ENDIAN(area->handle);
	req->tag = TEE_U64_TO_LITTLE_ENDIAN(tag);
	req->pages = TEE_U32_TO_LITTLE_ENDIAN(mobj->size / SMALL_PAGE_SIZE);
	req->attributes = TEE_U32_TO_LITTLE_ENDIAN(attributes);
	res = virtio_ffa_exchange(ffa, request, sizeof(request), response,
				  &size);
	if (res)
		goto out;
	if (size != VIRTIO_MSG_SIZE(sizeof(*resp)) ||
	    TEE_U16_FROM_LITTLE_ENDIAN(resp->id) != area->id ||
	    TEE_U16_FROM_LITTLE_ENDIAN(resp->result) > FFA_BUS_RESULT_ERROR) {
		ffa->failed = true;
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	if (TEE_U16_FROM_LITTLE_ENDIAN(resp->result) == FFA_BUS_RESULT_ERROR) {
		/* Rejection leaves no registered area at the peer. */
		area->reclaimable = true;
		res = reclaim_area(area);
		if (!res)
			res = TEE_ERROR_ACCESS_DENIED;
		goto out;
	}
	area->accepted = true;
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_unshare(struct virtio_ffa_area *area)
{
	struct virtio_ffa *ffa = area->ffa;
	struct virtio_ffa_msg_area_id *req = NULL;
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	const struct virtio_ffa_msg_area_resp *resp =
		virtio_msg_get_payload(response);
	size_t size = sizeof(response);
	uint16_t result = 0;
	TEE_Result res = TEE_SUCCESS;

	if (!ffa)
		return TEE_SUCCESS;
	mutex_lock(&ffa->mutex);
	if (area->refs || area->waiting) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	if (area->reclaimable) {
		res = reclaim_area(area);
		goto out;
	}
	if (!area->accepted || ffa->failed || ffa->pending) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	req = virtio_msg_init_bus(request, sizeof(request),
				  FFA_BUS_MSG_AREA_UNSHARE, 0, sizeof(*req));
	if (!req) {
		res = TEE_ERROR_BAD_PARAMETERS;
		goto out;
	}
	req->id = TEE_U16_TO_LITTLE_ENDIAN(area->id);
	res = virtio_ffa_exchange(ffa, request, sizeof(request), response,
				  &size);
	if (res)
		goto out;
	if (size != VIRTIO_MSG_SIZE(sizeof(*resp)) ||
	    TEE_U16_FROM_LITTLE_ENDIAN(resp->id) != area->id) {
		ffa->failed = true;
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	result = TEE_U16_FROM_LITTLE_ENDIAN(resp->result);
	if (result == FFA_BUS_RESULT_SUCCESS) {
		area->accepted = false;
		area->reclaimable = true;
		res = reclaim_area(area);
	} else if (result == FFA_BUS_RESULT_BUSY) {
		area->accepted = false;
		area->waiting = true;
		res = TEE_ERROR_BUSY;
	} else {
		res = TEE_ERROR_ACCESS_DENIED;
		if (result != FFA_BUS_RESULT_ERROR)
			ffa->failed = true;
	}
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

void virtio_ffa_areas_reset(struct virtio_ffa *ffa)
{
	struct virtio_ffa_area *area = NULL;

	TAILQ_FOREACH(area, &ffa->areas, link) {
		area->accepted = false;
		area->waiting = false;
		area->reclaimable = true;
	}
}

TEE_Result virtio_ffa_areas_reclaim(struct virtio_ffa *ffa)
{
	struct virtio_ffa_area *area = NULL;
	struct virtio_ffa_area *next = NULL;
	TEE_Result res = TEE_SUCCESS;

	TAILQ_FOREACH_SAFE(area, &ffa->areas, link, next) {
		res = reclaim_area(area);
		if (res)
			return res;
	}
	return TEE_SUCCESS;
}

TEE_Result virtio_ffa_area_event(struct virtio_ffa *ffa, const uint8_t *event,
				 size_t size)
{
	const struct virtio_msg *wire = (const void *)event;
	const struct virtio_ffa_msg_area_id *payload =
		virtio_msg_get_payload(wire);
	struct virtio_ffa_area *area = NULL;

	if (size != VIRTIO_MSG_SIZE(sizeof(*payload)) ||
	    (wire->type & VIRTIO_MSG_TYPE_MASK) != VIRTIO_MSG_TYPE_BUS ||
	    wire->dev_num)
		return TEE_ERROR_BAD_FORMAT;
	area = find_area(ffa, TEE_U16_FROM_LITTLE_ENDIAN(payload->id));
	if (!area || area->reclaimable || (!area->accepted && !area->waiting))
		return TEE_ERROR_BAD_STATE;
	/* Drain local queue users before reclaiming the pool. */
	area->accepted = false;
	area->waiting = false;
	area->reclaimable = true;
	return TEE_SUCCESS;
}

TEE_Result virtio_ffa_area_alloc(struct virtio_ffa_area *area, size_t size,
				 struct virtio_mem_region *region)
{
	struct virtio_ffa *ffa = area->ffa;
	tee_mm_entry_t *mm = NULL;
	TEE_Result res = TEE_ERROR_BAD_STATE;

	if (!ffa || !size)
		return res;
	mutex_lock(&ffa->mutex);
	if (!area->accepted || ffa->failed || area->refs == SIZE_MAX)
		goto out;
	mm = tee_mm_alloc(&area->pool, size);
	if (!mm) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	*region = (struct virtio_mem_region){
		.va = mobj_get_va(area->mobj, tee_mm_get_smem(mm), size),
		.address = (uint64_t)area->id << 48 | tee_mm_get_smem(mm),
		.size = size,
		.cookie = mm,
	};
	area->refs++;
	res = TEE_SUCCESS;
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

void virtio_ffa_area_free(struct virtio_ffa_area *area,
			  struct virtio_mem_region *region)
{
	struct virtio_ffa *ffa = area->ffa;

	mutex_lock(&ffa->mutex);
	assert(area->refs && region->cookie);
	tee_mm_free(region->cookie);
	area->refs--;
	*region = (struct virtio_mem_region){ };
	mutex_unlock(&ffa->mutex);
}
