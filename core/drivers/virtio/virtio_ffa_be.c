// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <ffa.h>
#include <kernel/delay.h>
#include <kernel/ffa_memory.h>
#include <kernel/ffa_notif.h>
#include <kernel/ffa_service.h>
#include <kernel/spinlock.h>
#include <kernel/thread_spmc.h>
#include <malloc.h>
#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

struct virtio_ffa_event {
	size_t size;
	uint8_t data[VIRTIO_FFA_MAX_SIZE];
};

enum virtio_ffa_area_state {
	FFA_AREA_FREE,
	FFA_AREA_SHARED,
	FFA_AREA_RELEASE_PENDING,
	FFA_AREA_RELINQUISHING,
	FFA_AREA_RELEASE_FAILED,
};

struct virtio_ffa_be_area {
	enum virtio_ffa_area_state state;
	bool writable;
	uint16_t id;
	uint64_t handle;
	size_t refs;
	struct mobj *mobj;
};

#define VIRTIO_FFA_EVENT_COUNT		16

struct virtio_ffa_be_peer {
	SLIST_ENTRY(virtio_ffa_be_peer) link;
	struct virtio_ffa_be *be;
	/* Serialize direct requests from this peer. */
	unsigned int dispatch_lock;
	struct virtio_msg_bus_be bus;
	uint16_t source;

#define VIRTIO_FFA_PEER_NEGOTIATED		BIT32(0)
#define VIRTIO_FFA_PEER_RESETTING		BIT32(1)
#define VIRTIO_FFA_PEER_EVENTS_CONFIGURED	BIT32(2)
#define VIRTIO_FFA_PEER_FAULTED			BIT32(3)
	/* Peer flags protected by be->lock. */
	uint32_t flags;

	/* Event circular queue. */
	size_t event_head, event_count;
	struct virtio_ffa_event events[VIRTIO_FFA_EVENT_COUNT];
	uint16_t notification_id;
	/* Reset waits for all active notification senders to finish. */
	unsigned int active_notifiers;

	/* Shared memory areas registered by this peer. */
	struct virtio_ffa_be_area areas[VIRTIO_FFA_MAX_AREAS];
};

SLIST_HEAD(virtio_ffa_be_peers, virtio_ffa_be_peer);

struct virtio_ffa_be {
	const struct virtio_ffa_device_config *config;
	size_t config_count;
	/* FF-A bus features advertised in the version response. */
	uint32_t bus_features;
	struct virtio_ffa_be_peers peers;
	/* Protects peer flags, event queues and area metadata. */
	unsigned int lock;
};

/* Platform-registered backend shared by all configured peers. */
static struct virtio_ffa_be registered_be;

static struct virtio_ffa_be_peer *find_peer(struct virtio_ffa_be_peers *peers,
					    uint16_t source)
{
	struct virtio_ffa_be_peer *peer = NULL;

	SLIST_FOREACH(peer, peers, link)
		if (peer->source == source)
			return peer;
	return NULL;
}

static uint32_t peer_get_flags(struct virtio_ffa_be_peer *peer)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	uint32_t flags = 0;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	flags = peer->flags;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return flags;
}

static bool peer_is_active(uint32_t flags)
{
	return (flags & VIRTIO_FFA_PEER_NEGOTIATED) &&
	       !(flags & (VIRTIO_FFA_PEER_RESETTING |
			  VIRTIO_FFA_PEER_FAULTED));
}

/* Return the peer associated with @dev. */
static struct virtio_ffa_be_peer *to_peer(struct virtio_msg_be_dev *dev)
{
	return container_of(dev->bus, struct virtio_ffa_be_peer, bus);
}

/* Called by platform to register the @devices available to each peer. */
TEE_Result virtio_ffa_be_init(const struct virtio_ffa_device_config *devices,
			      size_t count)
{
	struct virtio_ffa_be *be = &registered_be;
	struct virtio_ffa_be_peers peers = SLIST_HEAD_INITIALIZER(peers);
	struct virtio_ffa_be_peer *peer = NULL;
	size_t n = 0;

	if (!devices || !count)
		return TEE_ERROR_BAD_PARAMETERS;

	if (be->config)
		return TEE_ERROR_ACCESS_CONFLICT;

	/* Register peers now and defer device creation to bus negotiation. */
	for (n = 0; n < count; n++) {
		if (find_peer(&peers, devices[n].peer_id))
			continue;

		peer = calloc(1, sizeof(*peer));
		if (!peer)
			goto err;

		peer->be = be;
		peer->source = devices[n].peer_id;
		peer->dispatch_lock = SPINLOCK_UNLOCK;
		SLIST_INSERT_HEAD(&peers, peer, link);
	}

	be->bus_features = FFA_BUS_F_DIRECT_RECV;
	if (IS_ENABLED(CFG_FFA_NOTIF))
		be->bus_features |= FFA_BUS_F_NOTIF_SEND;

	be->peers = peers;
	be->config_count = count;
	be->config = devices;

	return TEE_SUCCESS;

err:
	while ((peer = SLIST_FIRST(&peers))) {
		SLIST_REMOVE_HEAD(&peers, link);
		free(peer);
	}

	return TEE_ERROR_OUT_OF_MEMORY;
}

/* Event delivery. */

/* Send outside the event lock. */
static TEE_Result notify_peer(struct virtio_ffa_be_peer *peer)
{
	TEE_Result res = TEE_ERROR_NOT_SUPPORTED;
	uint32_t exceptions = 0;

	if (IS_ENABLED(CFG_FFA_NOTIF))
		res = ffa_notif_send(peer->source, peer->notification_id);

	exceptions = cpu_spin_lock_xsave(&peer->be->lock);
	peer->active_notifiers--;
	if (res)
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

	return res;
}

/* Caller holds the endpoint spinlock. */
static TEE_Result enqueue_event(struct virtio_ffa_be_peer *peer,
				const void *event, size_t size, bool *wake)
{
	struct virtio_ffa_event *slot = NULL;

	if (size > sizeof(slot->data))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!(peer->flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED) ||
	    (peer->flags & VIRTIO_FFA_PEER_FAULTED))
		return TEE_ERROR_BAD_STATE;

	if (peer->event_count == VIRTIO_FFA_EVENT_COUNT) {
		/* Event loss requires an association reset. */
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
		return TEE_ERROR_OVERFLOW;
	}

	/* Append the event at the tail of the circular queue. */
	slot = &peer->events[(peer->event_head + peer->event_count) %
			     VIRTIO_FFA_EVENT_COUNT];
	memcpy(slot->data, event, size);
	slot->size = size;
	peer->event_count++;
	/* Assisted polling signals the peer when the queue becomes nonempty. */
	*wake = peer->event_count == 1 &&
		peer->notification_id != VIRTIO_FFA_NO_NOTIF;

	if (*wake)
		peer->active_notifiers++;

	return TEE_SUCCESS;
}

static TEE_Result queue_peer_event(struct virtio_msg_be_dev *msg,
				   const void *event, size_t size)
{
	struct virtio_ffa_be_peer *peer = to_peer(msg);
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;
	bool wake = false;

	exceptions = cpu_spin_lock_xsave(&peer->be->lock);
	res = enqueue_event(peer, event, size, &wake);
	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

	if (wake)
		return notify_peer(peer);

	return res;
}

static int handle_fifo_configure_request(const struct virtio_msg_header *header,
					 void *response,
					 size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_fifo_configure_resp *resp = NULL;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));

	/* FIFO delivery is unsupported. */
	resp->result = TEE_U16_TO_LITTLE_ENDIAN(FFA_BUS_RESULT_ERROR);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

static int
handle_event_configure_request(struct virtio_ffa_be_peer *peer,
			       const struct virtio_msg_header *header,
			       const struct virtio_ffa_msg_event_configure_req
			       *req, void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_result_resp *resp = NULL;
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	uint16_t result = FFA_BUS_RESULT_ERROR;
	uint16_t id = TEE_U16_FROM_LITTLE_ENDIAN(req->notification_id);

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (peer->flags & (VIRTIO_FFA_PEER_EVENTS_CONFIGURED |
			   VIRTIO_FFA_PEER_FAULTED)) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);
		return FFA_BUS_ERR_STATE;
	}

	/* Support polling and notification-assisted polling. */
	if (req->delivery == FFA_BUS_EVENT_DELIV_POLL)
		id = VIRTIO_FFA_NO_NOTIF;
	else if (req->delivery != FFA_BUS_EVENT_DELIV_NOTIF ||
		 !(be->bus_features & FFA_BUS_F_NOTIF_SEND) ||
		 id >= FFA_NOTIF_BITMAP_BITS)
		goto out_unlock;

	peer->notification_id = id;
	peer->flags |= VIRTIO_FFA_PEER_EVENTS_CONFIGURED;
	result = FFA_BUS_RESULT_SUCCESS;

out_unlock:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);
	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

static int handle_event_poll_request(struct virtio_ffa_be_peer *peer,
				     const struct virtio_msg_header *header,
				     void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_be *be = peer->be;
	struct virtio_ffa_event *event = NULL;
	uint32_t exceptions = 0;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (!(peer->flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED) ||
	    (peer->flags & VIRTIO_FFA_PEER_FAULTED)) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);

		return FFA_BUS_ERR_STATE;
	}

	if (!peer->event_count) {
		/* An empty queue returns a header-only response. */
		virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE,
					     header, 0);
		*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);
	} else {
		event = &peer->events[peer->event_head];
		memcpy(response, event->data, event->size);
		*response_size = event->size;

		peer->event_head = (peer->event_head + 1) %
				   VIRTIO_FFA_EVENT_COUNT;
		peer->event_count--;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return -1;
}

/* Shared memory areas. */

/* Caller holds the endpoint spinlock. */
static struct virtio_ffa_be_area *find_area(struct virtio_ffa_be_peer *peer,
					    uint16_t id)
{
	size_t n = 0;

	for (n = 0; n < ARRAY_SIZE(peer->areas); n++)
		if (peer->areas[n].state != FFA_AREA_FREE &&
		    peer->areas[n].id == id)
			return &peer->areas[n];
	return NULL;
}

static bool virtio_ffa_valid_attributes(uint32_t attributes)
{
	uint32_t shareability = attributes & GENMASK_32(5, 4);
	uint32_t allowed = FFA_BUS_AREA_WRITE | FFA_BUS_AREA_RETAIN |
			   GENMASK_32(5, 4) | FFA_BUS_AREA_WRITE_BACK |
			   FFA_BUS_AREA_NORMAL | FFA_BUS_AREA_NON_SECURE;
	uint32_t required = FFA_BUS_AREA_WRITE_BACK | FFA_BUS_AREA_NORMAL |
			    FFA_BUS_AREA_NON_SECURE;

	/* This coherent-memory profile uses SHARE without execute access. */
	return !(attributes & ~allowed) &&
	       (attributes & required) == required &&
	       (shareability == FFA_BUS_AREA_INNER_SHAREABLE ||
		shareability == FFA_BUS_AREA_OUTER_SHAREABLE);
}

static TEE_Result retrieve_area(struct virtio_ffa_be_peer *peer,
				const struct virtio_ffa_be_area *area,
				uint64_t tag, uint32_t pages,
				struct mobj **mobj)
{
	unsigned int n = 0;
	TEE_Result res = TEE_ERROR_BUSY;

	for (n = 0; n < VIRTIO_FFA_MEMORY_ATTEMPTS; n++) {
		if (n)
			udelay(VIRTIO_FFA_MEMORY_RETRY_US);

		res = ffa_memory_retrieve(peer->source, area->handle, tag,
					  pages, area->writable, mobj);
		if (res != TEE_ERROR_BUSY)
			break;
	}

	return res;
}

static uint16_t
virtio_ffa_be_share(struct virtio_ffa_be_peer *peer,
		    const struct virtio_ffa_msg_area_share_req *req)
{
	struct virtio_ffa_be *be = peer->be;
	uint16_t id = TEE_U16_FROM_LITTLE_ENDIAN(req->id);
	uint64_t handle = TEE_U64_FROM_LITTLE_ENDIAN(req->handle);
	uint64_t tag = TEE_U64_FROM_LITTLE_ENDIAN(req->tag);
	uint32_t pages = TEE_U32_FROM_LITTLE_ENDIAN(req->pages);
	uint32_t attributes = TEE_U32_FROM_LITTLE_ENDIAN(req->attributes);
	struct virtio_ffa_be_area *area = NULL;
	struct mobj *mobj = NULL;
	uint32_t exceptions = 0;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;
	uint16_t result = FFA_BUS_RESULT_ERROR;

	if (!pages || pages > FFA_MEMORY_MAX_PAGES ||
	    !virtio_ffa_valid_attributes(attributes))
		return FFA_BUS_RESULT_ERROR;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	/* Find a free slot in @peer->areas. */
	for (n = 0; n < ARRAY_SIZE(peer->areas); n++) {
		struct virtio_ffa_be_area *slot = &peer->areas[n];

		if (slot->state == FFA_AREA_FREE) {
			area = slot;
			continue;
		}

		/* Reject duplicate area IDs and memory handles. */
		if (slot->id == id || slot->handle == handle)
			goto out_unlock;
	}

	if (!area)
		goto out_unlock;

	area->id = id;
	area->handle = handle;
	area->writable = attributes & FFA_BUS_AREA_WRITE;
	area->refs = 0;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	res = retrieve_area(peer, area, tag, pages, &mobj);
	if (res == TEE_ERROR_OUT_OF_MEMORY)
		return FFA_BUS_RESULT_ERROR;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (res) {
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
		goto out_unlock;
	}

	if (mobj_is_nonsec(mobj) && peer_is_active(peer->flags)) {
		area->mobj = mobj;
		area->state = FFA_AREA_SHARED;
		result = FFA_BUS_RESULT_SUCCESS;
		goto out_unlock;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	if (!ffa_memory_relinquish(mobj))
		return FFA_BUS_RESULT_ERROR;

	/* Keep the rejected grant inaccessible until reset can release it. */
	exceptions = cpu_spin_lock_xsave(&be->lock);
	area->mobj = mobj;
	area->state = FFA_AREA_RELEASE_PENDING;
	peer->flags |= VIRTIO_FFA_PEER_FAULTED;

out_unlock:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return result;
}

/* Caller holds the endpoint spinlock. */
static TEE_Result queue_area_release(struct virtio_ffa_be_peer *peer,
				     uint16_t id, bool *wake)
{
	struct virtio_ffa_msg_area_id *payload = NULL;
	/* Complete EVENT message. */
	uint8_t event[VIRTIO_MSG_SIZE(sizeof(*payload))];

	payload = virtio_msg_init_bus(event, sizeof(event),
				      FFA_BUS_EVENT_AREA_RELEASE, 0,
				      sizeof(*payload));
	payload->id = TEE_U16_TO_LITTLE_ENDIAN(id);

	return enqueue_event(peer, event, sizeof(event), wake);
}

static TEE_Result relinquish_area(struct virtio_ffa_be_peer *peer,
				  struct virtio_ffa_be_area *area, bool notify)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	bool resetting = false;
	bool wake = false;
	TEE_Result res = TEE_SUCCESS;

	if (area->mobj)
		res = ffa_memory_relinquish(area->mobj);

	exceptions = cpu_spin_lock_xsave(&be->lock);
	resetting = peer->flags & VIRTIO_FFA_PEER_RESETTING;

	if (res) {
		/* SPMC failure may leave the release pending indefinitely. */
		if (notify || resetting || res == TEE_ERROR_BUSY)
			area->state = FFA_AREA_RELEASE_PENDING;
		else
			area->state = FFA_AREA_RELEASE_FAILED;

		goto out_unlock;
	}

	area->mobj = NULL;
	/* Reset does not require individual area release events. */
	if (notify && !resetting)
		res = queue_area_release(peer, area->id, &wake);

	if (res) {
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
		area->state = FFA_AREA_RELEASE_PENDING;
	} else {
		area->state = FFA_AREA_FREE;
	}

out_unlock:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	if (wake)
		return notify_peer(peer);

	return res;
}

/* Unshare a registered area or retry a failed release. */
static uint16_t virtio_ffa_be_unshare(struct virtio_ffa_be_peer *peer,
				      uint16_t id)
{
	struct virtio_ffa_be *be = peer->be;
	struct virtio_ffa_be_area *area = NULL;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	area = find_area(peer, id);
	if (!area || (area->state != FFA_AREA_SHARED &&
		      area->state != FFA_AREA_RELEASE_FAILED)) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);

		return FFA_BUS_RESULT_ERROR;
	}

	if (area->refs) {
		/* Block new mappings and relinquish when the last ref drops. */
		area->state = FFA_AREA_RELEASE_PENDING;
		cpu_spin_unlock_xrestore(&be->lock, exceptions);

		return FFA_BUS_RESULT_BUSY;
	}

	area->state = FFA_AREA_RELINQUISHING;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	res = relinquish_area(peer, area, false);
	if (res == TEE_ERROR_BUSY)
		return FFA_BUS_RESULT_BUSY;
	if (res)
		return FFA_BUS_RESULT_ERROR;

	return FFA_BUS_RESULT_SUCCESS;
}

/* Reset releases every area without sending per-area events. */
static TEE_Result release_peer_areas(struct virtio_ffa_be_peer *peer)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;
	size_t n = 0;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	for (n = 0; n < ARRAY_SIZE(peer->areas); n++) {
		struct virtio_ffa_be_area *area = &peer->areas[n];

		if (area->state == FFA_AREA_FREE)
			continue;
		/* Retry reset if the area is in use or being relinquished. */
		if (area->refs || area->state == FFA_AREA_RELINQUISHING) {
			res = TEE_ERROR_BUSY;
			break;
		}

		area->state = FFA_AREA_RELINQUISHING;
		cpu_spin_unlock_xrestore(&be->lock, exceptions);

		res = relinquish_area(peer, area, false);
		if (res)
			return res;

		exceptions = cpu_spin_lock_xsave(&be->lock);
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return res;
}

static void put_area_ref(struct virtio_ffa_be_peer *peer,
			 struct virtio_ffa_be_area *area)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	bool release = false;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	area->refs--;
	/* Reset handles pending releases during teardown. */
	if (!area->refs && area->state == FFA_AREA_RELEASE_PENDING &&
	    !(peer->flags & VIRTIO_FFA_PEER_RESETTING)) {
		area->state = FFA_AREA_RELINQUISHING;
		release = true;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	if (release)
		relinquish_area(peer, area, true);
}

static TEE_Result map_peer_region(struct virtio_msg_be_dev *msg,
				  uint64_t address, size_t size,
				  size_t alignment,
				  enum virtio_memory_access access,
				  struct virtio_mem_region *region)
{
	struct virtio_ffa_be_peer *peer = to_peer(msg);
	struct virtio_ffa_be_area *area = NULL;
	struct virtio_ffa_be *be = peer->be;
	struct mobj *mobj = NULL;
	uint64_t offset = FFA_BUS_ADDR_OFFSET(address);
	uint32_t exceptions = 0;
	void *va = NULL;
	TEE_Result res = TEE_ERROR_ACCESS_DENIED;

	if (!size || (access != VIRTIO_MEMORY_READ &&
		      access != VIRTIO_MEMORY_WRITE))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!IS_POWER_OF_TWO(alignment) || !IS_ALIGNED(offset, alignment))
		return TEE_ERROR_BAD_PARAMETERS;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (!peer_is_active(peer->flags))
		goto out_unlock;

	area = find_area(peer, FFA_BUS_ADDR_AREA_ID(address));
	if (!area || area->state != FFA_AREA_SHARED)
		goto out_unlock;

	if (access == VIRTIO_MEMORY_WRITE && !area->writable)
		goto out_unlock;

	if (!mobj_check_offset_and_len(area->mobj, offset, size))
		goto out_unlock;

	if (area->refs == SIZE_MAX) {
		res = TEE_ERROR_OVERFLOW;
		goto out_unlock;
	}

	area->refs++;
	mobj = area->mobj;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	res = mobj_inc_map(mobj);
	if (res)
		goto err_put;

	va = mobj_get_va(mobj, offset, size);
	if (!va) {
		mobj_dec_map(mobj);
		res = TEE_ERROR_BAD_PARAMETERS;
		goto err_put;
	}

	region->va = va;
	region->address = address;
	region->size = size;
	region->cookie = area;

	return TEE_SUCCESS;

err_put:
	put_area_ref(peer, area);
	return res;

out_unlock:
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	return res;
}

static void unmap_peer_region(struct virtio_msg_be_dev *msg,
			      struct virtio_mem_region *region)
{
	struct virtio_ffa_be_peer *peer = to_peer(msg);
	struct virtio_ffa_be_area *area = region->cookie;

	*region = (struct virtio_mem_region){ };
	mobj_dec_map(area->mobj);
	put_area_ref(peer, area);
}

static int
handle_area_share_request(struct virtio_ffa_be_peer *peer,
			  const struct virtio_msg_header *header,
			  const struct virtio_ffa_msg_area_share_req *req,
			  void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_area_resp *resp = NULL;
	uint16_t result = FFA_BUS_RESULT_ERROR;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));

	result = virtio_ffa_be_share(peer, req);
	resp->id = req->id;
	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

static int
handle_area_unshare_request(struct virtio_ffa_be_peer *peer,
			    const struct virtio_msg_header *header,
			    const struct virtio_ffa_msg_area_id *req,
			    void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_area_resp *resp = NULL;
	uint16_t id = TEE_U16_FROM_LITTLE_ENDIAN(req->id);
	uint16_t result = FFA_BUS_RESULT_ERROR;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));

	result = virtio_ffa_be_unshare(peer, id);
	resp->id = req->id;
	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

/* Peer bus lifecycle. */

static void teardown_peer_bus(struct virtio_ffa_be_peer *peer)
{
	struct virtio_msg_be_dev *dev = NULL;

	while ((dev = TAILQ_FIRST(&peer->bus.devices))) {
		virtio_msg_be_dev_deinit(dev);
		free(dev);
	}
}

/* Initialize the backend bus and register the devices configured for @peer. */
static TEE_Result setup_peer_bus(struct virtio_ffa_be_peer *peer)
{
	const struct virtio_msg_bus_config config = {
		.revision = VIRTIO_MSG_REVISION,
		.max_size = VIRTIO_FFA_MAX_SIZE,
	};
	static const struct virtio_msg_be_ops ops = {
		.pin = map_peer_region,
		.release = unmap_peer_region,
		.send_event = queue_peer_event,
	};
	struct virtio_ffa_be *be = peer->be;
	TEE_Result res = TEE_SUCCESS;
	size_t dev_num = 0;
	size_t n = 0;

	res = virtio_msg_bus_be_init(&peer->bus, &config, &ops);
	if (res)
		return res;

	for (n = 0; n < be->config_count; n++) {
		struct virtio_msg_be_dev *dev = NULL;

		if (be->config[n].peer_id != peer->source)
			continue;

		if (dev_num > UINT16_MAX) {
			res = TEE_ERROR_BAD_PARAMETERS;
			goto err;
		}

		dev = calloc(1, sizeof(*dev));
		if (!dev) {
			res = TEE_ERROR_OUT_OF_MEMORY;
			goto err;
		}
		/* Initialize the device and add it to the bus on success. */
		res = virtio_msg_be_dev_init(dev, &peer->bus, dev_num,
					     be->config[n].type_name);
		if (res) {
			free(dev);
			goto err;
		}

		dev_num++;
	}

	return TEE_SUCCESS;

err:
	teardown_peer_bus(peer);

	return res;
}

static TEE_Result reset_peer(struct virtio_ffa_be_peer *peer)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;
	bool teardown = false;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	/* Tear down the bus only once across reset retries. */
	teardown = peer->flags & VIRTIO_FFA_PEER_NEGOTIATED;

	peer->flags &= ~VIRTIO_FFA_PEER_EVENTS_CONFIGURED;
	peer->flags |= VIRTIO_FFA_PEER_RESETTING;
	if (peer->active_notifiers) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);

		return TEE_ERROR_BUSY;
	}

	peer->flags &= ~VIRTIO_FFA_PEER_NEGOTIATED;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	if (teardown)
		teardown_peer_bus(peer);

	res = release_peer_areas(peer);

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (!res) {
		peer->flags = 0;
		peer->event_head = 0;
		peer->event_count = 0;
		peer->notification_id = VIRTIO_FFA_NO_NOTIF;
	} else if (res != TEE_ERROR_BUSY) {
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return res;
}

/* A higher requested pair allows us to offer our supported pair. */
static bool higher_version_requested(uint32_t version, uint32_t revision)
{
	if (version != VIRTIO_FFA_VERSION)
		return version > VIRTIO_FFA_VERSION;

	return revision > VIRTIO_MSG_REVISION;
}

static int
handle_version_request(struct virtio_ffa_be_peer *peer,
		       const struct virtio_msg_header *header,
		       const struct virtio_ffa_msg_version_req *req,
		       void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_version_resp *resp = NULL;
	uint32_t version = TEE_U32_FROM_LITTLE_ENDIAN(req->bus_version);
	uint32_t revision = TEE_U32_FROM_LITTLE_ENDIAN(req->transport_revision);
	uint32_t protocol = TEE_U32_FROM_LITTLE_ENDIAN(req->protocol_version);
	uint32_t exceptions = 0;
	uint32_t flags = 0;
	TEE_Result res = TEE_SUCCESS;

	/* A zeroed VERSION response indicates rejection. */
	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));
	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	if (!peer)
		return -1;

	flags = peer_get_flags(peer);
	if (flags & (VIRTIO_FFA_PEER_RESETTING | VIRTIO_FFA_PEER_FAULTED))
		return -1;

	/* A version query does not change negotiation state. */
	if (!version && !revision)
		goto reply;

	if (protocol < FFA_VERSION_1_2 || protocol & BIT32(31))
		return -1;

	if (version != VIRTIO_FFA_VERSION || revision != VIRTIO_MSG_REVISION) {
		/* Changing the negotiated pair requires a bus reset. */
		if (flags & VIRTIO_FFA_PEER_NEGOTIATED)
			return -1;

		if (!higher_version_requested(version, revision))
			return -1;

		goto reply;
	}

	/* An already negotiated pair requires no further initialization. */
	if (flags & VIRTIO_FFA_PEER_NEGOTIATED)
		goto reply;

	res = setup_peer_bus(peer);
	if (res)
		return -1;

	exceptions = cpu_spin_lock_xsave(&peer->be->lock);
	peer->flags |= VIRTIO_FFA_PEER_NEGOTIATED;
	cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);

reply:
	resp->bus_version = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_FFA_VERSION);
	resp->transport_revision =
		TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_MSG_REVISION);
	resp->protocol_version =
		TEE_U32_TO_LITTLE_ENDIAN(thread_spmc_get_ffa_version());
	resp->bus_features = TEE_U32_TO_LITTLE_ENDIAN(peer->be->bus_features);
	resp->max_areas = TEE_U16_TO_LITTLE_ENDIAN(VIRTIO_FFA_MAX_AREAS);

	return -1;
}

static int handle_reset_request(struct virtio_ffa_be_peer *peer,
				const struct virtio_msg_header *header,
				void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_result_resp *resp = NULL;
	uint16_t result = FFA_BUS_RESULT_SUCCESS;
	TEE_Result res = TEE_SUCCESS;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));

	if (peer)
		res = reset_peer(peer);

	if (res == TEE_ERROR_BUSY)
		result = FFA_BUS_RESULT_BUSY;
	else if (res)
		result = FFA_BUS_RESULT_ERROR;

	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);
	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

/* Direct message dispatch. */

static bool peer_accepts_request(struct virtio_ffa_be_peer *peer,
				  uint8_t msg_id)
{
	uint32_t flags = 0;

	if (!peer)
		return false;

	flags = peer_get_flags(peer);
	if (!peer_is_active(flags))
		return false;

	if (virtio_msg_is_event(msg_id) &&
	    !(flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED))
		return false;

	return true;
}

static int
handle_common_bus_request(struct virtio_ffa_be_peer *peer,
			  const struct virtio_msg_header *header,
			  const void *request, void *response,
			  size_t *response_size)
{
	TEE_Result res = TEE_SUCCESS;

	*response_size = VIRTIO_FFA_MAX_SIZE;
	res = virtio_msg_bus_be_dispatch(&peer->bus, request, header->msg_size,
					 response, response_size);
	if (res == TEE_ERROR_NOT_SUPPORTED)
		return FFA_BUS_ERR_UNSUPPORTED;
	if (res)
		return FFA_BUS_ERR_MALFORMED;

	return -1;
}

/* Return the response length in @response_size. */
static int handle_bus_request(struct virtio_ffa_be_peer *peer,
			      const struct virtio_msg_header *header,
			      const void *request, void *response,
			      size_t *response_size)
{
	const void *payload = virtio_msg_get_payload(request);
	size_t payload_size = header->msg_size - VIRTIO_MSG_HEADER_SIZE;

	/* For unconfigured senders, RESET and VERSION accept a NULL @peer. */
	if (header->msg_id == FFA_BUS_MSG_RESET) {
		if (payload_size)
			return FFA_BUS_ERR_MALFORMED;
		return handle_reset_request(peer, header, response,
					    response_size);
	}

	if (header->msg_id == FFA_BUS_MSG_VERSION) {
		if (payload_size != sizeof(struct virtio_ffa_msg_version_req))
			return FFA_BUS_ERR_MALFORMED;
		return handle_version_request(peer, header, payload, response,
					      response_size);
	}

	if (!peer_accepts_request(peer, header->msg_id))
		return FFA_BUS_ERR_STATE;

	/* Forward standard bus requests to Virtio-msg. */
	if (!(header->msg_id & VIRTIO_MSG_ID_IMPL_DEFINED))
		return handle_common_bus_request(peer, header, request,
						 response, response_size);

	switch (header->msg_id) {
	case FFA_BUS_MSG_AREA_SHARE:
		if (payload_size !=
		    sizeof(struct virtio_ffa_msg_area_share_req))
			return FFA_BUS_ERR_MALFORMED;
		return handle_area_share_request(peer, header, payload,
						 response, response_size);
	case FFA_BUS_MSG_AREA_UNSHARE:
		if (payload_size != sizeof(struct virtio_ffa_msg_area_id))
			return FFA_BUS_ERR_MALFORMED;
		return handle_area_unshare_request(peer, header, payload,
						   response, response_size);
	case FFA_BUS_MSG_FIFO_CONFIGURE:
		if (payload_size !=
		    sizeof(struct virtio_ffa_msg_fifo_configure_req))
			return FFA_BUS_ERR_MALFORMED;
		return handle_fifo_configure_request(header, response,
						     response_size);
	case FFA_BUS_MSG_EVENT_CONFIGURE:
		if (payload_size !=
		    sizeof(struct virtio_ffa_msg_event_configure_req))
			return FFA_BUS_ERR_MALFORMED;
		return handle_event_configure_request(peer, header, payload,
						      response, response_size);
	case FFA_BUS_MSG_EVENT_POLL:
		if (payload_size)
			return FFA_BUS_ERR_MALFORMED;
		return handle_event_poll_request(peer, header, response,
						 response_size);
	default:
		return FFA_BUS_ERR_UNSUPPORTED;
	}
}

/* Return the response length in @response_size. */
static int handle_transport_request(struct virtio_ffa_be_peer *peer,
				    const struct virtio_msg_header *header,
				    const void *request, void *response,
				    size_t *response_size)
{
	TEE_Result res = TEE_SUCCESS;

	if (!peer_accepts_request(peer, header->msg_id))
		return FFA_BUS_ERR_STATE;

	*response_size = VIRTIO_FFA_MAX_SIZE;
	res = virtio_msg_bus_be_dispatch(&peer->bus, request, header->msg_size,
					 response, response_size);
	if (res == TEE_ERROR_ITEM_NOT_FOUND)
		return FFA_BUS_ERR_DEVICE;
	if (res)
		return FFA_BUS_ERR_TRANSPORT_REJECTED;

	if (virtio_msg_is_event(header->msg_id))
		return -1;

	if (*response_size < VIRTIO_MSG_HEADER_SIZE ||
	    *response_size > VIRTIO_FFA_MAX_SIZE)
		return FFA_BUS_ERR_TRANSPORT_RESPONSE;

	return -1;
}

static void virtio_ffa_error(const void *failed_header, uint16_t code,
			     void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_error_resp *resp = NULL;

	resp = virtio_msg_init(msg, VIRTIO_FFA_MAX_SIZE,
			       VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE,
			       FFA_BUS_MSG_ERROR, 0, 0, sizeof(*resp));

	if (failed_header)
		memcpy(resp->failed_header, failed_header,
		       sizeof(resp->failed_header));
	resp->code = TEE_U16_TO_LITTLE_ENDIAN(code);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);
}

/*
 * @request holds VIRTIO_FFA_PAYLOAD_SIZE bytes for FF-A register payload.
 * @response is a separate, zeroed buffer of at least VIRTIO_FFA_MAX_SIZE bytes.
 * @response_size returns the reply length in bytes, or zero for Busy.
 */
static void dispatch_direct_message(struct virtio_ffa_be_peer *peer,
				    const void *request, void *response,
				    size_t *response_size)
{
	struct virtio_msg_header header = { };
	int error = -1;
	TEE_Result res = TEE_SUCCESS;

	*response_size = 0;

	res = virtio_msg_read_header(request, VIRTIO_FFA_PAYLOAD_SIZE,
				     VIRTIO_FFA_PAYLOAD_SIZE, &header);
	if (res || virtio_msg_is_response(header.type)) {
		virtio_ffa_error(NULL, FFA_BUS_ERR_UNSPECIFIED, response,
				 response_size);
		return;
	}

	/* Reject oversized messages before dispatching to a handler. */
	if (header.msg_size > VIRTIO_FFA_MAX_SIZE) {
		error = FFA_BUS_ERR_MALFORMED;
		goto reply;
	}

	/* Return Busy if another CPU is handling a request from this peer. */
	if (peer && !cpu_spin_trylock(&peer->dispatch_lock))
		return;

	if (virtio_msg_is_bus(header.type)) {
		error = handle_bus_request(peer, &header, request, response,
					   response_size);
	} else {
		error = handle_transport_request(peer, &header, request,
						 response, response_size);
	}

	if (peer)
		cpu_spin_unlock(&peer->dispatch_lock);

reply:
	if (virtio_msg_is_event(header.msg_id)) {
		/* Direct events get a header-only acknowledgement. */
		virtio_msg_init(response, VIRTIO_MSG_HEADER_SIZE,
				VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE,
				0, 0, header.token, 0);
		*response_size = VIRTIO_MSG_HEADER_SIZE;
		return;
	}

	/* Handlers return -1 when no FFA_BUS_MSG_ERROR reply is needed. */
	if (error != -1)
		virtio_ffa_error(request, error, response, response_size);
}

static void direct_request(uint16_t source, uint64_t data[FFA_DIRECT_MSG_WORDS])
{
	struct virtio_ffa_be_peer *peer = NULL;
	uint8_t request[VIRTIO_FFA_PAYLOAD_SIZE] = { };
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	size_t size = 0;

	peer = find_peer(&registered_be.peers, source);

	/* FF-A register payload -> Virtio-msg request buffer. */
	virtio_ffa_decode_regs(data, request);
	dispatch_direct_message(peer, request, response, &size);
	/* Virtio-msg response buffer -> FF-A register payload. */
	virtio_ffa_encode_regs(response, size, data);
}

/* Route FF-A direct requests for the Virtio device UUID to the backend. */
ffa_service_register(.uuid = VIRTIO_FFA_DEVICE_UUID,
		     .direct_req = direct_request,
);
