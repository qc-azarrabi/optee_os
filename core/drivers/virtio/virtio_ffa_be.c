// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <ffa.h>
#include <kernel/ffa_service.h>
#include <kernel/spinlock.h>
#include <kernel/thread_spmc.h>
#include <malloc.h>
#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

static struct virtio_ffa_be registered_be;

/* Published peers remain valid for the lifetime of the backend. */
static struct virtio_ffa_be_peer *find_peer(struct virtio_ffa_be_peers *peers,
					    uint16_t source)
{
	struct virtio_ffa_be_peer *peer = NULL;

	SLIST_FOREACH(peer, peers, link)
		if (peer->source == source)
			return peer;
	return NULL;
}

/* A request may finish if the peer faults after its flags are checked. */
static uint32_t peer_get_flags(struct virtio_ffa_be_peer *peer)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = cpu_spin_lock_xsave(&be->lock);
	uint32_t flags = peer->flags;

	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	return flags;
}

static TEE_Result reset_peer(struct virtio_ffa_be_peer *peer)
{
	struct virtio_ffa_be *be = peer->be;
	uint32_t exceptions = cpu_spin_lock_xsave(&be->lock);
	TEE_Result res = TEE_SUCCESS;
	bool teardown = peer->flags & VIRTIO_FFA_PEER_NEGOTIATED;

	peer->flags &= ~(VIRTIO_FFA_PEER_NEGOTIATED |
			 VIRTIO_FFA_PEER_EVENTS_CONFIGURED);
	peer->flags |= VIRTIO_FFA_PEER_RESETTING;
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	if (teardown)
		virtio_ffa_bus_be_deinit(peer);
	res = virtio_ffa_be_release_areas(peer);
	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (!res) {
		peer->flags = 0;
		peer->event_head = 0;
		peer->event_count = 0;
	} else if (res != TEE_ERROR_BUSY) {
		peer->flags |= VIRTIO_FFA_PEER_FAULTED;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);
	return res;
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
	uint32_t flags = 0;
	bool query = false;
	bool exact = false;
	bool supported = false;
	TEE_Result res = TEE_SUCCESS;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;
	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	query = !version && !revision;
	exact = version == VIRTIO_FFA_VERSION &&
		revision == VIRTIO_MSG_REVISION;
	supported = query || version > VIRTIO_FFA_VERSION ||
		    (version == VIRTIO_FFA_VERSION &&
		     revision >= VIRTIO_MSG_REVISION);

	if (!peer)
		return -1;

	flags = peer_get_flags(peer);
	if (flags & (VIRTIO_FFA_PEER_RESETTING | VIRTIO_FFA_PEER_FAULTED))
		return -1;
	if (!query && (protocol < FFA_VERSION_1_2 || protocol & BIT32(31)))
		return -1;
	if ((flags & VIRTIO_FFA_PEER_NEGOTIATED) && !query && !exact)
		return -1;
	if (!supported)
		return -1;
	if (exact && !(flags & VIRTIO_FFA_PEER_NEGOTIATED)) {
		uint32_t exceptions = 0;

		res = virtio_ffa_bus_be_init(peer);
		if (res) {
			if (res == TEE_ERROR_BUSY)
				*response_size = 0;
			return -1;
		}
		exceptions = cpu_spin_lock_xsave(&peer->be->lock);
		peer->flags |= VIRTIO_FFA_PEER_NEGOTIATED;
		cpu_spin_unlock_xrestore(&peer->be->lock, exceptions);
	}
	resp->bus_version = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_FFA_VERSION);
	resp->transport_revision =
		TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_MSG_REVISION);
	resp->protocol_version =
		TEE_U32_TO_LITTLE_ENDIAN(thread_spmc_get_ffa_version());
	/* This profile only receives direct requests. */
	resp->bus_features = TEE_U32_TO_LITTLE_ENDIAN(FFA_BUS_F_DIRECT_RECV);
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

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;

	if (peer)
		result = virtio_ffa_bus_result_from_tee(reset_peer(peer));
	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);
	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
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
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;

	result = virtio_ffa_be_share(peer->be, peer, req);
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
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;

	result = virtio_ffa_be_unshare(peer->be, peer, id);
	resp->id = req->id;
	resp->result = TEE_U16_TO_LITTLE_ENDIAN(result);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return -1;
}

static int handle_fifo_configure_request(const struct virtio_msg_header *header,
					 void *response,
					 size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_fifo_configure_resp *resp = NULL;

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;

	/* Unimplemented: */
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

	resp = virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE, header,
					    sizeof(*resp));
	if (!resp)
		return FFA_BUS_ERR_UNSPECIFIED;

	exceptions = cpu_spin_lock_xsave(&be->lock);
	if (peer->flags & (VIRTIO_FFA_PEER_EVENTS_CONFIGURED |
			   VIRTIO_FFA_PEER_FAULTED)) {
		cpu_spin_unlock_xrestore(&be->lock, exceptions);
		return FFA_BUS_ERR_STATE;
	}
	/* Only periodic polling is supported. */
	if (req->delivery == FFA_BUS_EVENT_DELIV_POLL) {
		peer->flags |= VIRTIO_FFA_PEER_EVENTS_CONFIGURED;
		result = FFA_BUS_RESULT_SUCCESS;
	}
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
	uint32_t exceptions = cpu_spin_lock_xsave(&be->lock);
	int error = -1;

	if (!(peer->flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED) ||
	    (peer->flags & VIRTIO_FFA_PEER_FAULTED)) {
		error = FFA_BUS_ERR_STATE;
	} else if (peer->event_count) {
		struct virtio_ffa_event *event =
			&peer->events[peer->event_head];

		memcpy(response, event->data, event->size);
		*response_size = event->size;
		peer->event_head = (peer->event_head + 1) %
				   VIRTIO_FFA_EVENT_COUNT;
		peer->event_count--;
	} else if (virtio_msg_init_bus_response(msg, VIRTIO_FFA_MAX_SIZE,
						header, 0)) {
		*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);
	} else {
		error = FFA_BUS_ERR_UNSPECIFIED;
	}
	cpu_spin_unlock_xrestore(&be->lock, exceptions);

	return error;
}

/* @response_size is output param. */
static int handle_bus_request(struct virtio_ffa_be_peer *peer,
			      const struct virtio_msg_header *header,
			      const void *request, void *response,
			      size_t *response_size)
{
	const void *payload = virtio_msg_get_payload(request);
	size_t payload_size = header->msg_size - VIRTIO_MSG_HEADER_SIZE;
	uint32_t flags = 0;
	TEE_Result res = TEE_SUCCESS;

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

	if (!peer)
		return FFA_BUS_ERR_STATE;

	flags = peer_get_flags(peer);
	if (!(flags & VIRTIO_FFA_PEER_NEGOTIATED) ||
	    (flags & (VIRTIO_FFA_PEER_RESETTING | VIRTIO_FFA_PEER_FAULTED)))
		return FFA_BUS_ERR_STATE;
	if (virtio_msg_is_event(header) &&
	    !(flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED))
		return FFA_BUS_ERR_STATE;

	/* Route bus IDs with bit 7 clear to the common Virtio-msg handler. */
	if (!(header->msg_id & VIRTIO_MSG_ID_IMPL_DEFINED)) {
		*response_size = VIRTIO_FFA_MAX_SIZE;
		/* Common Virtio-msg entry: */
		res = virtio_msg_bus_be_dispatch(&peer->bus, request,
						 header->msg_size, response,
						 response_size);
		if (res == TEE_ERROR_NOT_SUPPORTED)
			return FFA_BUS_ERR_UNSUPPORTED;
		if (res)
			return FFA_BUS_ERR_MALFORMED;

		return -1;
	}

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

/* @response_size is output param. */
static int handle_transport_request(struct virtio_ffa_be_peer *peer,
				    const struct virtio_msg_header *header,
				    const void *request, void *response,
				    size_t *response_size)
{
	uint32_t flags = 0;
	TEE_Result res = TEE_SUCCESS;

	if (!peer)
		return FFA_BUS_ERR_STATE;

	flags = peer_get_flags(peer);
	if (!(flags & VIRTIO_FFA_PEER_NEGOTIATED) ||
	    (flags & (VIRTIO_FFA_PEER_RESETTING | VIRTIO_FFA_PEER_FAULTED)))
		return FFA_BUS_ERR_STATE;
	if (virtio_msg_is_event(header) &&
	    !(flags & VIRTIO_FFA_PEER_EVENTS_CONFIGURED))
		return FFA_BUS_ERR_STATE;

	*response_size = VIRTIO_FFA_MAX_SIZE;
	/* Common Virtio-msg entry: */
	res = virtio_msg_bus_be_dispatch(&peer->bus, request, header->msg_size,
					 response, response_size);
	if (res == TEE_ERROR_ITEM_NOT_FOUND)
		return FFA_BUS_ERR_DEVICE;
	if (res)
		return FFA_BUS_ERR_TRANSPORT_REJECTED;

	if (virtio_msg_is_event(header))
		return -1;

	if (*response_size < VIRTIO_MSG_HEADER_SIZE ||
	    *response_size > VIRTIO_FFA_MAX_SIZE)
		return FFA_BUS_ERR_TRANSPORT_RESPONSE;

	return -1;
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
	const void *failed_header = NULL;
	int error = -1;
	TEE_Result res = TEE_SUCCESS;

	*response_size = 0;

	/* Serialize this peer's requests. Return Busy to avoid a wait RPC. */
	if (peer && !mutex_trylock(&peer->dispatch_mutex))
		return;

	res = virtio_msg_read_header(request, VIRTIO_FFA_PAYLOAD_SIZE,
				     VIRTIO_FFA_PAYLOAD_SIZE, &header);
	if (res || (header.type & VIRTIO_MSG_TYPE_RESPONSE)) {
		error = FFA_BUS_ERR_UNSPECIFIED;
		goto write_error;
	}

	/* Reject oversized messages before dispatching to a handler. */
	if (header.msg_size > VIRTIO_FFA_MAX_SIZE) {
		error = FFA_BUS_ERR_MALFORMED;
		goto reply;
	}

	if (header.type & VIRTIO_MSG_TYPE_BUS) {
		error = handle_bus_request(peer, &header, request, response,
					   response_size);
	} else {
		error = handle_transport_request(peer, &header, request,
						 response, response_size);
	}

reply:
	if (virtio_msg_is_event(&header)) {
		/* Direct events get a header-only acknowledgement. */
		virtio_msg_init(response, VIRTIO_MSG_HEADER_SIZE,
				VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE,
				0, 0, header.token, 0);
		*response_size = VIRTIO_MSG_HEADER_SIZE;
		goto out;
	}

	/* Handlers return -1 when no FFA_BUS_MSG_ERROR reply is needed. */
	if (error == -1)
		goto out;

	failed_header = request;

write_error:
	*response_size = VIRTIO_FFA_MAX_SIZE;

	virtio_ffa_error(failed_header, error, response, response_size);

out:
	if (peer)
		mutex_unlock(&peer->dispatch_mutex);
}

/* Caller holds the endpoint spinlock while publishing the event. */
TEE_Result virtio_ffa_be_queue_event(struct virtio_ffa_be_peer *peer,
				     const void *event, size_t size)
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

	return TEE_SUCCESS;
}

/* Called by platform to register the @devices available to each peer. */
TEE_Result virtio_ffa_be_init(const struct virtio_ffa_device_config *devices,
			      size_t count)
{
	struct virtio_ffa_be *be = &registered_be;
	struct virtio_ffa_be_peers peers = SLIST_HEAD_INITIALIZER(peers);
	struct virtio_ffa_be_peer *peer = NULL;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	if (!devices || !count)
		return TEE_ERROR_BAD_PARAMETERS;
	if (be->config)
		return TEE_ERROR_ACCESS_CONFLICT;

	/* Peers and device count; defer creation till bus negotiation. */
	for (n = 0; n < count; n++) {
		peer = find_peer(&peers, devices[n].peer_id);
		if (!peer) {
			peer = calloc(1, sizeof(*peer));
			if (!peer) {
				res = TEE_ERROR_OUT_OF_MEMORY;
				goto err;
			}

			peer->be = be;
			peer->source = devices[n].peer_id;
			mutex_init(&peer->dispatch_mutex);
			SLIST_INSERT_HEAD(&peers, peer, link);
		}

		if (peer->device_count > UINT16_MAX) {
			res = TEE_ERROR_BAD_PARAMETERS;
			goto err;
		}

		peer->device_count++;
	}

	be->peers = peers;
	be->config_count = count;
	be->config = devices;

	return TEE_SUCCESS;

err:
	while ((peer = SLIST_FIRST(&peers))) {
		SLIST_REMOVE_HEAD(&peers, link);
		mutex_destroy(&peer->dispatch_mutex);
		free(peer);
	}

	return res;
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
