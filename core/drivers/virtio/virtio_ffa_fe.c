// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <ffa.h>
#include <initcall.h>
#include <kernel/delay.h>
#include <kernel/dt.h>
#include <kernel/ffa_memory.h>
#include <kernel/ffa_notif.h>
#include <kernel/ffa_service.h>
#include <kernel/mutex.h>
#include <kernel/thread_spmc.h>
#include <libfdt.h>
#include <malloc.h>
#include <mm/core_memprot.h>
#include <mm/core_mmu.h>
#include <mm/mobj.h>
#include <mm/tee_mm.h>
#include <string.h>
#include <utee_defines.h>
#include <util.h>

#include "virtio_ffa_private.h"

#define VIRTIO_FFA_DIRECT_ATTEMPTS	8
#define VIRTIO_FFA_EXCHANGE_TIMEOUT_US	100000
#define VIRTIO_FFA_BUSY_DELAY_US	50
#define VIRTIO_FFA_POOL_AREA_ID		0
#define QUEUE_SIZE			32

struct virtio_ffa_area {
	struct mobj *mobj;
	uint64_t handle;
};

/*
 * During PEER_PROBING, drivers may issue requests as devices are added.
 * In PEER_ACTIVE, the device list is stable and workers may traverse it.
 * In PEER_CLOSING, teardown is in progress or awaiting retry.
 */
enum peer_state {
	PEER_PROBING,
	PEER_ACTIVE,
	PEER_CLOSING,
};

struct virtio_ffa_fe_dev {
	struct virtio_msg_dev dev;
	bool failed;
};

/* The owner serializes polling and teardown of the frontend association. */
struct virtio_ffa_fe_peer {
	TAILQ_ENTRY(virtio_ffa_fe_peer) link;
	struct virtio_msg_bus bus;
	/* Devices on this bus share one memory area. */
	struct virtio_ffa_area area;
	/* Serializes requests and protects the next token and failure flags. */
	struct mutex mutex;

	uint16_t endpoint;
	uint16_t next_token;
	uint16_t notification_id;

	bool failed;
	/* Reset on teardown if the peer may have accepted VERSION. */
	bool reset_required;

	enum peer_state state;
};

static const uint32_t device_uuid[4] = VIRTIO_FFA_DEVICE_UUID;

/* Serialize discovery and teardown with notification delivery. */
static struct mutex owner_lock = MUTEX_INITIALIZER;
static TAILQ_HEAD(, virtio_ffa_fe_peer) fe_peers =
	TAILQ_HEAD_INITIALIZER(fe_peers);

/* Caller holds owner_lock. */
static struct virtio_ffa_fe_peer *find_peer(uint16_t id)
{
	struct virtio_ffa_fe_peer *peer = NULL;

	TAILQ_FOREACH(peer, &fe_peers, link)
		if (peer->endpoint == id)
			return peer;
	return NULL;
}

static struct virtio_ffa_fe_peer *to_peer(struct virtio_msg_bus *bus)
{
	return container_of(bus, struct virtio_ffa_fe_peer, bus);
}

static struct virtio_ffa_fe_dev *to_ffa_dev(struct virtio_msg_dev *msg)
{
	return container_of(msg, struct virtio_ffa_fe_dev, dev);
}

/* Direct message exchange. */

static bool empty_payload(const struct thread_smc_1_2_regs *args)
{
	size_t n = 0;

	for (n = 4; n < ARRAY_SIZE(args->a); n++)
		if (args->a[n])
			return false;
	return true;
}

static TEE_Result send_direct_request(struct virtio_ffa_fe_peer *peer,
				      const void *request, size_t size,
				      void *response)
{
	uint64_t deadline = timeout_init_us(VIRTIO_FFA_EXCHANGE_TIMEOUT_US);
	size_t n = 0;

	for (n = 0; n < VIRTIO_FFA_DIRECT_ATTEMPTS; n++) {
		struct thread_smc_1_2_regs args = { };
		TEE_Result res = TEE_SUCCESS;

		if (n)
			udelay(VIRTIO_FFA_BUSY_DELAY_US);
		if (timeout_elapsed(deadline))
			break;

		virtio_ffa_encode_regs(request, size, args.a + 4);
		res = ffa_service_call(peer->endpoint, device_uuid, &args);
		if (res && res != TEE_ERROR_BUSY)
			return res;
		/* Treat an all-zero response payload as busy and retry. */
		if (!res && !empty_payload(&args)) {
			virtio_ffa_decode_regs(args.a + 4, response);

			return TEE_SUCCESS;
		}
	}

	return TEE_ERROR_BUSY;
}

/* Caller holds peer->mutex; access when peer is ACTIVE */
static bool has_live_device(struct virtio_ffa_fe_peer *peer)
{
	struct virtio_msg_dev *msg = NULL;
	/* List remains static while the peer is ACTIVE. */
	TAILQ_FOREACH(msg, &peer->bus.devices, link)
		if (!to_ffa_dev(msg)->failed)
			return true;

	return false;
}

/* Caller holds peer->mutex. */
static void mark_peer_failed(struct virtio_ffa_fe_peer *peer)
{
	peer->failed = true;

	/* TODO: Schedule recovery if the peer is ACTIVE. */
}

/* Caller holds peer->mutex. */
static void mark_device_failed(struct virtio_ffa_fe_peer *peer,
			       struct virtio_ffa_fe_dev *dev)
{
	if (dev->failed)
		return;

	dev->failed = true;

	if (peer->state != PEER_ACTIVE || peer->failed)
		return;

	if (!has_live_device(peer)) {
		mark_peer_failed(peer);
		return;
	}

	/* TODO: Schedule removal of the failed device. */
}

static TEE_Result bus_error_to_tee(uint16_t code)
{
	switch (code) {
	case FFA_BUS_ERR_MALFORMED:
		return TEE_ERROR_BAD_FORMAT;
	case FFA_BUS_ERR_UNSUPPORTED:
	case FFA_BUS_ERR_TRANSPORT_REJECTED:
		return TEE_ERROR_NOT_SUPPORTED;
	case FFA_BUS_ERR_STATE:
		return TEE_ERROR_BAD_STATE;
	case FFA_BUS_ERR_DEVICE:
		return TEE_ERROR_ITEM_NOT_FOUND;
	case FFA_BUS_ERR_TRANSPORT_RESPONSE:
		return TEE_ERROR_COMMUNICATION;
	default:
		return TEE_ERROR_GENERIC;
	}
}

static TEE_Result
validate_event_ack(const struct virtio_msg_header *header)
{
	/* Direct events receive a synthetic bus acknowledgement. */
	if (header->type != (VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE))
		return TEE_ERROR_BAD_FORMAT;

	if (header->msg_id || header->msg_size != VIRTIO_MSG_HEADER_SIZE)
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

static TEE_Result
read_bus_error(const struct virtio_msg *msg,
	       const struct virtio_msg_header *header,
	       const struct virtio_ffa_msg_error_resp *resp,
	       uint16_t *code)
{
	static const uint8_t zero_header[VIRTIO_MSG_HEADER_SIZE] = { };

	if (header->msg_size != VIRTIO_MSG_SIZE(sizeof(*resp)))
		return TEE_ERROR_BAD_FORMAT;

	*code = TEE_U16_FROM_LITTLE_ENDIAN(resp->code);

	if (!memcmp(resp->failed_header, msg, sizeof(resp->failed_header)))
		return TEE_SUCCESS;
	/* An untrusted request header is zeroed with error Unspecified. */
	if (*code == FFA_BUS_ERR_UNSPECIFIED &&
	    !memcmp(resp->failed_header, zero_header, sizeof(zero_header)))
		return TEE_SUCCESS;

	return TEE_ERROR_BAD_FORMAT;
}

static bool response_matches(const struct virtio_msg *msg,
			     const struct virtio_msg_header *header)
{
	return header->type == (msg->type | VIRTIO_MSG_TYPE_RESPONSE) &&
	       header->msg_id == msg->msg_id &&
	       header->token == TEE_U16_FROM_LITTLE_ENDIAN(msg->token);
}

static TEE_Result
validate_bus_response(const struct virtio_msg *msg,
		      const struct virtio_msg_header *header)
{
	/* EVENT_POLL may return a queued event with its original header. */
	if (msg->msg_id == FFA_BUS_MSG_EVENT_POLL &&
	    virtio_msg_is_event(header->msg_id))
		return TEE_SUCCESS;

	if (!response_matches(msg, header))
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

static TEE_Result
validate_transport_response(const struct virtio_msg_dev *dev,
			    const struct virtio_msg *msg,
			    const struct virtio_msg_header *header)
{
	if (!response_matches(msg, header))
		return TEE_ERROR_BAD_FORMAT;

	if (header->dev_num != dev->dev_num)
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

/* Hold peer->mutex. Before device probing, owner_lock alone suffices. */
static TEE_Result virtio_ffa_exchange(struct virtio_ffa_fe_peer *peer,
				      struct virtio_msg_dev *dev,
				      void *request, size_t request_size,
				      void *response, size_t *response_size)
{
	struct virtio_msg *msg = request;
	struct virtio_msg_header header = { };
	/* Complete FFA_MSG_SEND_DIRECT_RESP2 payload. */
	uint8_t reply[VIRTIO_FFA_PAYLOAD_SIZE] = { };
	bool event = virtio_msg_is_event(msg->msg_id);
	uint16_t token = peer->next_token++;
	TEE_Result res = TEE_SUCCESS;

	msg->type &= VIRTIO_MSG_TYPE_MASK;
	msg->token = TEE_U16_TO_LITTLE_ENDIAN(token);

	res = send_direct_request(peer, request, request_size, reply);
	if (res == TEE_ERROR_BUSY)
		goto fail;
	if (res) {
		/* FF-A errors and lost events affect the peer. */
		if (res != TEE_ERROR_OUT_OF_MEMORY || event)
			mark_peer_failed(peer);
		return res;
	}

	res = virtio_msg_read_header(reply, sizeof(reply), VIRTIO_FFA_MAX_SIZE,
				     &header);
	if (res)
		goto fail;

	if (event) {
		res = validate_event_ack(&header);
		if (res)
			goto fail;

		*response_size = 0;

		return TEE_SUCCESS;
	}

	/* Match the bus error against the original request. */
	if (header.type == (VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE) &&
	    header.msg_id == FFA_BUS_MSG_ERROR) {
		uint16_t code = 0;

		res = read_bus_error(msg, &header,
				     virtio_msg_get_payload(reply), &code);
		if (res)
			goto fail;

		if (code == FFA_BUS_ERR_STATE)
			mark_peer_failed(peer);

		return bus_error_to_tee(code);
	}

	if (virtio_msg_is_bus(msg->type))
		res = validate_bus_response(msg, &header);
	else
		res = validate_transport_response(dev, msg, &header);
	if (res)
		goto fail;

	if (*response_size < header.msg_size) {
		*response_size = header.msg_size;

		return TEE_ERROR_SHORT_BUFFER;
	}

	memcpy(response, reply, header.msg_size);
	*response_size = header.msg_size;

	return TEE_SUCCESS;

fail:
	/* Lost event or a failed bus operation requires a peer reset. */
	if (dev && !event)
		mark_device_failed(peer, to_ffa_dev(dev));
	else
		mark_peer_failed(peer);

	return res;
}

/* Event delivery. */

static void event_notification(uint16_t sender, unsigned int bit, void *data);

/* The FF-A notification registry allocates each global bit exclusively. */
static TEE_Result bind_notification(struct virtio_ffa_fe_peer *peer)
{
	unsigned int bit = 0;
	TEE_Result res = TEE_ERROR_BUSY;

	if (!IS_ENABLED(CFG_FFA_NOTIF))
		return TEE_ERROR_NOT_SUPPORTED;

	for (bit = 0; bit < FFA_NOTIF_BITMAP_BITS; bit++) {
		res = ffa_notif_bind(peer->endpoint, bit,
				     event_notification, NULL);
		if (!res) {
			peer->notification_id = bit;
			break;
		}
		/* Try the next bit if already bound or denied by the SPMC. */
		if (res != TEE_ERROR_BUSY && res != TEE_ERROR_ACCESS_DENIED)
			break;
	}

	return res;
}

static TEE_Result unbind_notification(struct virtio_ffa_fe_peer *peer)
{
	TEE_Result res = TEE_SUCCESS;

	if (!IS_ENABLED(CFG_FFA_NOTIF) ||
	    peer->notification_id == VIRTIO_FFA_NO_NOTIF)
		return TEE_SUCCESS;

	res = ffa_notif_unbind(peer->endpoint, peer->notification_id);
	if (!res)
		peer->notification_id = VIRTIO_FFA_NO_NOTIF;

	return res;
}

static TEE_Result virtio_ffa_enable_events(struct virtio_ffa_fe_peer *peer)
{
	struct virtio_ffa_msg_event_configure_req *req = NULL;
	const struct virtio_ffa_msg_result_resp *resp = NULL;
	/* Complete EVENT_CONFIGURE request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	/* Complete EVENT_CONFIGURE response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	size_t size = sizeof(response);
	uint16_t result = 0;
	TEE_Result res = TEE_SUCCESS;

	res = bind_notification(peer);
	if (res)
		return res;

	req = virtio_msg_init_bus(request, sizeof(request),
				  FFA_BUS_MSG_EVENT_CONFIGURE, 0, sizeof(*req));
	req->delivery = FFA_BUS_EVENT_DELIV_NOTIF;
	req->notification_id = TEE_U16_TO_LITTLE_ENDIAN(peer->notification_id);

	res = virtio_ffa_exchange(peer, NULL, request, sizeof(request),
				  response, &size);
	if (res == TEE_ERROR_SHORT_BUFFER)
		goto bad_format;
	if (res)
		return res;
	if (size != sizeof(response))
		goto bad_format;

	resp = virtio_msg_get_payload(response);
	result = TEE_U16_FROM_LITTLE_ENDIAN(resp->result);
	if (result == FFA_BUS_RESULT_SUCCESS)
		return TEE_SUCCESS;
	if (result != FFA_BUS_RESULT_ERROR)
		goto bad_format;

	/* Release the notification binding rejected by the peer. */
	res = unbind_notification(peer);
	if (res)
		return res;

	return TEE_ERROR_NOT_SUPPORTED;

bad_format:
	mark_peer_failed(peer);

	return TEE_ERROR_BAD_FORMAT;
}

static TEE_Result handle_bus_event(const struct virtio_msg *msg, size_t size)
{
	struct virtio_msg_bus_device_event_info info = { };
	TEE_Result res = TEE_SUCCESS;

	switch (msg->msg_id) {
	case VIRTIO_BUS_MSG_EVENT_DEVICE:
		res = virtio_msg_bus_read_device_event(msg, size,
						       VIRTIO_FFA_MAX_SIZE,
						       &info);
		if (res)
			return res;
		/* Hotplug is unsupported. The active device list is fixed. */
		break;
	case FFA_BUS_EVENT_AREA_RELEASE:
		/* Devices depend on the same pool until bus reset. */
		break;
	default:
		return TEE_SUCCESS;
	}

	return TEE_ERROR_BAD_STATE;
}

/* Caller holds owner_lock and peer->mutex. */
static TEE_Result
handle_transport_event(struct virtio_ffa_fe_peer *peer,
		       const struct virtio_msg *msg, size_t size)
{
	uint16_t dev_num = TEE_U16_FROM_LITTLE_ENDIAN(msg->dev_num);
	struct virtio_msg_dev *dev = NULL;
	size_t response_size = 0;
	TEE_Result res = TEE_SUCCESS;

	dev = virtio_msg_bus_get_device(&peer->bus, dev_num);
	if (!dev || to_ffa_dev(dev)->failed)
		return TEE_SUCCESS;

	/* Unlock: driver callbacks may call the carrier again. */
	mutex_unlock(&peer->mutex);
	res = virtio_msg_bus_dispatch(&peer->bus, msg, size, NULL,
				      &response_size);
	mutex_lock(&peer->mutex);
	/* Continue polling for unknown devices or unsupported events. */
	if (!res || res == TEE_ERROR_ITEM_NOT_FOUND ||
	    res == TEE_ERROR_NOT_SUPPORTED)
		return TEE_SUCCESS;

	mark_device_failed(peer, to_ffa_dev(dev));
	/* Keep draining events for the remaining peer's devices. */
	if (!peer->failed)
		return TEE_SUCCESS;

	return res;
}

/* Set @empty only for a header-only EVENT_POLL response. */
static TEE_Result poll_one_event(struct virtio_ffa_fe_peer *peer, bool *empty)
{
	uint8_t request[VIRTIO_MSG_HEADER_SIZE];
	/* Complete EVENT_POLL response or queued event. */
	uint8_t response[VIRTIO_FFA_MAX_SIZE];
	const struct virtio_msg *msg = (const void *)response;
	size_t size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	*empty = false;

	mutex_lock(&peer->mutex);
	if (peer->failed) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}

	virtio_msg_init_bus(request, sizeof(request),
			    FFA_BUS_MSG_EVENT_POLL, 0, 0);

	res = virtio_ffa_exchange(peer, NULL, request, sizeof(request),
				  response, &size);
	if (res)
		goto out;

	if (!virtio_msg_is_event(msg->msg_id)) {
		/* An empty event queue returns a header-only response. */
		if (size != VIRTIO_MSG_HEADER_SIZE)
			res = TEE_ERROR_BAD_FORMAT;
		else
			*empty = true;
	} else if (virtio_msg_is_bus(msg->type)) {
		res = handle_bus_event(msg, size);
	} else {
		res = handle_transport_event(peer, msg, size);
	}

out:
	if (res)
		mark_peer_failed(peer);

	mutex_unlock(&peer->mutex);

	return res;
}

/* Shared memory area. */

/* Called before device probing or after bus reset, with no active devices. */
static TEE_Result reclaim_area(struct virtio_ffa_fe_peer *peer)
{
	struct virtio_ffa_area *area = &peer->area;
	TEE_Result res = TEE_SUCCESS;

	if (!area->mobj)
		return TEE_SUCCESS;
	/* virtio_msg_bus_deinit() clears memory.va after local users drain. */
	if (peer->bus.memory.va)
		res = TEE_ERROR_BUSY;
	else
		res = ffa_memory_reclaim(area->handle);

	if (res) {
		EMSG("Failed to reclaim memory from peer %#x", peer->endpoint);

		return res;
	}

	mobj_put(area->mobj);
	area->mobj = NULL;

	return TEE_SUCCESS;
}

static TEE_Result share_pages(struct virtio_ffa_fe_peer *peer,
			      struct mobj *mobj)
{
	TEE_Result res = TEE_ERROR_BUSY;
	unsigned int n = 0;

	for (n = 0; n < VIRTIO_FFA_MEMORY_ATTEMPTS; n++) {
		if (n)
			udelay(VIRTIO_FFA_MEMORY_RETRY_US);
		res = ffa_memory_share(mobj, peer->endpoint, 0, true,
				       &peer->area.handle);
		if (res != TEE_ERROR_BUSY)
			break;
	}

	return res;
}

/* Share @mobj as the memory pool for this association. */
static TEE_Result virtio_ffa_share(struct virtio_ffa_fe_peer *peer,
				   struct mobj *mobj)
{
	struct virtio_ffa_msg_area_share_req *req = NULL;
	const struct virtio_ffa_msg_area_resp *resp = NULL;
	/* Complete AREA_SHARE request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	/* Complete AREA_SHARE response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	struct virtio_ffa_area *area = &peer->area;
	struct virtio_mem_region memory = { };
	uint32_t attributes = FFA_BUS_AREA_WRITE |
			      FFA_BUS_AREA_INNER_SHAREABLE |
			      FFA_BUS_AREA_WRITE_BACK | FFA_BUS_AREA_NORMAL |
			      FFA_BUS_AREA_NON_SECURE | FFA_BUS_AREA_RETAIN;
	size_t size = sizeof(response);
	uint16_t result = 0;
	TEE_Result res = TEE_SUCCESS;

	/* The FF-A bus advertises non-secure shared areas. */
	if (!mobj_is_nonsec(mobj))
		return TEE_ERROR_BAD_PARAMETERS;

	if (peer->failed || area->mobj)
		return TEE_ERROR_BAD_STATE;

	memory.size = mobj->size;
	memory.va = mobj_get_va(mobj, 0, memory.size);
	if (!memory.va)
		return TEE_ERROR_BAD_PARAMETERS;
	/* The pool base has the area ID in bits [63:48] and offset zero. */
	memory.address = FFA_BUS_ADDR(VIRTIO_FFA_POOL_AREA_ID, 0);

	res = share_pages(peer, mobj);
	if (res)
		return res;

	area->mobj = mobj_get(mobj);

	req = virtio_msg_init_bus(request, sizeof(request),
				  FFA_BUS_MSG_AREA_SHARE, 0, sizeof(*req));
	req->id = TEE_U16_TO_LITTLE_ENDIAN(VIRTIO_FFA_POOL_AREA_ID);
	req->handle = TEE_U64_TO_LITTLE_ENDIAN(area->handle);
	req->pages = TEE_U32_TO_LITTLE_ENDIAN(mobj->size / SMALL_PAGE_SIZE);
	req->attributes = TEE_U32_TO_LITTLE_ENDIAN(attributes);

	res = virtio_ffa_exchange(peer, NULL, request, sizeof(request),
				  response, &size);
	if (res == TEE_ERROR_SHORT_BUFFER)
		goto bad_format;
	if (res)
		return res;
	if (size != sizeof(response))
		goto bad_format;

	resp = virtio_msg_get_payload(response);
	if (resp->id != req->id)
		goto bad_format;

	result = TEE_U16_FROM_LITTLE_ENDIAN(resp->result);
	if (result == FFA_BUS_RESULT_SUCCESS)
		return virtio_msg_bus_set_memory(&peer->bus, &memory);
	if (result != FFA_BUS_RESULT_ERROR)
		goto bad_format;
	/* FFA_BUS_RESULT_ERROR means the peer did not register the area. */
	res = reclaim_area(peer);
	if (res)
		return res;

	return TEE_ERROR_ACCESS_DENIED;

bad_format:
	mark_peer_failed(peer);

	return TEE_ERROR_BAD_FORMAT;
}

/* Virtio-msg callbacks. */

static TEE_Result exchange(struct virtio_msg_bus *bus,
			   struct virtio_msg_dev *dev,
			   void *request, size_t request_size,
			   void *response, size_t *response_size)
{
	struct virtio_ffa_fe_peer *peer = to_peer(bus);
	struct virtio_msg *msg = request;
	TEE_Result res = TEE_SUCCESS;

	if (virtio_msg_is_response(msg->type) ||
	    (virtio_msg_is_bus(msg->type) &&
	     (msg->msg_id & VIRTIO_MSG_ID_IMPL_DEFINED)))
		return TEE_ERROR_BAD_PARAMETERS;

	mutex_lock(&peer->mutex);
	if (peer->failed)
		res = TEE_ERROR_BAD_STATE;
	else
		res = virtio_ffa_exchange(peer, dev, request, request_size,
					  response, response_size);
	mutex_unlock(&peer->mutex);

	return res;
}

static TEE_Result send_peer_event(struct virtio_msg_dev *dev,
				  const void *event, size_t size)
{
	/* Complete event message. */
	uint8_t request[VIRTIO_FFA_MAX_SIZE];
	size_t response_size = 0;

	if (size < VIRTIO_MSG_HEADER_SIZE || size > sizeof(request))
		return TEE_ERROR_BAD_PARAMETERS;

	/* The carrier assigns a token to the outgoing event. */
	memcpy(request, event, size);

	return exchange(dev->bus, dev, request, size, NULL, &response_size);
}

/* Peer bus lifecycle. */

static TEE_Result virtio_ffa_init(struct virtio_ffa_fe_peer *peer,
				  uint16_t endpoint)
{
	const struct virtio_msg_bus_config config = {
		.revision = VIRTIO_MSG_REVISION,
		.max_size = VIRTIO_FFA_MAX_SIZE,
	};
	static const struct virtio_msg_ops ops = {
		.exchange = exchange,
		.send_event = send_peer_event,
	};
	TEE_Result res = TEE_SUCCESS;

	peer->endpoint = endpoint;
	peer->notification_id = VIRTIO_FFA_NO_NOTIF;
	peer->state = PEER_PROBING;

	res = virtio_msg_bus_init(&peer->bus, &config, &ops);
	if (res)
		return res;

	mutex_init(&peer->mutex);

	return TEE_SUCCESS;
}

/* Negotiate the bus version and transport revision with @peer. */
static TEE_Result virtio_ffa_negotiate(struct virtio_ffa_fe_peer *peer)
{
	struct virtio_ffa_msg_version_req *req = NULL;
	const struct virtio_ffa_msg_version_resp *resp = NULL;
	/* Complete VERSION request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	/* Complete VERSION response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	const uint32_t required = FFA_BUS_F_DIRECT_RECV | FFA_BUS_F_NOTIF_SEND;
	uint32_t protocol = 0;
	uint32_t features = 0;
	size_t size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	req = virtio_msg_init_bus(request, sizeof(request), FFA_BUS_MSG_VERSION,
				  0, sizeof(*req));
	req->bus_version = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_FFA_VERSION);
	req->transport_revision = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_MSG_REVISION);
	req->protocol_version =
		TEE_U32_TO_LITTLE_ENDIAN(thread_spmc_get_ffa_version());

	peer->reset_required = true;

	res = virtio_ffa_exchange(peer, NULL, request, sizeof(request),
				  response, &size);
	if (res == TEE_ERROR_SHORT_BUFFER)
		return TEE_ERROR_BAD_FORMAT;
	if (res)
		return res;
	if (size != sizeof(response))
		return TEE_ERROR_BAD_FORMAT;

	resp = virtio_msg_get_payload(response);
	if (resp->bus_version != req->bus_version ||
	    resp->transport_revision != req->transport_revision) {
		/* A counterproposal or rejection creates no association. */
		peer->reset_required = false;

		return TEE_ERROR_NOT_SUPPORTED;
	}

	protocol = TEE_U32_FROM_LITTLE_ENDIAN(resp->protocol_version);
	/* Require a valid FF-A protocol version of at least 1.2. */
	if (protocol < FFA_VERSION_1_2 || protocol & BIT32(31))
		return TEE_ERROR_NOT_SUPPORTED;

	features = TEE_U32_FROM_LITTLE_ENDIAN(resp->bus_features);
	/* Require direct messaging and notification-assisted polling. */
	if ((features & required) != required)
		return TEE_ERROR_NOT_SUPPORTED;

	/* The frontend requires one shared area for its memory pool. */
	if (!resp->max_areas)
		return TEE_ERROR_NOT_SUPPORTED;

	return TEE_SUCCESS;
}

/* Probe the @count devices in @dev_nums. */
static TEE_Result virtio_ffa_probe_devices(struct virtio_ffa_fe_peer *peer,
					   const uint16_t *dev_nums,
					   size_t count)
{
	struct virtio_ffa_fe_dev *dev = NULL;
	bool peer_failed = false;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	for (n = 0; n < count; n++) {
		dev = calloc(1, sizeof(*dev));
		if (!dev)
			return TEE_ERROR_OUT_OF_MEMORY;

		res = virtio_msg_dev_init(&dev->dev, &peer->bus, dev_nums[n],
					  QUEUE_SIZE);
		if (!res) {
			res = virtio_msg_dev_start(&dev->dev);
			if (!res)
				continue;

			virtio_msg_dev_deinit(&dev->dev);
		}
		free(dev);

		/* Keep probing if peer is healthy. */
		mutex_lock(&peer->mutex);
		peer_failed = peer->failed;
		mutex_unlock(&peer->mutex);
		if (peer_failed)
			return res;

		DMSG("FF-A peer %#x device %u unavailable: %#"PRIx32,
		     peer->endpoint, dev_nums[n], res);
	}

	return TEE_SUCCESS;
}

static TEE_Result send_reset_request(struct virtio_ffa_fe_peer *peer)
{
	const struct virtio_ffa_msg_result_resp *resp = NULL;
	uint8_t request[VIRTIO_MSG_HEADER_SIZE];
	/* Complete RESET response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	size_t size = sizeof(response);
	uint16_t result = 0;
	TEE_Result res = TEE_SUCCESS;

	virtio_msg_init_bus(request, sizeof(request), FFA_BUS_MSG_RESET, 0, 0);

	for (;;) {
		res = virtio_ffa_exchange(peer, NULL, request, sizeof(request),
					  response, &size);
		if (res == TEE_ERROR_SHORT_BUFFER)
			return TEE_ERROR_BAD_FORMAT;
		if (res)
			return res;
		if (size != sizeof(response))
			return TEE_ERROR_BAD_FORMAT;

		resp = virtio_msg_get_payload(response);
		result = TEE_U16_FROM_LITTLE_ENDIAN(resp->result);
		if (result == FFA_BUS_RESULT_SUCCESS)
			return TEE_SUCCESS;
		if (result == FFA_BUS_RESULT_ERROR)
			return TEE_ERROR_GENERIC;
		if (result != FFA_BUS_RESULT_BUSY)
			return TEE_ERROR_BAD_FORMAT;

		/* Retry while the peer is completing the reset. */
		udelay(VIRTIO_FFA_BUSY_DELAY_US);
	}
}

/* Called in PEER_CLOSING with owner_lock held and all devices removed. */
static TEE_Result virtio_ffa_reset(struct virtio_ffa_fe_peer *peer)
{
	TEE_Result reclaim_res = TEE_SUCCESS;
	TEE_Result res = TEE_SUCCESS;

	mutex_lock(&peer->mutex);

	/* Reset only if a bus association may still exist. */
	if (peer->reset_required) {
		res = send_reset_request(peer);
		if (res)
			goto out;

		peer->reset_required = false;
	}

	res = unbind_notification(peer);
	reclaim_res = reclaim_area(peer);
	if (!res)
		res = reclaim_res;

out:
	mutex_unlock(&peer->mutex);

	return res;
}

/* Queue memory pool. */

#define PEER_PAGES	16
/* FF-A manifest attributes for read-write, non-secure memory. */
#define MANIFEST_RW_NS	(BIT32(0) | BIT32(1) | BIT32(3))

static tee_mm_pool_t virtio_ffa_page_pool;
/* Non-secure pool pages stay mapped for the lifetime of the object. */
struct mobj_virtio_ffa {
	struct mobj mobj;
	tee_mm_entry_t *pages;
	tee_mm_entry_t *mapping;
};

static struct mobj_virtio_ffa *to_mobj_virtio_ffa(struct mobj *mobj)
{
	return container_of(mobj, struct mobj_virtio_ffa, mobj);
}

static void *mobj_virtio_ffa_get_va(struct mobj *mobj, size_t offs, size_t len)
{
	struct mobj_virtio_ffa *mem = to_mobj_virtio_ffa(mobj);

	if (!mobj_check_offset_and_len(mobj, offs, len))
		return NULL;

	return (void *)(tee_mm_get_smem(mem->mapping) + offs);
}

static TEE_Result mobj_virtio_ffa_get_pa(struct mobj *mobj, size_t offs,
					 size_t granule, paddr_t *pa)
{
	struct mobj_virtio_ffa *mem = to_mobj_virtio_ffa(mobj);

	if (offs >= mobj->size || (granule && granule != SMALL_PAGE_SIZE))
		return TEE_ERROR_BAD_PARAMETERS;

	if (granule)
		offs = ROUNDDOWN2(offs, granule);
	*pa = tee_mm_get_smem(mem->pages) + offs;

	return TEE_SUCCESS;
}

static TEE_Result mobj_virtio_ffa_get_mem_type(struct mobj *mobj __unused,
					       uint32_t *type)
{
	*type = TEE_MATTR_MEM_TYPE_CACHED;

	return TEE_SUCCESS;
}

static bool mobj_virtio_ffa_matches(struct mobj *mobj __unused,
				    enum buf_is_attr attr)
{
	return attr == CORE_MEM_NON_SEC;
}

static void mobj_virtio_ffa_free(struct mobj *mobj)
{
	struct mobj_virtio_ffa *mem = to_mobj_virtio_ffa(mobj);

	core_mmu_unmap_pages(tee_mm_get_smem(mem->mapping),
			     mobj->size / SMALL_PAGE_SIZE);
	tee_mm_free(mem->mapping);
	tee_mm_free(mem->pages);
	free(mem);
}

static const struct mobj_ops mobj_virtio_ffa_ops = {
	.get_va = mobj_virtio_ffa_get_va,
	.get_pa = mobj_virtio_ffa_get_pa,
	.get_mem_type = mobj_virtio_ffa_get_mem_type,
	.matches = mobj_virtio_ffa_matches,
	.free = mobj_virtio_ffa_free,
};

static struct mobj *mobj_virtio_ffa_alloc(size_t num_pages)
{
	struct mobj_virtio_ffa *mem = NULL;
	size_t size = 0;
	vaddr_t va = 0;

	if (!num_pages || MUL_OVERFLOW(num_pages, SMALL_PAGE_SIZE, &size))
		return NULL;

	mem = calloc(1, sizeof(*mem));
	if (!mem)
		return NULL;

	mem->pages = tee_mm_alloc(&virtio_ffa_page_pool, size);
	if (!mem->pages)
		goto err;
	mem->mapping = tee_mm_alloc(&core_virt_shm_pool, size);
	if (!mem->mapping)
		goto err;

	va = tee_mm_get_smem(mem->mapping);
	if (core_mmu_map_contiguous_pages(va, tee_mm_get_smem(mem->pages),
					  num_pages, MEM_AREA_RAM_NSEC))
		goto err;

	memset((void *)va, 0, size);
	mem->mobj.ops = &mobj_virtio_ffa_ops;
	mem->mobj.size = size;
	mem->mobj.phys_granule = SMALL_PAGE_SIZE;
	refcount_set(&mem->mobj.refc, 1);

	return &mem->mobj;

err:
	tee_mm_free(mem->mapping);
	tee_mm_free(mem->pages);
	free(mem);

	return NULL;
}

/* Initialize the non-secure memory pool shared with device endpoints. */
static TEE_Result init_pool(const void *fdt)
{
	int regions = -1;
	int node = -1;
	uint64_t base = 0;
	uint64_t pages = 0;
	uint64_t attrs = 0;
	size_t size = 0;
	paddr_t end = 0;

	regions = fdt_path_offset(fdt, "/memory-regions");
	if (regions == -FDT_ERR_NOTFOUND)
		return TEE_ERROR_ITEM_NOT_FOUND;
	if (regions < 0 ||
	    fdt_node_check_compatible(fdt, regions,
				      "arm,ffa-manifest-memory-regions"))
		return TEE_ERROR_BAD_FORMAT;

	node = fdt_subnode_offset(fdt, regions, "virtio-pool");
	if (node == -FDT_ERR_NOTFOUND)
		return TEE_ERROR_ITEM_NOT_FOUND;
	if (node < 0)
		return TEE_ERROR_BAD_FORMAT;

	if (dt_getprop_as_number(fdt, node, "attributes", &attrs) ||
	    dt_getprop_as_number(fdt, node, "base-address", &base) ||
	    dt_getprop_as_number(fdt, node, "pages-count", &pages))
		return TEE_ERROR_BAD_FORMAT;

	/* Require writable non-secure memory for at least one peer. */
	if (attrs != MANIFEST_RW_NS || pages < PEER_PAGES ||
	    !IS_ALIGNED(base, SMALL_PAGE_SIZE))
		return TEE_ERROR_BAD_PARAMETERS;

	if (MUL_OVERFLOW(pages, SMALL_PAGE_SIZE, &size) ||
	    size > UINT32_MAX || ADD_OVERFLOW(base, size - 1, &end))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!core_pbuf_is(CORE_MEM_NON_SEC, base, size))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!tee_mm_init(&virtio_ffa_page_pool, base, size, SMALL_PAGE_SHIFT,
			 TEE_MM_POOL_NO_FLAGS))
		return TEE_ERROR_OUT_OF_MEMORY;

	return TEE_SUCCESS;
}

static TEE_Result setup_peer_devices(struct virtio_ffa_fe_peer *peer,
				     const uint16_t *dev_nums, size_t count)
{
	struct mobj *mobj = NULL;
	TEE_Result res = TEE_SUCCESS;

	mobj = mobj_virtio_ffa_alloc(PEER_PAGES);
	if (!mobj)
		return TEE_ERROR_OUT_OF_MEMORY;

	res = virtio_ffa_share(peer, mobj);
	if (!res)
		res = virtio_ffa_probe_devices(peer, dev_nums, count);
	/* Drop our reference. The shared area keeps its own until reclaim. */
	mobj_put(mobj);

	return res;
}

/* Peer discovery. */

static TEE_Result enumerate_devices(struct virtio_ffa_fe_peer *peer,
				    uint16_t **dev_nums, size_t *count)
{
	TEE_Result res = TEE_SUCCESS;

	*count = 0;
	/* Query the device count before allocating the device number array. */
	res = virtio_msg_bus_get_devices(&peer->bus, NULL, count);
	if (res == TEE_ERROR_SHORT_BUFFER) {
		*dev_nums = calloc(*count, sizeof(**dev_nums));
		if (!*dev_nums)
			return TEE_ERROR_OUT_OF_MEMORY;

		res = virtio_msg_bus_get_devices(&peer->bus, *dev_nums, count);
	}

	/* Skip peers that advertise no devices. */
	if (!res && !*count)
		return TEE_ERROR_ITEM_NOT_FOUND;

	return res;
}

/* Keep the peer until reset, unbinding and memory reclaim succeed. */
static void teardown_peer(struct virtio_ffa_fe_peer *peer)
{
	struct virtio_msg_dev *msg = NULL;
	TEE_Result res = TEE_SUCCESS;

	while ((msg = TAILQ_LAST(&peer->bus.devices, virtio_msg_devices))) {
		virtio_msg_dev_deinit(msg);

		free(to_ffa_dev(msg));
	}

	virtio_msg_bus_deinit(&peer->bus);

	res = virtio_ffa_reset(peer);
	if (res) {
		DMSG("FF-A peer %#x teardown: %#"PRIx32, peer->endpoint, res);
		return;
	}

	mutex_destroy(&peer->mutex);
	TAILQ_REMOVE(&fe_peers, peer, link);
	free(peer);
}

/* Establish an association with @id and probe its devices. */
static TEE_Result setup_peer(uint16_t id)
{
	struct virtio_ffa_fe_peer *peer = NULL;
	uint16_t *dev_nums = NULL;
	size_t dev_count = 0;
	TEE_Result res = TEE_SUCCESS;

	peer = calloc(1, sizeof(*peer));
	if (!peer)
		return TEE_ERROR_OUT_OF_MEMORY;

	res = virtio_ffa_init(peer, id);
	if (res) {
		free(peer);
		return res;
	}

	TAILQ_INSERT_TAIL(&fe_peers, peer, link);
	/* Once negotiation starts, cleanup may require a bus reset. */
	res = virtio_ffa_negotiate(peer);
	if (res)
		goto out;

	res = enumerate_devices(peer, &dev_nums, &dev_count);
	if (res)
		goto out;

	res = virtio_ffa_enable_events(peer);
	if (res)
		goto out;

	res = setup_peer_devices(peer, dev_nums, dev_count);

out:
	free(dev_nums);

	/* Drivers may have reported failures during device probing. */
	mutex_lock(&peer->mutex);
	if (!res) {
		if (peer->failed)
			res = TEE_ERROR_BAD_STATE;
		else if (!has_live_device(peer))
			res = TEE_ERROR_ITEM_NOT_FOUND;
	}

	if (res)
		peer->state = PEER_CLOSING;
	else
		peer->state = PEER_ACTIVE;
	mutex_unlock(&peer->mutex);

	if (res)
		teardown_peer(peer);

	return res;
}

static TEE_Result discover_peers(void)
{
	struct ffa_service_partition *parts = NULL;
	size_t count = 0;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	res = ffa_service_discover(device_uuid, NULL, &count);
	if (res == TEE_ERROR_SHORT_BUFFER) {
		parts = calloc(count, sizeof(*parts));
		if (!parts)
			return TEE_ERROR_OUT_OF_MEMORY;
		res = ffa_service_discover(device_uuid, parts, &count);
	}
	if (res && res != TEE_ERROR_ITEM_NOT_FOUND)
		goto out;

	for (n = 0; n < count; n++) {
		uint16_t id = parts[n].id;

		if (id == thread_spmc_get_endpoint_id() ||
		    !(parts[n].properties & FFA_PART_PROP_DIRECT_REQ2_RECV))
			continue;

		if (find_peer(id))
			continue;

		res = setup_peer(id);
		if (res)
			DMSG("FF-A peer %#x setup: %#"PRIx32, id, res);
	}

	/* Individual peer failures do not invalidate discovery. */
	res = TEE_SUCCESS;

out:
	free(parts);

	return res;
}

/* Event polling. */

/* Drain events until the queue is empty or polling fails. */
static void event_notification(uint16_t sender, unsigned int bit,
			       void *data __unused)
{
	struct virtio_ffa_fe_peer *peer = NULL;
	bool empty = false;

	mutex_lock(&owner_lock);
	peer = find_peer(sender);
	if (!peer || peer->notification_id != bit)
		goto out;

	/* Retry teardown if a pending notification prevented unbinding. */
	if (peer->state == PEER_CLOSING) {
		teardown_peer(peer);
		goto out;
	}

	do {
		if (poll_one_event(peer, &empty))
			break;
	} while (!empty);

out:
	mutex_unlock(&owner_lock);
}

static bool manifest_has_driver_uuid(const void *fdt)
{
	static const uint32_t uuid[4] = VIRTIO_FFA_DRIVER_UUID;
	const fdt32_t *ids = NULL;
	int len = 0;
	size_t n = 0;

	ids = fdt_getprop(fdt, 0, "uuid", &len);
	while (ids && len >= (int)sizeof(uuid)) {
		for (n = 0; n < ARRAY_SIZE(uuid); n++)
			if (fdt32_to_cpu(ids[n]) != uuid[n])
				break;

		if (n == ARRAY_SIZE(uuid))
			return true;

		ids += ARRAY_SIZE(uuid);
		len -= sizeof(uuid);
	}

	return false;
}

static TEE_Result init_frontend(void)
{
	const void *fdt = get_manifest_dt();
	TEE_Result res = TEE_SUCCESS;

	if (!fdt || !manifest_has_driver_uuid(fdt))
		return TEE_SUCCESS;

	if (!IS_ENABLED(CFG_FFA_NOTIF))
		return TEE_ERROR_NOT_SUPPORTED;

	res = init_pool(fdt);
	if (res)
		return res;

	/* The backend must finish initialization before discovery. */
	mutex_lock(&owner_lock);
	res = discover_peers();
	mutex_unlock(&owner_lock);

	return res;
}
driver_init_late(init_frontend);
