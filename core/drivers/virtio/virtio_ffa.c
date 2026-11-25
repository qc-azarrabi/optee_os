// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <ffa.h>
#include <kernel/delay.h>
#include <kernel/ffa_service.h>
#include <kernel/thread_spmc.h>
#include <kernel/spinlock.h>
#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

#define DIRECT_ATTEMPTS		8
#define RESUME_ATTEMPTS		32
#define RESET_ATTEMPTS		32
#define EXCHANGE_TIMEOUT_US	100000
#define BUSY_DELAY_US		50
#define YIELD_DELAY_US		1000

static const uint32_t device_uuid[4] = VIRTIO_FFA_DEVICE_UUID;

static unsigned int associations_lock;
static SLIST_HEAD(, virtio_ffa) associations =
	SLIST_HEAD_INITIALIZER(associations);

/* Caller holds associations_lock. */
static struct virtio_ffa *find_association(uint16_t endpoint)
{
	struct virtio_ffa *ffa = NULL;

	SLIST_FOREACH(ffa, &associations, link)
		if (ffa->endpoint == endpoint)
			return ffa;
	return NULL;
}

static TEE_Result ffa_error(uint32_t error)
{
	switch ((int32_t)error) {
	case FFA_BUSY:
	case FFA_RETRY:
		return TEE_ERROR_BUSY;
	case FFA_NOT_SUPPORTED:
		return TEE_ERROR_NOT_SUPPORTED;
	case FFA_INVALID_PARAMETERS:
		return TEE_ERROR_BAD_PARAMETERS;
	case FFA_DENIED:
		return TEE_ERROR_ACCESS_DENIED;
	case FFA_NO_MEMORY:
		return TEE_ERROR_OUT_OF_MEMORY;
	case FFA_ABORTED:
		return TEE_ERROR_TARGET_DEAD;
	default:
		return TEE_ERROR_GENERIC;
	}
}

/* Resume accepted calls with RUN; retain state until completion. */
static TEE_Result resume_call(struct virtio_ffa *ffa, uint64_t deadline)
{
	size_t n = 0;

	for (n = 0; n < RESUME_ATTEMPTS; n++) {
		struct thread_smc_1_2_regs args = {
			.a0 = FFA_RUN,
			.a1 = ffa->resume_target,
		};

		if (timeout_elapsed(deadline))
			return TEE_ERROR_BUSY;
		if (ffa->regs.a0 == FFA_MSG_YIELD)
			udelay(YIELD_DELAY_US);
		thread_smccc_1_2(&args);
		ffa->regs = args;
		if (args.a0 == FFA_INTERRUPT || args.a0 == FFA_MSG_YIELD) {
			ffa->resume_target = args.a1;
			continue;
		}
		if (args.a0 == FFA_ERROR) {
			if ((int32_t)args.a2 == FFA_BUSY) {
				udelay(BUSY_DELAY_US);
				continue;
			}
			if ((int32_t)args.a2 == FFA_ABORTED)
				ffa->pending = false;
			/* Other RUN errors do not confirm termination. */
			return ffa_error(args.a2);
		}
		if (args.a0 != FFA_MSG_SEND_DIRECT_RESP2)
			return TEE_ERROR_BAD_FORMAT;
		ffa->pending = false;
		return TEE_SUCCESS;
	}
	return TEE_ERROR_BUSY;
}

static bool empty_payload(const struct thread_smc_1_2_regs *args)
{
	size_t n = 0;

	for (n = 4; n < ARRAY_SIZE(args->a); n++)
		if (args->a[n])
			return false;
	return true;
}

static TEE_Result direct_exchange(struct virtio_ffa *ffa, const void *request,
				  size_t size, void *response)
{
	uint64_t deadline = timeout_init_us(EXCHANGE_TIMEOUT_US);
	uint16_t source = thread_spmc_get_endpoint_id();
	size_t n = 0;

	if (ffa->pending)
		return TEE_ERROR_BAD_STATE;
	for (n = 0; n < DIRECT_ATTEMPTS; n++) {
		struct thread_smc_1_2_regs args = { };
		TEE_Result res = TEE_SUCCESS;

		if (timeout_elapsed(deadline))
			break;
		virtio_ffa_encode_regs(request, size, args.a + 4);
		ffa->touched = true;
		ffa_service_call(ffa->endpoint, device_uuid, &args);
		ffa->regs = args;
		if (args.a0 == FFA_INTERRUPT || args.a0 == FFA_MSG_YIELD) {
			ffa->pending = true;
			ffa->resume_target = args.a1;
			res = resume_call(ffa, deadline);
			if (res)
				return res;
		}
		if (ffa->regs.a0 == FFA_ERROR) {
			/* Direct-request BUSY means no work was accepted. */
			if ((int32_t)ffa->regs.a2 != FFA_BUSY)
				return ffa_error(ffa->regs.a2);
		} else {
			if (ffa->regs.a0 != FFA_MSG_SEND_DIRECT_RESP2 ||
			    ffa->regs.a1 !=
			    ((uint32_t)ffa->endpoint << 16 | source))
				return TEE_ERROR_BAD_FORMAT;
			if (!empty_payload(&ffa->regs)) {
				virtio_ffa_decode_regs(ffa->regs.a + 4,
						       response);
				return TEE_SUCCESS;
			}
		}
		udelay(BUSY_DELAY_US);
	}
	return TEE_ERROR_BUSY;
}

static TEE_Result bus_error(const uint8_t *response, const void *request)
{
	const struct virtio_ffa_msg_error_resp *error =
		virtio_msg_get_payload(response);

	if (memcmp(error->failed_header, request,
		   sizeof(error->failed_header)))
		return TEE_ERROR_BAD_FORMAT;
	switch (TEE_U16_FROM_LITTLE_ENDIAN(error->code)) {
	case FFA_BUS_ERR_UNSUPPORTED:
	case FFA_BUS_ERR_TRANSPORT_REJECTED:
		return TEE_ERROR_NOT_SUPPORTED;
	case FFA_BUS_ERR_STATE:
		return TEE_ERROR_BAD_STATE;
	case FFA_BUS_ERR_DEVICE:
		return TEE_ERROR_ITEM_NOT_FOUND;
	case FFA_BUS_ERR_MALFORMED:
		return TEE_ERROR_BAD_FORMAT;
	default:
		return TEE_ERROR_GENERIC;
	}
}

TEE_Result virtio_ffa_exchange(struct virtio_ffa *ffa, void *request,
			       size_t request_size, void *response,
			       size_t *response_size)
{
	uint8_t data[VIRTIO_FFA_PAYLOAD_SIZE] = { };
	struct virtio_msg *msg = request;
	struct virtio_msg_header sent = { };
	struct virtio_msg_header received = { };
	TEE_Result res = TEE_SUCCESS;

	res = virtio_msg_read_header(request, request_size, VIRTIO_FFA_MAX_SIZE,
				     &sent);
	if (res || sent.type & VIRTIO_MSG_TYPE_RESPONSE)
		return TEE_ERROR_BAD_PARAMETERS;
	sent.token = ffa->next_token++;
	msg->type = sent.type;
	msg->token = TEE_U16_TO_LITTLE_ENDIAN(sent.token);
	res = direct_exchange(ffa, request, sent.msg_size, data);
	if (res)
		goto fail;
	res = virtio_msg_read_header(data, sizeof(data), VIRTIO_FFA_MAX_SIZE,
				     &received);
	if (res)
		goto fail;
	if (received.type == (VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE) &&
	    received.msg_id == FFA_BUS_MSG_ERROR) {
		if (received.msg_size !=
		    VIRTIO_MSG_SIZE(sizeof(struct virtio_ffa_msg_error_resp))) {
			res = TEE_ERROR_BAD_FORMAT;
			goto fail;
		}
		res = bus_error(data, request);
		if (res == TEE_ERROR_BAD_FORMAT || res == TEE_ERROR_BAD_STATE)
			goto fail;
		return res;
	}
	if (virtio_msg_is_event(&sent)) {
		if (received.type !=
		    (VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE) ||
		    received.msg_id ||
		    received.msg_size != VIRTIO_MSG_HEADER_SIZE) {
			res = TEE_ERROR_BAD_FORMAT;
			goto fail;
		}
		*response_size = 0;
		return TEE_SUCCESS;
	}
	if (sent.type == VIRTIO_MSG_TYPE_BUS &&
	    sent.msg_id == FFA_BUS_MSG_EVENT_POLL &&
	    virtio_msg_is_event(&received))
		goto copy;
	if (received.type != (sent.type | VIRTIO_MSG_TYPE_RESPONSE) ||
	    received.msg_id != sent.msg_id ||
	    (!(sent.type & VIRTIO_MSG_TYPE_BUS) &&
	     received.dev_num != sent.dev_num) ||
	    received.token != sent.token) {
		res = TEE_ERROR_BAD_FORMAT;
		goto fail;
	}
copy:
	if (*response_size < received.msg_size) {
		*response_size = received.msg_size;
		return TEE_ERROR_SHORT_BUFFER;
	}
	memcpy(response, data, received.msg_size);
	*response_size = received.msg_size;
	return TEE_SUCCESS;
fail:
	ffa->failed = true;
	return res;
}

TEE_Result virtio_ffa_init(struct virtio_ffa *ffa, uint16_t endpoint)
{
	const struct virtio_msg_bus_config config = {
		.revision = VIRTIO_MSG_REVISION,
		.max_size = VIRTIO_FFA_MAX_SIZE,
	};
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	if (thread_spmc_get_ffa_version() < FFA_VERSION_1_2 ||
	    endpoint == thread_spmc_get_endpoint_id())
		return TEE_ERROR_NOT_SUPPORTED;
	*ffa = (struct virtio_ffa){
		.endpoint = endpoint,
	};
	res = virtio_msg_bus_init(&ffa->bus, &config, &virtio_ffa_msg_ops,
				  true);
	if (res)
		return res;
	mutex_init(&ffa->mutex);
	TAILQ_INIT(&ffa->areas);
	exceptions = cpu_spin_lock_xsave(&associations_lock);
	if (find_association(endpoint))
		res = TEE_ERROR_ACCESS_CONFLICT;
	else
		SLIST_INSERT_HEAD(&associations, ffa, link);
	cpu_spin_unlock_xrestore(&associations_lock, exceptions);
	if (res)
		mutex_destroy(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_negotiate(struct virtio_ffa *ffa)
{
	struct virtio_ffa_msg_version_req *req = NULL;
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	const struct virtio_ffa_msg_version_resp *resp =
		virtio_msg_get_payload(response);
	uint32_t version = 0;
	uint32_t features = 0;
	bool touched = false;
	size_t size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	mutex_lock(&ffa->mutex);
	if (ffa->failed || ffa->pending) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	req = virtio_msg_init_bus(request, sizeof(request), FFA_BUS_MSG_VERSION,
				  0, sizeof(*req));
	if (!req) {
		res = TEE_ERROR_BAD_PARAMETERS;
		goto out;
	}
	req->bus_version = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_FFA_VERSION);
	req->transport_revision = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_MSG_REVISION);
	req->protocol_version =
		TEE_U32_TO_LITTLE_ENDIAN(thread_spmc_get_ffa_version());
	touched = ffa->touched;
	res = virtio_ffa_exchange(ffa, request, sizeof(request), response,
				  &size);
	if (res)
		goto out;
	if (size != VIRTIO_MSG_SIZE(sizeof(*resp))) {
		ffa->failed = true;
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->bus_version) !=
	    VIRTIO_FFA_VERSION ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->transport_revision) !=
	    VIRTIO_MSG_REVISION) {
		/* A counterproposal or rejection creates no association. */
		ffa->touched = touched;
		res = TEE_ERROR_NOT_SUPPORTED;
		goto out;
	}
	version = TEE_U32_FROM_LITTLE_ENDIAN(resp->protocol_version);
	features = TEE_U32_FROM_LITTLE_ENDIAN(resp->bus_features);
	ffa->max_areas = TEE_U16_FROM_LITTLE_ENDIAN(resp->max_areas);
	if (version < FFA_VERSION_1_2 ||
	    (version & BIT32(31)) ||
	    !(features & FFA_BUS_F_DIRECT_RECV)) {
		ffa->failed = true;
		res = TEE_ERROR_NOT_SUPPORTED;
		goto out;
	}
	ffa->negotiated = true;
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_get_devices(struct virtio_ffa *ffa, uint16_t *devices,
				  size_t *count)
{
	TEE_Result res = TEE_SUCCESS;

	if (!devices && *count)
		return TEE_ERROR_BAD_PARAMETERS;
	/* The owner excludes association reset throughout discovery. */
	res = virtio_msg_bus_get_devices(&ffa->bus, devices, count);
	if (res == TEE_ERROR_BAD_FORMAT || res == TEE_ERROR_BUSY) {
		mutex_lock(&ffa->mutex);
		ffa->failed = true;
		mutex_unlock(&ffa->mutex);
	}
	return res;
}

TEE_Result virtio_ffa_enable_events(struct virtio_ffa *ffa)
{
	struct virtio_ffa_msg_event_configure_req *req = NULL;
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	const struct virtio_ffa_msg_result_resp *resp =
		virtio_msg_get_payload(response);
	size_t size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	mutex_lock(&ffa->mutex);
	if (!ffa->negotiated || ffa->failed || ffa->pending ||
	    ffa->events_enabled) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	req = virtio_msg_init_bus(request, sizeof(request),
				  FFA_BUS_MSG_EVENT_CONFIGURE, 0, sizeof(*req));
	if (!req) {
		res = TEE_ERROR_BAD_PARAMETERS;
		goto out;
	}
	req->delivery = FFA_BUS_EVENT_DELIV_POLL;
	res = virtio_ffa_exchange(ffa, request, sizeof(request), response,
				  &size);
	if (res)
		goto out;
	if (size != VIRTIO_MSG_SIZE(sizeof(*resp)) ||
	    TEE_U16_FROM_LITTLE_ENDIAN(resp->result) > FFA_BUS_RESULT_ERROR) {
		ffa->failed = true;
		res = TEE_ERROR_BAD_FORMAT;
		goto out;
	}
	if (TEE_U16_FROM_LITTLE_ENDIAN(resp->result) == FFA_BUS_RESULT_ERROR) {
		res = TEE_ERROR_NOT_SUPPORTED;
		goto out;
	}
	ffa->events_enabled = true;
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_poll_event(struct virtio_ffa *ffa, void *event,
				 size_t *size)
{
	uint8_t request[VIRTIO_MSG_HEADER_SIZE];
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	struct virtio_msg_header header = { };
	size_t response_size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	if (*size < VIRTIO_FFA_MAX_SIZE) {
		*size = VIRTIO_FFA_MAX_SIZE;
		return TEE_ERROR_SHORT_BUFFER;
	}
	mutex_lock(&ffa->mutex);
	if (!ffa->events_enabled || ffa->failed || ffa->pending) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	if (!virtio_msg_init_bus(request, sizeof(request),
				 FFA_BUS_MSG_EVENT_POLL, 0, 0)) {
		res = TEE_ERROR_BAD_PARAMETERS;
		goto out;
	}
	res = virtio_ffa_exchange(ffa, request, sizeof(request), response,
				  &response_size);
	if (res)
		goto out;
	virtio_msg_read_header(response, response_size, VIRTIO_FFA_MAX_SIZE,
			       &header);
	if (virtio_msg_is_event(&header)) {
		struct virtio_msg_bus_device_event_info device_event = { };

		res = virtio_msg_bus_read_device_event(response, response_size,
						       VIRTIO_FFA_MAX_SIZE,
						       &device_event);
		if (res && res != TEE_ERROR_NOT_SUPPORTED) {
			ffa->failed = true;
			goto out;
		}
		res = TEE_SUCCESS;
		if (header.type == VIRTIO_MSG_TYPE_BUS &&
		    header.msg_id == FFA_BUS_EVENT_AREA_RELEASE) {
			res = virtio_ffa_area_event(ffa, response,
						    response_size);
			if (res) {
				ffa->failed = true;
				goto out;
			}
		}
		memcpy(event, response, response_size);
		*size = response_size;
	} else if (response_size == 8) {
		*size = 0;
		res = TEE_ERROR_ITEM_NOT_FOUND;
	} else {
		ffa->failed = true;
		res = TEE_ERROR_BAD_FORMAT;
	}
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_request(struct virtio_ffa *ffa, const void *request,
			      size_t request_size, void *response,
			      size_t *response_size)
{
	uint8_t data[VIRTIO_FFA_MAX_SIZE] = { };
	struct virtio_msg_header header = { };
	TEE_Result res = TEE_SUCCESS;

	res = virtio_msg_read_header(request, request_size, VIRTIO_FFA_MAX_SIZE,
				     &header);
	if (res || (header.type != 0 && header.type != VIRTIO_MSG_TYPE_BUS) ||
	    (header.type == VIRTIO_MSG_TYPE_BUS &&
	     (header.msg_id & VIRTIO_MSG_ID_IMPL_DEFINED)))
		return TEE_ERROR_BAD_PARAMETERS;
	memcpy(data, request, header.msg_size);
	mutex_lock(&ffa->mutex);
	if (!ffa->negotiated || ffa->failed || ffa->pending)
		res = TEE_ERROR_BAD_STATE;
	else
		res = virtio_ffa_exchange(ffa, data, header.msg_size, response,
					  response_size);
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_reset(struct virtio_ffa *ffa)
{
	uint64_t deadline = timeout_init_us(EXCHANGE_TIMEOUT_US);
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	mutex_lock(&ffa->mutex);
	if (ffa->pending) {
		res = resume_call(ffa, deadline);
		if (res)
			goto out;
	}
	for (n = 0; n < RESET_ATTEMPTS; n++) {
		uint8_t request[VIRTIO_MSG_HEADER_SIZE];
		uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
		const struct virtio_ffa_msg_result_resp *resp =
			virtio_msg_get_payload(response);
		size_t size = sizeof(response);
		uint16_t result = 0;

		if (timeout_elapsed(deadline)) {
			res = TEE_ERROR_BUSY;
			break;
		}
		if (!virtio_msg_init_bus(request, sizeof(request),
					 FFA_BUS_MSG_RESET, 0, 0)) {
			res = TEE_ERROR_BAD_PARAMETERS;
			break;
		}
		res = virtio_ffa_exchange(ffa, request, sizeof(request),
					  response,
					  &size);
		if (res)
			break;
		if (size != VIRTIO_MSG_SIZE(sizeof(*resp))) {
			res = TEE_ERROR_BAD_FORMAT;
			break;
		}
		result = TEE_U16_FROM_LITTLE_ENDIAN(resp->result);
		if (result == FFA_BUS_RESULT_SUCCESS) {
			ffa->negotiated = false;
			ffa->events_enabled = false;
			ffa->failed = false;
			ffa->touched = false;
			ffa->next_token = 0;
			virtio_ffa_areas_reset(ffa);
			res = virtio_ffa_areas_reclaim(ffa);
			goto out;
		}
		if (result != FFA_BUS_RESULT_BUSY) {
			res = TEE_ERROR_GENERIC;
			break;
		}
		res = TEE_ERROR_BUSY;
		udelay(BUSY_DELAY_US);
	}
	ffa->failed = true;
out:
	mutex_unlock(&ffa->mutex);
	return res;
}

TEE_Result virtio_ffa_deinit(struct virtio_ffa *ffa)
{
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	/* Withdraw direct requests before the owner releases the bus. */
	exceptions = cpu_spin_lock_xsave(&associations_lock);
	ffa->closing = true;
	if (ffa->direct_users)
		res = TEE_ERROR_BUSY;
	cpu_spin_unlock_xrestore(&associations_lock, exceptions);
	if (res)
		return res;

	res = virtio_ffa_deinit_devices(ffa);
	if (res)
		return res;
	if (ffa->touched || !TAILQ_EMPTY(&ffa->areas))
		res = virtio_ffa_reset(ffa);
	if (res)
		return res;
	exceptions = cpu_spin_lock_xsave(&associations_lock);
	SLIST_REMOVE(&associations, ffa, virtio_ffa, link);
	cpu_spin_unlock_xrestore(&associations_lock, exceptions);
	mutex_destroy(&ffa->mutex);
	return TEE_SUCCESS;
}

static void driver_direct_request(uint16_t source,
				  uint64_t data[FFA_DIRECT_MSG_WORDS])
{
	uint8_t input[VIRTIO_FFA_PAYLOAD_SIZE] = { };
	uint8_t response[VIRTIO_FFA_MAX_SIZE] = { };
	const struct virtio_msg *msg = (const void *)input;
	struct virtio_ffa *ffa = NULL;
	uint32_t exceptions = 0;
	size_t size = sizeof(response);
	TEE_Result res = TEE_SUCCESS;

	virtio_ffa_decode_regs(data, input);
	memset(data, 0, VIRTIO_FFA_PAYLOAD_SIZE);
	/* Device-to-driver events use the negotiated event delivery path. */
	if (msg->msg_id & VIRTIO_MSG_ID_EVENT)
		return;

	exceptions = cpu_spin_lock_xsave(&associations_lock);
	ffa = find_association(source);
	if (!ffa || ffa->closing) {
		cpu_spin_unlock_xrestore(&associations_lock, exceptions);
		return;
	}
	ffa->direct_users++;
	cpu_spin_unlock_xrestore(&associations_lock, exceptions);

	res = virtio_msg_bus_dispatch(&ffa->bus, input, sizeof(input),
				      response, &size);
	exceptions = cpu_spin_lock_xsave(&associations_lock);
	ffa->direct_users--;
	cpu_spin_unlock_xrestore(&associations_lock, exceptions);
	if (!res)
		virtio_ffa_encode_regs(response, size, data);
}

ffa_service_register(.uuid = VIRTIO_FFA_DRIVER_UUID,
		     .direct_req = driver_direct_request,
);
