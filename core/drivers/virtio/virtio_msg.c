// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_msg.h>
#include <drivers/virtio_ring.h>
#include <kernel/delay.h>
#include <malloc.h>
#include <string.h>
#include <utee_defines.h>
#include <util.h>

/* VIRTIO-MSG Device. */

#define RESET_POLL_INTERVAL_US	1000
#define RESET_TIMEOUT_US	1000000

/* Sixteen-byte allocation units satisfy all split-ring alignments. */
#define VIRTIO_MSG_POOL_SHIFT	4

static const struct virtio_transport_ops transport_ops;

static inline struct virtio_msg_dev *
to_msg_dev(struct virtio_device *vdev)
{
	return container_of(vdev, struct virtio_msg_dev, vdev);
}

static TEE_Result alloc_buffer(struct virtio_device *vdev, size_t size,
			       size_t alignment,
			       struct virtio_mem_region *region)
{
	struct virtio_msg_bus *bus = to_msg_dev(vdev)->bus;
	tee_mm_entry_t *mm = NULL;
	size_t offset = 0;

	if (!bus->memory.va)
		return TEE_ERROR_BAD_STATE;
	if (!IS_POWER_OF_TWO(alignment) ||
	    alignment > BIT32(VIRTIO_MSG_POOL_SHIFT))
		return TEE_ERROR_BAD_PARAMETERS;

	mm = tee_mm_alloc(&bus->pool, size);
	if (!mm)
		return TEE_ERROR_OUT_OF_MEMORY;
	/* The zero-based pool returns a byte offset. */
	offset = tee_mm_get_smem(mm);
	region->va = (uint8_t *)bus->memory.va + offset;
	region->address = bus->memory.address + offset;
	region->size = size;
	region->cookie = mm;

	return TEE_SUCCESS;
}

static void free_buffer(struct virtio_device *vdev,
			struct virtio_mem_region *region)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	/* Keep the allocation reserved; released in virtio_msg_bus_deinit(). */
	if (!dev->reset_failed)
		tee_mm_free(region->cookie);

	*region = (struct virtio_mem_region){ };
}

static const struct virtio_mem_ops mem_ops = {
	.alloc = alloc_buffer,
	.free = free_buffer,
};

TEE_Result virtio_msg_dev_init(struct virtio_msg_dev *dev,
			       struct virtio_msg_bus *bus, uint16_t dev_num,
			       uint16_t queue_size)
{
	if (!IS_POWER_OF_TWO(queue_size) || queue_size > VRING_MAX_SIZE)
		return TEE_ERROR_BAD_PARAMETERS;
	/* Device numbers must be unique among started devices on this bus. */
	if (virtio_msg_bus_get_device(bus, dev_num))
		return TEE_ERROR_ACCESS_CONFLICT;

	dev->bus = bus;
	dev->dev_num = dev_num;
	dev->queue_size = queue_size;
	dev->reset_failed = false;

	return virtio_device_init(&dev->vdev, &transport_ops, &mem_ops);
}

/* Start @dev after virtio_msg_dev_init() and publish it on success. */
TEE_Result virtio_msg_dev_start(struct virtio_msg_dev *dev)
{
	struct virtio_msg_bus *bus = dev->bus;
	struct virtio_msg_dev *existing_dev = NULL;
	TEE_Result res = TEE_SUCCESS;

	existing_dev = virtio_msg_bus_get_device(bus, dev->dev_num);
	if (existing_dev == dev)
		return TEE_ERROR_BAD_STATE;
	if (existing_dev)
		return TEE_ERROR_ACCESS_CONFLICT;

	res = virtio_device_start(&dev->vdev);
	if (res)
		return res;

	TAILQ_INSERT_TAIL(&bus->devices, dev, link);

	return TEE_SUCCESS;
}

static void release_queues(struct virtio_device *vdev)
{
	struct virtqueue *vq = NULL;

	while ((vq = TAILQ_FIRST(&vdev->queues)))
		virtqueue_destroy(vq);
}

void virtio_msg_dev_deinit(struct virtio_msg_dev *dev)
{
	struct virtio_msg_bus *bus = dev->bus;

	if (dev->vdev.driver)
		virtio_device_deinit(&dev->vdev);
	/* Release any queue storage left after driver cleanup. */
	release_queues(&dev->vdev);

	if (virtio_msg_bus_get_device(bus, dev->dev_num) == dev)
		TAILQ_REMOVE(&bus->devices, dev, link);

	dev->bus = NULL;
}

static void *init_device_request(struct virtio_msg_dev *dev, uint8_t id,
				 void *request, size_t size)
{
	return virtio_msg_init_transport(request, size, id, dev->dev_num, 0,
					 size - VIRTIO_MSG_HEADER_SIZE);
}

/* If @response_size is NULL, the reply must be @response_buf_size bytes. */
static TEE_Result
send_request_wait_reply(struct virtio_msg_bus *bus, struct virtio_msg_dev *dev,
			void *request, size_t request_size, void *response,
			size_t response_buf_size, size_t *response_size)
{
	struct virtio_msg_header sent = { };
	struct virtio_msg_header received = { };
	size_t size = MIN(response_buf_size, (size_t)bus->config.max_size);
	TEE_Result res = TEE_SUCCESS;

	/* Request msg header: */
	res = virtio_msg_read_header(request, request_size,
				     bus->config.max_size, &sent);
	if (res)
		return res;
	res = bus->ops->exchange(bus, dev, request, sent.msg_size, response,
				 &size);
	if (res == TEE_ERROR_SHORT_BUFFER)
		return TEE_ERROR_BAD_FORMAT;
	if (res)
		return res;
	/* Response msg header: */
	res = virtio_msg_read_header(response, size, bus->config.max_size,
				     &received);
	if (res)
		return res;

	if (received.type != (sent.type | VIRTIO_MSG_TYPE_RESPONSE) ||
	    received.msg_id != sent.msg_id)
		return TEE_ERROR_BAD_FORMAT;
	if (virtio_msg_is_transport(sent.type) &&
	    received.dev_num != sent.dev_num)
		return TEE_ERROR_BAD_FORMAT;

	if (response_size)
		*response_size = received.msg_size;
	else if (received.msg_size != response_buf_size)
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

static TEE_Result
send_dev_request_wait_reply(struct virtio_msg_dev *dev, void *request,
			    size_t request_size, void *response,
			    size_t response_buf_size, size_t *response_size)
{
	return send_request_wait_reply(dev->bus, dev, request, request_size,
				       response, response_buf_size,
				       response_size);
}

static TEE_Result
send_bus_request_wait_reply(struct virtio_msg_bus *bus, void *request,
			    size_t request_size, void *response,
			    size_t response_buf_size, size_t *response_size)
{
	return send_request_wait_reply(bus, NULL, request, request_size,
				       response, response_buf_size,
				       response_size);
}

/* VIRTIO_MSG_GET_DEVICE_INFO runs before device publication. */
static TEE_Result get_device_info(struct virtio_device *vdev,
				  struct virtio_device_info *info)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	const struct virtio_msg_get_device_info_resp *resp = NULL;
	uint8_t request[VIRTIO_MSG_HEADER_SIZE];
	/* Complete GET_DEVICE_INFO response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	uint32_t admin_start = 0;
	uint32_t admin_count = 0;
	TEE_Result res = TEE_SUCCESS;

	init_device_request(dev, VIRTIO_MSG_GET_DEVICE_INFO,
			    request, sizeof(request));

	res = send_dev_request_wait_reply(dev, request, sizeof(request),
					  response, sizeof(response), NULL);
	if (res)
		return res;

	resp = virtio_msg_get_payload(response);
	dev->max_queues = TEE_U32_FROM_LITTLE_ENDIAN(resp->max_virtqueues);
	admin_start = TEE_U32_FROM_LITTLE_ENDIAN(resp->admin_vq_start);
	admin_count = TEE_U32_FROM_LITTLE_ENDIAN(resp->admin_vq_count);

	/* Queue IDs range from 0 to 65535, allowing up to 65536 queues. */
	if (dev->max_queues > UINT16_MAX + 1U)
		return TEE_ERROR_BAD_FORMAT;

	if (admin_start > dev->max_queues ||
	    admin_count > dev->max_queues - admin_start)
		return TEE_ERROR_BAD_FORMAT;

	if (!admin_count && admin_start)
		return TEE_ERROR_BAD_FORMAT;

	info->id.device = TEE_U32_FROM_LITTLE_ENDIAN(resp->device_id);
	info->id.vendor = TEE_U32_FROM_LITTLE_ENDIAN(resp->vendor_id);
	info->feature_blocks =
		TEE_U32_FROM_LITTLE_ENDIAN(resp->num_feature_blocks);
	info->config_size = TEE_U32_FROM_LITTLE_ENDIAN(resp->config_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_DEVICE_FEATURES: */
static TEE_Result
get_device_features(struct virtio_device *vdev, uint32_t block,
		    uint32_t *features)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	struct virtio_msg_features *req = NULL;
	/* Complete GET_DEVICE_FEATURES request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*req) + sizeof(*features))];
	const struct virtio_msg_features *resp =
		virtio_msg_get_payload(response);
	TEE_Result res = TEE_SUCCESS;

	req = init_device_request(dev, VIRTIO_MSG_GET_DEVICE_FEATURES,
				  request, sizeof(request));
	req->block_index = TEE_U32_TO_LITTLE_ENDIAN(block);
	req->num_blocks = TEE_U32_TO_LITTLE_ENDIAN(1);

	res = send_dev_request_wait_reply(dev, request, sizeof(request),
					  response, sizeof(response), NULL);
	if (res)
		return res;

	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->block_index) != block ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->num_blocks) != 1)
		return TEE_ERROR_BAD_FORMAT;

	*features = TEE_U32_FROM_LITTLE_ENDIAN(resp->features[0]);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_DRIVER_FEATURES: */
static TEE_Result
set_driver_features(struct virtio_device *vdev, uint32_t block,
		    uint32_t features)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	struct virtio_msg_features *req = NULL;
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req) + sizeof(features))];
	uint8_t response[VIRTIO_MSG_HEADER_SIZE];

	req = init_device_request(dev, VIRTIO_MSG_SET_DRIVER_FEATURES,
				  request, sizeof(request));
	req->block_index = TEE_U32_TO_LITTLE_ENDIAN(block);
	req->num_blocks = TEE_U32_TO_LITTLE_ENDIAN(1);
	req->features[0] = TEE_U32_TO_LITTLE_ENDIAN(features);

	return send_dev_request_wait_reply(dev, request, sizeof(request),
					   response, sizeof(response), NULL);
}

static size_t config_msg_size(size_t data_size)
{
	return VIRTIO_MSG_SIZE(sizeof(struct virtio_msg_config) + data_size);
}

/* VIRTIO_MSG_GET_CONFIG. A zero-length request reads only the generation. */
static TEE_Result get_config(struct virtio_msg_dev *dev, uint32_t offset,
			     void *buffer, size_t size, uint8_t *response,
			     uint32_t *generation)
{
	struct virtio_msg_get_config_req *req = NULL;
	/* Complete GET_CONFIG request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	const struct virtio_msg_config *resp = virtio_msg_get_payload(response);
	TEE_Result res = TEE_SUCCESS;

	req = init_device_request(dev, VIRTIO_MSG_GET_CONFIG,
				  request, sizeof(request));
	req->offset = TEE_U32_TO_LITTLE_ENDIAN(offset);
	req->length = TEE_U32_TO_LITTLE_ENDIAN(size);
	/* The caller provides room for the reply, including @size data bytes. */
	res = send_dev_request_wait_reply(dev, request, sizeof(request),
					  response, config_msg_size(size),
					  NULL);
	if (res)
		return res;

	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->offset) != offset ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->length) != size)
		return TEE_ERROR_BAD_FORMAT;

	if (generation)
		*generation = TEE_U32_FROM_LITTLE_ENDIAN(resp->generation);

	if (size)
		memcpy(buffer, resp->data, size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_CONFIG. An accepted write echoes the configuration bytes. */
static TEE_Result set_config(struct virtio_msg_dev *dev, uint32_t offset,
			     const void *buffer, size_t size, uint8_t *request,
			     uint8_t *response)
{
	struct virtio_msg_config *req = NULL;
	const struct virtio_msg_config *resp = virtio_msg_get_payload(response);
	size_t request_size = config_msg_size(size);
	size_t response_size = 0;
	TEE_Result res = TEE_SUCCESS;

	req = init_device_request(dev, VIRTIO_MSG_SET_CONFIG,
				  request, request_size);
	req->offset = TEE_U32_TO_LITTLE_ENDIAN(offset);
	req->length = TEE_U32_TO_LITTLE_ENDIAN(size);
	memcpy(req->data, buffer, size);

	res = send_dev_request_wait_reply(dev, request, request_size,
					  response, request_size,
					  &response_size);
	if (res)
		return res;

	if (response_size < config_msg_size(0) ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->offset) != offset)
		return TEE_ERROR_BAD_FORMAT;
	/* A zero-length reply to a non-empty write signals rejection. */
	if (response_size == config_msg_size(0) && !resp->length)
		return TEE_ERROR_ACCESS_DENIED;
	/* Verify that the reply echoes the submitted configuration bytes. */
	if (response_size != request_size ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->length) != size ||
	    memcmp(resp->data, buffer, size))
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

static TEE_Result send_status_request(struct virtio_msg_dev *dev,
				      void *request, size_t request_size,
				      uint8_t *status)
{
	const struct virtio_msg_status *resp = NULL;
	/* Complete GET_DEVICE_STATUS or SET_DEVICE_STATUS response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	uint32_t value = 0;
	TEE_Result res = TEE_SUCCESS;

	res = send_dev_request_wait_reply(dev, request, request_size,
					  response, sizeof(response), NULL);
	if (res)
		return res;

	resp = virtio_msg_get_payload(response);
	value = TEE_U32_FROM_LITTLE_ENDIAN(resp->status);
	if (value > UINT8_MAX)
		return TEE_ERROR_BAD_FORMAT;

	*status = value;

	if (!value && dev->reset_failed)
		dev->reset_failed = false;

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_DEVICE_STATUS: */
static TEE_Result get_device_status(struct virtio_device *vdev, uint8_t *status)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	uint8_t request[VIRTIO_MSG_HEADER_SIZE];

	init_device_request(dev, VIRTIO_MSG_GET_DEVICE_STATUS,
			    request, sizeof(request));
	return send_status_request(dev, request, sizeof(request), status);
}

/* VIRTIO_MSG_SET_DEVICE_STATUS: */
static TEE_Result set_device_status(struct virtio_device *vdev, uint8_t *status)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	struct virtio_msg_status *req = NULL;
	/* Complete SET_DEVICE_STATUS request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];

	req = init_device_request(dev, VIRTIO_MSG_SET_DEVICE_STATUS,
				  request, sizeof(request));
	req->status = TEE_U32_TO_LITTLE_ENDIAN(*status);

	return send_status_request(dev, request, sizeof(request), status);
}

/* VIRTIO_MSG_GET_VQUEUE: */
static TEE_Result get_queue(struct virtio_msg_dev *dev, uint16_t qid,
			    struct virtio_queue_config *config,
			    uint32_t *max_size, bool *enabled)
{
	struct virtio_msg_get_vqueue_req *req = NULL;
	/* Complete GET_VQUEUE request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	const struct virtio_msg_get_vqueue_resp *resp = NULL;
	/* Complete GET_VQUEUE response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	uint32_t state = 0;
	TEE_Result res = TEE_SUCCESS;

	req = init_device_request(dev, VIRTIO_MSG_GET_VQUEUE,
				  request, sizeof(request));
	req->index = TEE_U32_TO_LITTLE_ENDIAN(qid);
	res = send_dev_request_wait_reply(dev, request, sizeof(request),
					  response, sizeof(response), NULL);
	if (res)
		return res;

	resp = virtio_msg_get_payload(response);

	state = TEE_U32_FROM_LITTLE_ENDIAN(resp->state);
	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->index) != qid ||
	    TEE_U32_FROM_LITTLE_ENDIAN(resp->size) > VRING_MAX_SIZE ||
	    (state & ~VIRTIO_MSG_VQ_ENABLE))
		return TEE_ERROR_BAD_FORMAT;

	*enabled = state & VIRTIO_MSG_VQ_ENABLE;
	*max_size = TEE_U32_FROM_LITTLE_ENDIAN(resp->max_size);

	config->size = TEE_U32_FROM_LITTLE_ENDIAN(resp->size);
	config->desc = TEE_U64_FROM_LITTLE_ENDIAN(resp->desc);
	config->avail = TEE_U64_FROM_LITTLE_ENDIAN(resp->driver);
	config->used = TEE_U64_FROM_LITTLE_ENDIAN(resp->device);

	if (config->size > *max_size)
		return TEE_ERROR_BAD_FORMAT;

	if (!*max_size) {
		/* Unavailable queues must be disabled with zero addresses. */
		if (*enabled || config->desc || config->avail || config->used)
			return TEE_ERROR_BAD_FORMAT;
	}

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_VQUEUE: */
static TEE_Result set_queue(struct virtio_msg_dev *dev, uint16_t qid,
			    const struct virtio_queue_config *config)
{
	struct virtio_msg_set_vqueue_req *req = NULL;
	/* Complete SET_VQUEUE request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	uint8_t response[VIRTIO_MSG_HEADER_SIZE];

	req = init_device_request(dev, VIRTIO_MSG_SET_VQUEUE,
				  request, sizeof(request));
	req->index = TEE_U32_TO_LITTLE_ENDIAN(qid);
	req->flags = TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_MSG_VQ_ENABLE);
	req->size = TEE_U32_TO_LITTLE_ENDIAN(config->size);
	req->desc = TEE_U64_TO_LITTLE_ENDIAN(config->desc);
	req->driver = TEE_U64_TO_LITTLE_ENDIAN(config->avail);
	req->device = TEE_U64_TO_LITTLE_ENDIAN(config->used);

	return send_dev_request_wait_reply(dev, request, sizeof(request),
					   response, sizeof(response), NULL);
}

/* VIRTIO_MSG_GET_SHM. */
TEE_Result virtio_msg_dev_get_shm(struct virtio_msg_dev *dev, uint32_t shmid,
				  uint64_t *address, uint64_t *size)
{
	struct virtio_msg_get_shm_req *req = NULL;
	/* Complete GET_SHM request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	const struct virtio_msg_get_shm_resp *resp = NULL;
	/* Complete GET_SHM response. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(*resp))];
	TEE_Result res = TEE_SUCCESS;

	req = init_device_request(dev, VIRTIO_MSG_GET_SHM,
				  request, sizeof(request));
	req->shmid = TEE_U32_TO_LITTLE_ENDIAN(shmid);

	res = send_dev_request_wait_reply(dev, request, sizeof(request),
					  response, sizeof(response), NULL);
	if (res)
		return res;

	resp = virtio_msg_get_payload(response);

	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->shmid) != shmid || resp->reserved)
		return TEE_ERROR_BAD_FORMAT;

	*size = TEE_U64_FROM_LITTLE_ENDIAN(resp->size);
	*address = TEE_U64_FROM_LITTLE_ENDIAN(resp->base);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_EVENT_CONFIG. */
static TEE_Result
handle_event_config(struct virtio_msg_dev *dev,
		    const struct virtio_msg_config_event *event,
		    size_t data_size)
{
	uint32_t offset = TEE_U32_FROM_LITTLE_ENDIAN(event->offset);
	uint32_t length = TEE_U32_FROM_LITTLE_ENDIAN(event->length);

	if (offset > dev->vdev.info.config_size ||
	    length > dev->vdev.info.config_size - offset)
		return TEE_ERROR_BAD_FORMAT;
	/* Inline data, when present, must cover the affected range. */
	if (data_size && data_size != length)
		return TEE_ERROR_BAD_FORMAT;

	virtio_config_changed(&dev->vdev);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_EVENT_USED. */
static TEE_Result handle_event_used(struct virtio_msg_dev *dev,
				    const struct virtio_msg_used_event *event)
{
	uint32_t qid = TEE_U32_FROM_LITTLE_ENDIAN(event->index);

	if (qid > UINT16_MAX)
		return TEE_ERROR_BAD_PARAMETERS;

	return virtio_handle_queue_notification(&dev->vdev, qid);
}

static TEE_Result
handle_device_event(struct virtio_msg_dev *dev,
		    const struct virtio_msg_header *header, const void *payload,
		    size_t payload_size)
{
	switch (header->msg_id) {
	case VIRTIO_MSG_EVENT_USED:
		if (payload_size != sizeof(struct virtio_msg_used_event))
			return TEE_ERROR_BAD_FORMAT;
		return handle_event_used(dev, payload);
	case VIRTIO_MSG_EVENT_CONFIG:
		if (payload_size < sizeof(struct virtio_msg_config_event))
			return TEE_ERROR_BAD_FORMAT;
		payload_size -= sizeof(struct virtio_msg_config_event);
		return handle_event_config(dev, payload, payload_size);
	default:
		return TEE_ERROR_NOT_SUPPORTED;
	}
}

/* Send EVENT_AVAIL to tell the device to check @vq for buffers. */
static TEE_Result kick(struct virtqueue *vq)
{
	struct virtio_msg_dev *dev = to_msg_dev(virtqueue_get_device(vq));
	struct virtio_msg_avail_event *payload = NULL;
	/* Complete EVENT_AVAIL message. */
	uint8_t event[VIRTIO_MSG_SIZE(sizeof(*payload))];

	payload = virtio_msg_init_transport(event, sizeof(event),
					    VIRTIO_MSG_EVENT_AVAIL,
					    dev->dev_num, 0, sizeof(*payload));
	payload->index = TEE_U32_TO_LITTLE_ENDIAN(virtqueue_get_qid(vq));

	return dev->bus->ops->send_event(dev, event, sizeof(event));
}

/* Transport ops. */

static TEE_Result get_generation(struct virtio_device *vdev,
				 uint32_t *generation)
{
	/* Complete GET_CONFIG response for a zero-length generation query. */
	uint8_t response[VIRTIO_MSG_SIZE(sizeof(struct virtio_msg_config))];

	return get_config(to_msg_dev(vdev), 0, NULL, 0, response, generation);
}

static TEE_Result read_config(struct virtio_device *vdev, uint32_t offset,
			      void *buffer, size_t size)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	/* Leave room for the message header and fixed configuration fields. */
	size_t max_chunk_size = MIN(size, dev->bus->config.max_size -
					  config_msg_size(0));
	size_t msg_size = config_msg_size(max_chunk_size);
	uint8_t *data = buffer;
	uint8_t *response = NULL;
	TEE_Result res = TEE_SUCCESS;

	response = malloc(msg_size);
	if (!response)
		return TEE_ERROR_OUT_OF_MEMORY;

	while (size) {
		size_t chunk = MIN(size, max_chunk_size);

		res = get_config(dev, offset, data, chunk, response, NULL);
		if (res)
			break;

		size -= chunk;
		offset += chunk;
		data += chunk;
	}

	free(response);

	return res;
}

static TEE_Result write_config(struct virtio_device *vdev, uint32_t offset,
			       const void *buffer, size_t size)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	/* Leave room for the message header and fixed configuration fields. */
	size_t max_chunk_size = MIN(size, dev->bus->config.max_size -
					  config_msg_size(0));
	size_t msg_size = config_msg_size(max_chunk_size);
	const uint8_t *data = buffer;
	uint8_t *request = NULL;
	uint8_t *response = NULL;
	TEE_Result res = TEE_SUCCESS;

	/* Allocate equal-sized request and response buffers together. */
	request = malloc(2 * msg_size);
	if (!request)
		return TEE_ERROR_OUT_OF_MEMORY;
	response = request + msg_size;

	while (size) {
		size_t chunk = MIN(size, max_chunk_size);

		res = set_config(dev, offset, data, chunk, request, response);
		if (res)
			break;

		size -= chunk;
		offset += chunk;
		data += chunk;
	}

	free(request);

	return res;
}

static TEE_Result set_status(struct virtio_device *vdev, uint8_t status)
{
	return set_device_status(vdev, &status);
}

static void reset(struct virtio_device *vdev)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	uint64_t deadline = 0;
	uint8_t status = 0;

	if (set_device_status(vdev, &status))
		goto failed;

	/* Use a 1 ms poll interval and a 1 s timeout for reset completion. */
	deadline = timeout_init_us(RESET_TIMEOUT_US);
	while (status) {
		if (timeout_elapsed(deadline))
			goto failed;

		udelay(RESET_POLL_INTERVAL_US);

		if (get_device_status(vdev, &status))
			goto failed;
	}

	return;

failed:
	dev->reset_failed = true;
}

static TEE_Result setup_queues(struct virtio_device *vdev,
			       const struct virtqueue_info *info, size_t count,
			       struct virtqueue **queues)
{
	struct virtio_msg_dev *dev = to_msg_dev(vdev);
	size_t qid = 0;
	TEE_Result res = TEE_SUCCESS;

	if (count > dev->max_queues)
		return TEE_ERROR_BAD_PARAMETERS;

	for (qid = 0; qid < count; qid++) {
		struct virtio_queue_config config = { };
		struct virtio_queue_config observed = { };
		uint32_t max_size = 0;
		bool enabled = false;

		res = get_queue(dev, qid, &observed, &max_size, &enabled);
		if (res)
			goto reset_queues;
		if (!max_size || enabled) {
			res = TEE_ERROR_BAD_STATE;
			goto reset_queues;
		}

		/* Limit queue size to the device and carrier capabilities. */
		config.size = MIN(max_size, dev->queue_size);
		if (!IS_POWER_OF_TWO(config.size)) {
			res = TEE_ERROR_BAD_FORMAT;
			goto reset_queues;
		}

		res = virtqueue_create(vdev, qid, config.size, kick,
				       info[qid].callback, &queues[qid]);
		if (res)
			goto reset_queues;

		virtqueue_get_config(queues[qid], &config);
		/* Ask the device to configure and enable the queue. */
		res = set_queue(dev, qid, &config);
		if (res)
			goto reset_queues;

		res = get_queue(dev, qid, &observed, &max_size, &enabled);
		if (res)
			goto reset_queues;

		/* An empty SET_VQUEUE response does not confirm acceptance. */
		if (!enabled || observed.size != config.size ||
		    observed.desc != config.desc ||
		    observed.avail != config.avail ||
		    observed.used != config.used) {
			res = TEE_ERROR_BAD_STATE;
			goto reset_queues;
		}
	}

	return TEE_SUCCESS;

reset_queues:
	memset(queues, 0, count * sizeof(*queues));
	virtio_stop_device(vdev);
	release_queues(vdev);

	return res;
}

static const struct virtio_transport_ops transport_ops = {
	.get_info = get_device_info,
	.reset = reset,
	.get_status = get_device_status,
	.set_status = set_status,

	/* Require VIRTIO_F_ACCESS_PLATFORM for carrier address translation. */
	.required_features = VIRTIO_MSG_REQUIRED_FEATURES,
	.get_features = get_device_features,
	.set_features = set_driver_features,

	.get_config_generation = get_generation,
	.read_config = read_config,
	.write_config = write_config,

	.setup_queues = setup_queues,
	.release_queues = release_queues,
};

/* VIRTIO-MSG Bus. */

#define ENUM_TIMEOUT_US	1000000

TEE_Result
virtio_msg_bus_init(struct virtio_msg_bus *bus,
		    const struct virtio_msg_bus_config *config,
		    const struct virtio_msg_ops *ops)
{
	if (config->revision != VIRTIO_MSG_REVISION)
		return TEE_ERROR_NOT_SUPPORTED;
	/* Reject transport features; only the baseline profile is supported. */
	if (config->features)
		return TEE_ERROR_NOT_SUPPORTED;
	if (config->max_size < VIRTIO_MSG_MIN_SIZE)
		return TEE_ERROR_BAD_PARAMETERS;

	*bus = (struct virtio_msg_bus){
		.config = *config,
		.ops = ops,
	};
	TAILQ_INIT(&bus->devices);

	return TEE_SUCCESS;
}

/* Pool offsets preserve the 16-byte alignment of both base addresses. */
TEE_Result virtio_msg_bus_set_memory(struct virtio_msg_bus *bus,
				     const struct virtio_mem_region *memory)
{
	const size_t unit_size = BIT32(VIRTIO_MSG_POOL_SHIFT);
	size_t size = memory->size;

	if (bus->memory.va)
		return TEE_ERROR_BAD_STATE;
	/* Require at least one allocation unit and 32-bit byte offsets. */
	if (!memory->va || size < unit_size || size > UINT32_MAX)
		return TEE_ERROR_BAD_PARAMETERS;

	if (!tee_mm_init(&bus->pool, 0, size, VIRTIO_MSG_POOL_SHIFT,
			 TEE_MM_POOL_NO_FLAGS))
		return TEE_ERROR_OUT_OF_MEMORY;

	bus->memory = *memory;

	return TEE_SUCCESS;
}

struct virtio_msg_dev *
virtio_msg_bus_get_device(struct virtio_msg_bus *bus, uint16_t dev_num)
{
	struct virtio_msg_dev *dev = NULL;

	TAILQ_FOREACH(dev, &bus->devices, link) {
		if (dev->dev_num == dev_num)
			return dev;
	}

	return NULL;
}

void virtio_msg_bus_deinit(struct virtio_msg_bus *bus)
{
	struct virtio_msg_dev *dev = NULL;

	while ((dev = TAILQ_FIRST(&bus->devices)))
		virtio_msg_dev_deinit(dev);

	tee_mm_final(&bus->pool);
	/* The carrier can now reclaim the shared memory. */
	bus->memory = (struct virtio_mem_region){ };
}

static TEE_Result get_device_window(struct virtio_msg_bus *bus,
				    uint16_t offset, void *response,
				    size_t response_size)
{
	struct virtio_msg_bus_get_devices_req *req = NULL;
	const struct virtio_msg_bus_get_devices_resp *resp = NULL;
	/* Complete GET_DEVICES request. */
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(*req))];
	size_t base_size = VIRTIO_MSG_SIZE(sizeof(*resp));
	size_t limit = 0;
	size_t count = 0;
	uint16_t next = 0;
	TEE_Result res = TEE_SUCCESS;

	/* Each bitmap byte covers eight device numbers. */
	limit = MIN((response_size - base_size) * 8, (size_t)UINT16_MAX);

	req = virtio_msg_init_bus(request, sizeof(request),
				  VIRTIO_BUS_MSG_GET_DEVICES, 0, sizeof(*req));
	req->offset = TEE_U16_TO_LITTLE_ENDIAN(offset);
	req->count = TEE_U16_TO_LITTLE_ENDIAN(limit);

	res = send_bus_request_wait_reply(bus, request, sizeof(request),
					  response, response_size,
					  &response_size);
	if (res)
		return res;

	if (response_size < base_size)
		return TEE_ERROR_BAD_FORMAT;

	resp = virtio_msg_get_payload(response);
	count = TEE_U16_FROM_LITTLE_ENDIAN(resp->count);
	next = TEE_U16_FROM_LITTLE_ENDIAN(resp->next);

	if (TEE_U16_FROM_LITTLE_ENDIAN(resp->offset) != offset ||
	    (next && next <= offset))
		return TEE_ERROR_BAD_FORMAT;

	if (count > limit || offset + count > UINT16_MAX + 1U)
		return TEE_ERROR_BAD_FORMAT;

	if (response_size != base_size + ROUNDUP_DIV(count, 8))
		return TEE_ERROR_BAD_FORMAT;

	/* Unused bits in the last bitmap byte must be zero. */
	if (count % 8 && resp->bitmap[count / 8] >> (count % 8))
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

/* VIRTIO_BUS_MSG_GET_DEVICES. */
TEE_Result virtio_msg_bus_get_devices(struct virtio_msg_bus *bus,
				      uint16_t *devices, size_t *count)
{
	const struct virtio_msg_bus_get_devices_resp *resp = NULL;
	uint64_t deadline = timeout_init_us(ENUM_TIMEOUT_US);
	size_t max_devices = *count;
	size_t found = 0;
	uint16_t offset = 0;
	uint16_t last_device = 0;
	void *response = NULL;
	TEE_Result res = TEE_SUCCESS;

	/* NULL is valid for count-only queries. */
	if (!devices && max_devices)
		return TEE_ERROR_BAD_PARAMETERS;

	*count = 0;
	response = malloc(bus->config.max_size);
	if (!response)
		return TEE_ERROR_OUT_OF_MEMORY;

	resp = virtio_msg_get_payload(response);

	do {
		size_t slots = 0;
		size_t n = 0;

		if (timeout_elapsed(deadline)) {
			res = TEE_ERROR_BUSY;
			goto out;
		}

		res = get_device_window(bus, offset, response,
					bus->config.max_size);
		if (res)
			goto out;

		slots = TEE_U16_FROM_LITTLE_ENDIAN(resp->count);
		for (n = 0; n < slots; n++) {
			if (!(resp->bitmap[n / 8] & BIT32(n % 8)))
				continue;
			/* Overlapping windows may repeat device numbers. */
			if (found && offset + n <= last_device)
				continue;

			last_device = offset + n;
			if (found < max_devices)
				devices[found] = last_device;
			found++;
		}

		offset = TEE_U16_FROM_LITTLE_ENDIAN(resp->next);
	} while (offset);

	*count = found;
	if (found > max_devices)
		res = TEE_ERROR_SHORT_BUFFER;

out:
	free(response);

	return res;
}

/* VIRTIO_BUS_MSG_PING. */
TEE_Result virtio_msg_bus_ping(struct virtio_msg_bus *bus, uint32_t value)
{
	uint8_t request[VIRTIO_MSG_SIZE(sizeof(struct virtio_msg_bus_ping))];
	uint8_t response[sizeof(request)] = { };
	struct virtio_msg_bus_ping *req = NULL;
	const struct virtio_msg_bus_ping *resp =
		virtio_msg_get_payload(response);
	TEE_Result res = TEE_SUCCESS;

	req = virtio_msg_init_bus(request, sizeof(request), VIRTIO_BUS_MSG_PING,
				  0, sizeof(*req));
	req->value = TEE_U32_TO_LITTLE_ENDIAN(value);

	res = send_bus_request_wait_reply(bus, request, sizeof(request),
					  response, sizeof(response), NULL);
	if (res)
		return res;
	if (TEE_U32_FROM_LITTLE_ENDIAN(resp->value) != value)
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}

TEE_Result
virtio_msg_bus_read_device_event(const void *buffer, size_t size,
				 size_t max_size,
				 struct virtio_msg_bus_device_event_info *info)
{
	const struct virtio_msg_bus_device_event *payload =
		virtio_msg_get_payload(buffer);
	struct virtio_msg_header header = { };
	uint16_t state = 0;
	TEE_Result res = TEE_SUCCESS;

	res = virtio_msg_read_header(buffer, size, max_size, &header);
	if (res)
		return res;

	if (header.type != VIRTIO_MSG_TYPE_BUS ||
	    header.msg_id != VIRTIO_BUS_MSG_EVENT_DEVICE)
		return TEE_ERROR_NOT_SUPPORTED;

	if (header.dev_num || header.msg_size !=
	    VIRTIO_MSG_SIZE(sizeof(*payload)))
		return TEE_ERROR_BAD_FORMAT;

	state = TEE_U16_FROM_LITTLE_ENDIAN(payload->state);
	if (state != VIRTIO_BUS_DEVICE_STATE_ADDED &&
	    state != VIRTIO_BUS_DEVICE_STATE_REMOVED && state < 0x8000)
		return TEE_ERROR_BAD_FORMAT;

	info->dev_num = TEE_U16_FROM_LITTLE_ENDIAN(payload->dev_num);
	info->state = state;

	return TEE_SUCCESS;
}

/* VIRTIO_BUS_MSG_PING: */
static TEE_Result
handle_ping(const struct virtio_msg_header *header,
	    const struct virtio_msg_bus_ping *req,
	    void *response, size_t *response_size)
{
	struct virtio_msg_bus_ping *resp = NULL;
	size_t size = VIRTIO_MSG_SIZE(sizeof(*resp));
	/* Save the value before clearing a possibly overlapping reply. */
	uint32_t value = req->value;

	if (!response || *response_size < size) {
		*response_size = size;
		return TEE_ERROR_SHORT_BUFFER;
	}

	resp = virtio_msg_init_bus_response(response, *response_size, header,
					    sizeof(*resp));
	resp->value = value;

	*response_size = size;

	return TEE_SUCCESS;
}

static TEE_Result
handle_bus_request(const struct virtio_msg_header *header, const void *payload,
		   size_t payload_size, void *response, size_t *response_size)
{
	switch (header->msg_id) {
	case VIRTIO_BUS_MSG_PING:
		if (payload_size != sizeof(struct virtio_msg_bus_ping))
			return TEE_ERROR_BAD_FORMAT;
		return handle_ping(header, payload, response, response_size);
	default:
		return TEE_ERROR_NOT_SUPPORTED;
	}
}

/* ENTRY to VIRTIO-MSG BUS (frontend): */
/* Caller keeps the bus and its devices live during dispatch. */
TEE_Result virtio_msg_bus_dispatch(struct virtio_msg_bus *bus,
				   const void *request, size_t request_size,
				   void *response, size_t *response_size)
{
	const struct virtio_msg *msg = request;
	struct virtio_msg_header header = { };
	struct virtio_msg_dev *dev = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!bus || !request || !response_size)
		return TEE_ERROR_BAD_PARAMETERS;
	res = virtio_msg_read_header(msg, request_size, bus->config.max_size,
				     &header);
	if (res)
		return res;
	if (virtio_msg_is_response(header.type))
		return TEE_ERROR_BAD_FORMAT;
	if (virtio_msg_is_bus(header.type)) {
		if (header.dev_num)
			return TEE_ERROR_BAD_FORMAT;
		return handle_bus_request(&header, msg->payload,
					  header.msg_size - sizeof(*msg),
					  response, response_size);
	}

	if (!virtio_msg_is_event(header.msg_id))
		return TEE_ERROR_NOT_SUPPORTED;
	dev = virtio_msg_bus_get_device(bus, header.dev_num);
	if (!dev)
		return TEE_ERROR_ITEM_NOT_FOUND;

	*response_size = 0;
	return handle_device_event(dev, &header, msg->payload,
				   header.msg_size - sizeof(*msg));
}
