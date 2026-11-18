// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_msg.h>
#include <malloc.h>
#include <string.h>
#include <utee_defines.h>
#include <util.h>

/* VIRTIO-MSG Device. */

static inline struct virtio_msg_be_dev *
to_msg_be_dev(struct virtio_be_dev *vbe_dev)
{
	return container_of(vbe_dev, struct virtio_msg_be_dev, vbe_dev);
}

/* Initialize @dev on @bus with number @dev_num and class @name. */
TEE_Result virtio_msg_be_dev_init(struct virtio_msg_be_dev *dev,
				  struct virtio_msg_bus_be *bus,
				  uint16_t dev_num, const char *name)
{
	struct virtio_msg_be_dev *next = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (virtio_msg_bus_be_get_device(bus, dev_num))
		return TEE_ERROR_ACCESS_CONFLICT;

	dev->bus = bus;
	dev->dev_num = dev_num;
	res = virtio_be_dev_init(&dev->vbe_dev, name, &bus->transport_ops);
	if (res)
		return res;

	dev->queue_configs = calloc(dev->vbe_dev.type->queue_count,
				    sizeof(*dev->queue_configs));
	if (!dev->queue_configs) {
		virtio_be_dev_deinit(&dev->vbe_dev);
		return TEE_ERROR_OUT_OF_MEMORY;
	}

	/* Keep devices sorted for lookup and enumeration continuation. */
	TAILQ_FOREACH(next, &bus->devices, link) {
		if (next->dev_num > dev_num) {
			TAILQ_INSERT_BEFORE(next, dev, link);
			return TEE_SUCCESS;
		}
	}

	TAILQ_INSERT_TAIL(&bus->devices, dev, link);

	return TEE_SUCCESS;
}

void virtio_msg_be_dev_deinit(struct virtio_msg_be_dev *dev)
{
	virtio_be_dev_deinit(&dev->vbe_dev);
	TAILQ_REMOVE(&dev->bus->devices, dev, link);
	free(dev->queue_configs);
}

/* Send EVENT_USED to tell the driver to check @vq for used buffers. */
static TEE_Result notify_queue(struct virtqueue_be *vq)
{
	struct virtio_be_dev *vbe_dev = virtqueue_be_get_device(vq);
	struct virtio_msg_be_dev *dev = to_msg_be_dev(vbe_dev);
	struct virtio_msg_used_event *payload = NULL;
	/* Complete EVENT message. */
	uint8_t event[VIRTIO_MSG_SIZE(sizeof(*payload))];

	payload = virtio_msg_init_transport(event, sizeof(event),
					    VIRTIO_MSG_EVENT_USED, dev->dev_num,
					    0, sizeof(*payload));
	if (!payload)
		return TEE_ERROR_BAD_PARAMETERS;

	payload->index = TEE_U32_TO_LITTLE_ENDIAN(virtqueue_be_get_qid(vq));

	return dev->bus->ops->send_event(dev, event, sizeof(event));
}

/* VIRTIO_MSG_GET_DEVICE_INFO: */
static TEE_Result
handle_get_device_info(struct virtio_msg_be_dev *dev,
		       const struct virtio_msg_header *header,
		       void *response, size_t *response_size)
{
	struct virtio_be_dev *vbe_dev = &dev->vbe_dev;
	struct virtio_msg *msg = response;
	struct virtio_msg_get_device_info_resp *info = NULL;

	info = virtio_msg_init_transport_response(msg, *response_size, header,
						  sizeof(*info));
	if (!info)
		return TEE_ERROR_SHORT_BUFFER;

	info->device_id = TEE_U32_TO_LITTLE_ENDIAN(vbe_dev->type->device);
	info->vendor_id = TEE_U32_TO_LITTLE_ENDIAN(vbe_dev->type->vendor);
	/* info->device_uuid = nill; */
	info->num_feature_blocks =
		TEE_U32_TO_LITTLE_ENDIAN(VIRTIO_FEATURE_WORDS);
	info->config_size =
		TEE_U32_TO_LITTLE_ENDIAN(vbe_dev->type->config_size);
	info->max_virtqueues =
		TEE_U32_TO_LITTLE_ENDIAN(vbe_dev->type->queue_count);
	/* info-> admin_vq_start = 0; */
	/* info-> admin_vq_count = 0; */

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_DEVICE_FEATURES: */
static TEE_Result
handle_get_device_features(struct virtio_msg_be_dev *dev,
			   const struct virtio_msg_header *header,
			   const struct virtio_msg_features *req,
			   void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_features *resp = NULL;
	uint32_t first = TEE_U32_FROM_LITTLE_ENDIAN(req->block_index);
	uint32_t count = TEE_U32_FROM_LITTLE_ENDIAN(req->num_blocks);
	size_t payload_size = 0;
	uint32_t n = 0;

	/* Ensure the requested feature blocks fit in one response message. */
	if (count > (dev->bus->config.max_size -
		     VIRTIO_MSG_SIZE(sizeof(*resp))) / sizeof(resp->features[0]))
		return TEE_ERROR_BAD_FORMAT;

	payload_size = sizeof(*resp) + count * sizeof(resp->features[0]);
	resp = virtio_msg_init_transport_response(msg, *response_size,
						 header, payload_size);
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	resp->block_index = TEE_U32_TO_LITTLE_ENDIAN(first);
	resp->num_blocks = TEE_U32_TO_LITTLE_ENDIAN(count);
	for (n = 0; n < count; n++) {
		/* Zero for out-of-range blocks. */
		uint32_t features = 0;
		uint64_t block = first;

		block += n;
		if (block < VIRTIO_FEATURE_WORDS)
			virtio_be_dev_get_features(&dev->vbe_dev, block,
						   &features);
		resp->features[n] = TEE_U32_TO_LITTLE_ENDIAN(features);
	}

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_DEVICE_FEATURES: */
static TEE_Result
handle_set_driver_features(struct virtio_msg_be_dev *dev,
			   const struct virtio_msg_header *header,
			   const struct virtio_msg_features *req,
			   size_t payload_size, void *response,
			   size_t *response_size)
{
	struct virtio_msg *msg = response;
	uint32_t first = 0;
	uint32_t count = 0;
	uint32_t supported = 0;
	uint32_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	first = TEE_U32_FROM_LITTLE_ENDIAN(req->block_index);
	count = TEE_U32_FROM_LITTLE_ENDIAN(req->num_blocks);

	/* Ensure the supplied feature blocks fit the bus message limit. */
	if (count > (dev->bus->config.max_size -
		     VIRTIO_MSG_SIZE(sizeof(*req))) / sizeof(req->features[0]))
		return TEE_ERROR_BAD_FORMAT;

	if (payload_size != sizeof(*req) + count * sizeof(req->features[0]))
		return TEE_ERROR_BAD_FORMAT;

	if (first < VIRTIO_FEATURE_WORDS)
		supported = MIN(count, VIRTIO_FEATURE_WORDS - first);

	/* Reject nonzero unsupported words before changing any features. */
	for (n = supported; n < count; n++) {
		if (req->features[n])
			return TEE_ERROR_BAD_PARAMETERS;
	}

	if (!virtio_msg_init_transport_response(msg, *response_size, header, 0))
		return TEE_ERROR_SHORT_BUFFER;

	for (n = 0; n < supported; n++) {
		uint32_t features =
			TEE_U32_FROM_LITTLE_ENDIAN(req->features[n]);

		res = virtio_be_dev_set_features(&dev->vbe_dev, first + n,
						 features);
		if (res)
			return res;
	}

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_CONFIG. */
static TEE_Result
handle_get_config(struct virtio_msg_be_dev *dev,
		  const struct virtio_msg_header *header,
		  const struct virtio_msg_get_config_req *req,
		  void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_config *resp = NULL;
	uint32_t offset = TEE_U32_FROM_LITTLE_ENDIAN(req->offset);
	uint32_t length = TEE_U32_FROM_LITTLE_ENDIAN(req->length);
	uint32_t generation = 0;
	TEE_Result res = TEE_SUCCESS;

	if (length > dev->bus->config.max_size - VIRTIO_MSG_SIZE(sizeof(*resp)))
		return TEE_ERROR_BAD_FORMAT;

	resp = virtio_msg_init_transport_response(msg, *response_size, header,
						  sizeof(*resp) + length);
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	if (length) {
		res = virtio_be_dev_read_config(&dev->vbe_dev, offset,
						resp->data, length,
						&generation);
		if (res)
			return res;
	} else {
		if (offset > dev->vbe_dev.type->config_size)
			return TEE_ERROR_BAD_PARAMETERS;
		/* A zero-length read returns the generation. */
		generation = virtio_be_dev_get_config_generation(&dev->vbe_dev);
	}

	resp->offset = req->offset;
	resp->length = req->length;
	resp->generation = TEE_U32_TO_LITTLE_ENDIAN(generation);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_CONFIG. */
static TEE_Result
handle_set_config(struct virtio_msg_be_dev *dev,
		  const struct virtio_msg_header *header,
		  const struct virtio_msg_config *req,
		  size_t payload_size, void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_config *resp = NULL;
	uint32_t offset = TEE_U32_FROM_LITTLE_ENDIAN(req->offset);
	uint32_t length = TEE_U32_FROM_LITTLE_ENDIAN(req->length);
	uint32_t generation = 0;
	TEE_Result res = TEE_SUCCESS;

	if (length != payload_size - sizeof(*req))
		return TEE_ERROR_BAD_FORMAT;

	resp = virtio_msg_init_transport_response(msg, *response_size, header,
						  payload_size);
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	if (length) {
		/* The baseline profile ignores the request generation. */
		res = virtio_be_dev_write_config(&dev->vbe_dev, offset,
						 req->data, length,
						 &generation);
		if (res) {
			uint16_t size = VIRTIO_MSG_SIZE(sizeof(*resp));

			length = 0;
			/* Rejected writes return only the fixed response. */
			msg->msg_size = TEE_U16_TO_LITTLE_ENDIAN(size);
		} else {
			memcpy(resp->data, req->data, length);
		}
	} else if (offset > dev->vbe_dev.type->config_size) {
		return TEE_ERROR_BAD_PARAMETERS;
	}

	if (!length)
		generation = virtio_be_dev_get_config_generation(&dev->vbe_dev);

	resp->offset = req->offset;
	resp->length = TEE_U32_TO_LITTLE_ENDIAN(length);
	resp->generation = TEE_U32_TO_LITTLE_ENDIAN(generation);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_DEVICE_STATUS: */
static TEE_Result
handle_get_device_status(struct virtio_msg_be_dev *dev,
			 const struct virtio_msg_header *header,
			 void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_status *resp = NULL;
	uint32_t status = 0;

	resp = virtio_msg_init_transport_response(msg, *response_size, header,
						  sizeof(*resp));
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	status = virtio_be_dev_get_status(&dev->vbe_dev);
	resp->status = TEE_U32_TO_LITTLE_ENDIAN(status);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_DEVICE_STATUS: */
static TEE_Result
handle_set_device_status(struct virtio_msg_be_dev *dev,
			 const struct virtio_msg_header *header,
			 const struct virtio_msg_status *req, void *response,
			 size_t *response_size)
{
	struct virtio_be_dev *vbe_dev = &dev->vbe_dev;
	struct virtio_msg *msg = response;
	struct virtio_msg_status *resp = NULL;
	uint32_t status = 0;

	resp = virtio_msg_init_transport_response(msg, *response_size, header,
						  sizeof(*resp));
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	status = TEE_U32_FROM_LITTLE_ENDIAN(req->status);
	if (status > UINT8_MAX)
		return TEE_ERROR_BAD_PARAMETERS;

	virtio_be_dev_set_status(vbe_dev, status);
	/* Clear staged queue settings once the backend confirms reset. */
	if (!status && !virtio_be_dev_get_status(vbe_dev))
		memset(dev->queue_configs, 0, vbe_dev->type->queue_count *
		       sizeof(*dev->queue_configs));

	status = virtio_be_dev_get_status(vbe_dev);
	resp->status = TEE_U32_TO_LITTLE_ENDIAN(status);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_VQUEUE: */
static TEE_Result
handle_get_vqueue(struct virtio_msg_be_dev *dev,
		  const struct virtio_msg_header *header,
		  const struct virtio_msg_get_vqueue_req *req,
		  void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_get_vqueue_resp *resp = NULL;
	uint32_t qid = TEE_U32_FROM_LITTLE_ENDIAN(req->index);
	struct virtio_queue_config qinfo = { };
	size_t max_queue_size = 0;
	bool enabled = false;
	TEE_Result res = TEE_SUCCESS;

	resp = virtio_msg_init_transport_response(msg, *response_size, header,
						  sizeof(*resp));
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	/* Echo the index even for unknown queues, which report max_size = 0. */
	resp->index = TEE_U32_TO_LITTLE_ENDIAN(qid);
	if (qid >= dev->vbe_dev.type->queue_count)
		return TEE_SUCCESS;

	res = virtio_be_dev_get_queue(&dev->vbe_dev, qid, &qinfo,
				      &max_queue_size);
	if (res)
		return TEE_SUCCESS;

	enabled = qinfo.size != 0;
	/* Report the staged configuration until the queue is enabled. */
	if (!enabled)
		qinfo = dev->queue_configs[qid];
	resp->max_size = TEE_U32_TO_LITTLE_ENDIAN(max_queue_size);
	resp->size = TEE_U32_TO_LITTLE_ENDIAN(qinfo.size);
	resp->state = TEE_U32_TO_LITTLE_ENDIAN(enabled);
	resp->desc = TEE_U64_TO_LITTLE_ENDIAN(qinfo.desc);
	resp->driver = TEE_U64_TO_LITTLE_ENDIAN(qinfo.avail);
	resp->device = TEE_U64_TO_LITTLE_ENDIAN(qinfo.used);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_SET_VQUEUE: */
static TEE_Result
handle_set_vqueue(struct virtio_msg_be_dev *dev,
		  const struct virtio_msg_header *header,
		  const struct virtio_msg_set_vqueue_req *req,
		  void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	uint32_t qid = TEE_U32_FROM_LITTLE_ENDIAN(req->index);
	uint32_t flags = TEE_U32_FROM_LITTLE_ENDIAN(req->flags);
	uint32_t size = TEE_U32_FROM_LITTLE_ENDIAN(req->size);
	uint32_t state = flags & VIRTIO_MSG_VQ_STATE_MASK;
	struct virtio_queue_config qinfo = { };
	size_t max_queue_size = 0;
	TEE_Result res = TEE_SUCCESS;

	/* Rejected queue updates also receive an empty response. */
	if (!virtio_msg_init_transport_response(msg, *response_size, header, 0))
		return TEE_ERROR_SHORT_BUFFER;

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	if (qid >= dev->vbe_dev.type->queue_count || req->reserved ||
	    (flags & ~VIRTIO_MSG_VQ_FLAGS_MASK) ||
	    state > VIRTIO_MSG_VQ_KEEP_STATE)
		return TEE_SUCCESS;

	res = virtio_be_dev_get_queue(&dev->vbe_dev, qid, &qinfo,
				      &max_queue_size);
	if (res)
		return TEE_SUCCESS;

	/* Enabled queue parameters are immutable until device reset. */
	if (qinfo.size)
		return TEE_SUCCESS;

	qinfo = dev->queue_configs[qid];
	if (!(flags & VIRTIO_MSG_VQ_IGNORE_SIZE)) {
		if (size > max_queue_size ||
		    (size && !IS_POWER_OF_TWO(size)))
			return TEE_SUCCESS;
		qinfo.size = size;
	}

	if (!(flags & VIRTIO_MSG_VQ_IGNORE_DESC))
		qinfo.desc = TEE_U64_FROM_LITTLE_ENDIAN(req->desc);
	if (!(flags & VIRTIO_MSG_VQ_IGNORE_DRIVER))
		qinfo.avail = TEE_U64_FROM_LITTLE_ENDIAN(req->driver);
	if (!(flags & VIRTIO_MSG_VQ_IGNORE_DEVICE))
		qinfo.used = TEE_U64_FROM_LITTLE_ENDIAN(req->device);
	if (state == VIRTIO_MSG_VQ_ENABLE) {
		res = virtio_be_dev_set_queue(&dev->vbe_dev, qid, &qinfo,
					      notify_queue);
		if (!res)
			dev->queue_configs[qid] =
				(struct virtio_queue_config){ };
		return TEE_SUCCESS;
	}

	dev->queue_configs[qid] = qinfo;

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_RESET_VQUEUE: */
static TEE_Result
handle_reset_vqueue(const struct virtio_msg_header *header,
		    void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;

	/* RING_RESET is not offered, so this request is a no-op. */
	if (!virtio_msg_init_transport_response(msg, *response_size, header, 0))
		return TEE_ERROR_SHORT_BUFFER;

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_GET_SHM: */
static TEE_Result
handle_get_shm(const struct virtio_msg_header *header,
	       const struct virtio_msg_get_shm_req *shm_req,
	       void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_get_shm_resp *shm_resp = NULL;

	shm_resp = virtio_msg_init_transport_response(msg, *response_size,
						      header,
						      sizeof(*shm_resp));
	if (!shm_resp)
		return TEE_ERROR_SHORT_BUFFER;

	/* No device-owned regions are exposed, so all shmids have length 0. */
	shm_resp->shmid = shm_req->shmid;

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_MSG_EVENT_AVAIL: */
static TEE_Result
handle_event_avail(struct virtio_msg_be_dev *dev,
		   const struct virtio_msg_avail_event *avail)
{
	uint32_t qid = 0;

	if (avail->reserved)
		return TEE_ERROR_BAD_FORMAT;

	qid = TEE_U32_FROM_LITTLE_ENDIAN(avail->index);
	if (qid >= dev->vbe_dev.type->queue_count)
		return TEE_ERROR_BAD_PARAMETERS;

	return virtio_be_dev_queue_kicked(&dev->vbe_dev, qid);
}

static TEE_Result
handle_device_request(struct virtio_msg_be_dev *dev,
		      const struct virtio_msg_header *header,
		      const void *payload, size_t payload_size,
		      void *response, size_t *response_size)
{
	switch (header->msg_id) {
	case VIRTIO_MSG_GET_DEVICE_INFO:
		if (payload_size)
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_device_info(dev, header, response,
					      response_size);
	case VIRTIO_MSG_GET_DEVICE_FEATURES:
		if (payload_size != sizeof(struct virtio_msg_features))
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_device_features(dev, header, payload,
						  response, response_size);
	case VIRTIO_MSG_SET_DRIVER_FEATURES:
		if (payload_size < sizeof(struct virtio_msg_features))
			return TEE_ERROR_BAD_FORMAT;
		return handle_set_driver_features(dev, header, payload,
						  payload_size, response,
						  response_size);
	case VIRTIO_MSG_GET_CONFIG:
		if (payload_size != sizeof(struct virtio_msg_get_config_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_config(dev, header, payload,
					 response, response_size);
	case VIRTIO_MSG_SET_CONFIG:
		if (payload_size < sizeof(struct virtio_msg_config))
			return TEE_ERROR_BAD_FORMAT;
		return handle_set_config(dev, header, payload, payload_size,
					 response, response_size);
	case VIRTIO_MSG_GET_DEVICE_STATUS:
		if (payload_size)
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_device_status(dev, header, response,
						response_size);
	case VIRTIO_MSG_SET_DEVICE_STATUS:
		if (payload_size != sizeof(struct virtio_msg_status))
			return TEE_ERROR_BAD_FORMAT;
		return handle_set_device_status(dev, header, payload,
						response, response_size);
	case VIRTIO_MSG_GET_VQUEUE:
		if (payload_size != sizeof(struct virtio_msg_get_vqueue_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_vqueue(dev, header, payload,
					 response, response_size);
	case VIRTIO_MSG_SET_VQUEUE:
		if (payload_size != sizeof(struct virtio_msg_set_vqueue_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_set_vqueue(dev, header, payload,
					 response, response_size);
	case VIRTIO_MSG_RESET_VQUEUE:
		if (payload_size != sizeof(struct virtio_msg_reset_vqueue_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_reset_vqueue(header, response, response_size);
	case VIRTIO_MSG_GET_SHM:
		if (payload_size != sizeof(struct virtio_msg_get_shm_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_shm(header, payload, response, response_size);
	case VIRTIO_MSG_EVENT_AVAIL:
		if (payload_size != sizeof(struct virtio_msg_avail_event))
			return TEE_ERROR_BAD_FORMAT;
		*response_size = 0;
		return handle_event_avail(dev, payload);
	default:
		return TEE_ERROR_NOT_SUPPORTED;
	}
}

/* Send EVENT_CONFIG with the status and config generation of @vbe_dev. */
static void virtio_msg_be_notify_config(struct virtio_be_dev *vbe_dev)
{
	struct virtio_msg_be_dev *dev = to_msg_be_dev(vbe_dev);
	struct virtio_msg_config_event *payload = NULL;
	/* Complete EVENT message. */
	uint8_t event[VIRTIO_MSG_SIZE(sizeof(*payload))];
	uint32_t status = 0;
	uint32_t generation = 0;

	payload = virtio_msg_init_transport(event, sizeof(event),
					    VIRTIO_MSG_EVENT_CONFIG,
					    dev->dev_num, 0, sizeof(*payload));
	if (!payload)
		return;

	status = virtio_be_dev_get_status(vbe_dev);
	generation = virtio_be_dev_get_config_generation(vbe_dev);

	payload->status = TEE_U32_TO_LITTLE_ENDIAN(status);
	payload->generation = TEE_U32_TO_LITTLE_ENDIAN(generation);
	/* Zero offset/length report a generic change without config data. */
	dev->bus->ops->send_event(dev, event, sizeof(event));
}

/* VIRTIO-MSG Bus. */

static TEE_Result
virtio_msg_transport_pin(struct virtio_be_dev *vbe_dev, uint64_t address,
			 size_t size, size_t alignment,
			 enum virtio_memory_access access,
			 struct virtio_mem_region *region)
{
	struct virtio_msg_be_dev *dev = to_msg_be_dev(vbe_dev);

	return dev->bus->ops->pin(dev, address, size, alignment, access,
				  region);
}

static void virtio_msg_transport_release(struct virtio_be_dev *vbe_dev,
					 struct virtio_mem_region *region)
{
	struct virtio_msg_be_dev *dev = to_msg_be_dev(vbe_dev);

	dev->bus->ops->release(dev, region);
}

/*
 * Initialize @bus with settings from @config and carrier callbacks from @ops.
 * Require VIRTIO_F_ACCESS_PLATFORM if @requires_access_platform is true.
 */
TEE_Result virtio_msg_bus_be_init(struct virtio_msg_bus_be *bus,
				  const struct virtio_msg_bus_config *config,
				  const struct virtio_msg_be_ops *ops,
				  bool requires_access_platform)
{
	if (config->revision != VIRTIO_MSG_REVISION)
		return TEE_ERROR_NOT_SUPPORTED;
	/* Reject transport features; only the baseline profile is supported. */
	if (config->features)
		return TEE_ERROR_NOT_SUPPORTED;
	if (config->max_size < VIRTIO_MSG_MIN_SIZE)
		return TEE_ERROR_BAD_PARAMETERS;
	if (!ops || !ops->pin || !ops->release || !ops->send_event)
		return TEE_ERROR_BAD_PARAMETERS;

	*bus = (struct virtio_msg_bus_be){
		.config = *config,
		.ops = ops,
		.transport_ops = {
			.pin = virtio_msg_transport_pin,
			.release = virtio_msg_transport_release,
			.notify_config = virtio_msg_be_notify_config,
		},
	};

	if (requires_access_platform)
		virtio_feature_set(&bus->transport_ops.required_features,
				   VIRTIO_F_ACCESS_PLATFORM);

	TAILQ_INIT(&bus->devices);

	return TEE_SUCCESS;
}

struct virtio_msg_be_dev *
virtio_msg_bus_be_get_device(const struct virtio_msg_bus_be *bus,
			     uint16_t dev_num)
{
	struct virtio_msg_be_dev *dev = NULL;

	TAILQ_FOREACH(dev, &bus->devices, link) {
		if (dev->dev_num == dev_num)
			return dev;
		/* Devices are ordered on bus->devices. */
		if (dev->dev_num > dev_num)
			break;
	}

	return NULL;
}

void virtio_msg_bus_be_deinit(struct virtio_msg_bus_be *bus)
{
	struct virtio_msg_be_dev *dev = NULL;

	while ((dev = TAILQ_FIRST(&bus->devices)))
		virtio_msg_be_dev_deinit(dev);
}

/* VIRTIO_BUS_MSG_GET_DEVICES: */
static TEE_Result
handle_get_devices(const struct virtio_msg_bus_be *bus,
		   const struct virtio_msg_header *header,
		   const struct virtio_msg_bus_get_devices_req *req,
		   void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_bus_get_devices_resp *resp = NULL;
	struct virtio_msg_be_dev *dev = NULL;
	uint16_t offset = TEE_U16_FROM_LITTLE_ENDIAN(req->offset);
	uint16_t next = 0;
	size_t count = TEE_U16_FROM_LITTLE_ENDIAN(req->count);
	size_t payload_size = 0;

	/* Each bitmap byte in the reply covers eight device numbers. */
	count = MIN(count, (bus->config.max_size -
			    VIRTIO_MSG_SIZE(sizeof(*resp))) * 8);
	/* Limit count to the device numbers from offset through UINT16_MAX. */
	count = MIN(count, (size_t)UINT16_MAX + 1 - offset);

	payload_size = sizeof(*resp) + ROUNDUP_DIV(count, 8);
	resp = virtio_msg_init_bus_response(msg, *response_size, header,
					    payload_size);
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	TAILQ_FOREACH(dev, &bus->devices, link) {
		uint16_t dev_num = dev->dev_num;

		if (dev_num < offset)
			continue;
		/* Save the first device past the window for the next query. */
		if (dev_num >= offset + count) {
			/* Keep next zero to stop if the offset would repeat. */
			if (dev_num > offset)
				next = dev_num;
			break;
		}

		resp->bitmap[(dev_num - offset) / 8] |=
			BIT32((dev_num - offset) % 8);
	}

	resp->offset = req->offset;
	resp->next = TEE_U16_TO_LITTLE_ENDIAN(next);
	resp->count = TEE_U16_TO_LITTLE_ENDIAN(count);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

/* VIRTIO_BUS_MSG_PING: */
static TEE_Result
handle_ping(const struct virtio_msg_header *header,
	    const struct virtio_msg_bus_ping *req,
	    void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_msg_bus_ping *resp = NULL;

	resp = virtio_msg_init_bus_response(msg, *response_size, header,
					    sizeof(*resp));
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;
	/* Echo the driver's 32-bit PING value unchanged. */
	resp->value = req->value;

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}

static TEE_Result
handle_bus_request(const struct virtio_msg_bus_be *bus,
		   const struct virtio_msg_header *header, const void *payload,
		   size_t payload_size, void *response, size_t *response_size)
{
	switch (header->msg_id) {
	case VIRTIO_BUS_MSG_GET_DEVICES:
		if (payload_size !=
		    sizeof(struct virtio_msg_bus_get_devices_req))
			return TEE_ERROR_BAD_FORMAT;
		return handle_get_devices(bus, header, payload, response,
					  response_size);
	case VIRTIO_BUS_MSG_PING:
		if (payload_size != sizeof(struct virtio_msg_bus_ping))
			return TEE_ERROR_BAD_FORMAT;
		return handle_ping(header, payload, response, response_size);
	default:
		return TEE_ERROR_NOT_SUPPORTED;
	}
}

/* ENTRY to VIRTIO-MSG BUS (backend): */
/* Caller serializes control requests and keeps the bus and its devices live. */
TEE_Result virtio_msg_bus_be_dispatch(struct virtio_msg_bus_be *bus,
				      const void *request, size_t request_size,
				      void *response, size_t *response_size)
{
	const struct virtio_msg *msg = request;
	struct virtio_msg_header header = { };
	struct virtio_msg_be_dev *dev = NULL;
	size_t max_size = bus->config.max_size;
	TEE_Result res = TEE_SUCCESS;

	res = virtio_msg_read_header(msg, request_size, max_size, &header);
	if (res)
		return res;
	/* The backend dispatches only incoming requests and events. */
	if (header.type & VIRTIO_MSG_TYPE_RESPONSE)
		return TEE_ERROR_BAD_FORMAT;
	if (header.type & VIRTIO_MSG_TYPE_BUS) {
		if (header.dev_num)
			return TEE_ERROR_BAD_FORMAT;
		return handle_bus_request(bus, &header, msg->payload,
					  header.msg_size - sizeof(*msg),
					  response, response_size);
	}

	dev = virtio_msg_bus_be_get_device(bus, header.dev_num);
	if (!dev)
		return TEE_ERROR_ITEM_NOT_FOUND;

	/* Device requests need room for a max_size reply. Events have none. */
	if (!(header.msg_id & VIRTIO_MSG_ID_EVENT) && *response_size < max_size)
		return TEE_ERROR_SHORT_BUFFER;

	res = handle_device_request(dev, &header, msg->payload,
				    header.msg_size - sizeof(*msg), response,
				    response_size);
	/* Reserve ITEM_NOT_FOUND for an unknown device number. */
	if (res == TEE_ERROR_ITEM_NOT_FOUND)
		return TEE_ERROR_GENERIC;

	return res;
}
