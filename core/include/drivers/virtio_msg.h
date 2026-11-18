/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __DRIVERS_VIRTIO_MSG_H
#define __DRIVERS_VIRTIO_MSG_H

/* Virtio message transport, revision 1, over a synchronous carrier. */

#include <drivers/virtio.h>
#include <drivers/virtio_be.h>
#include <mm/tee_mm.h>
#include <string.h>
#include <utee_defines.h>
#include <util.h>

/* Protocol definitions shared by both roles. */

#define VIRTIO_MSG_REVISION			1
/* Revision 1: advertised maximum message size is 52 to 65535 bytes. */
#define VIRTIO_MSG_MIN_SIZE			52
#define VIRTIO_MSG_F_STRICT_CONFIG_GENERATION	BIT32(0)

/* Bus transport settings established by the carrier. */
struct virtio_msg_bus_config {
	uint16_t revision;
	uint16_t max_size;
	uint32_t features;
};

/* Wire layouts; all multibyte fields use little-endian byte order. */

struct virtio_msg {
#define VIRTIO_MSG_TYPE_RESPONSE		BIT32(0)
#define VIRTIO_MSG_TYPE_BUS			BIT32(1)
#define VIRTIO_MSG_TYPE_MASK \
	(VIRTIO_MSG_TYPE_RESPONSE | VIRTIO_MSG_TYPE_BUS)
	uint8_t type;
#define VIRTIO_MSG_ID_NUMBER_MASK		GENMASK_32(5, 0)
#define VIRTIO_MSG_ID_EVENT			BIT32(6)
#define VIRTIO_MSG_ID_IMPL_DEFINED		BIT32(7)
	uint8_t msg_id;
	uint16_t dev_num;
	uint16_t token;
	uint16_t msg_size;
	uint8_t payload[];
} __packed;

#define VIRTIO_MSG_HEADER_SIZE			sizeof(struct virtio_msg)
#define VIRTIO_MSG_SIZE(payload_size) \
	(VIRTIO_MSG_HEADER_SIZE + (payload_size))

static inline const void *virtio_msg_get_payload(const void *buffer)
{
	const struct virtio_msg *msg = buffer;

	return msg->payload;
}

#define VIRTIO_MSG_GET_DEVICE_INFO		0x02

struct virtio_msg_get_device_info_resp {
	uint32_t device_id;
	uint32_t vendor_id;
	uint8_t device_uuid[16];
	uint32_t num_feature_blocks;
	uint32_t config_size;
	uint32_t max_virtqueues;
	uint32_t admin_vq_start;
	uint32_t admin_vq_count;
} __packed;

#define VIRTIO_MSG_GET_DEVICE_FEATURES		0x03
#define VIRTIO_MSG_SET_DRIVER_FEATURES		0x04

/* GET_DEVICE_FEATURES request/response; SET_DRIVER_FEATURES request. */
struct virtio_msg_features {
	uint32_t block_index;
	uint32_t num_blocks;
	uint32_t features[];
} __packed;

#define VIRTIO_MSG_GET_CONFIG			0x05

struct virtio_msg_get_config_req {
	uint32_t offset;
	uint32_t length;
} __packed;

#define VIRTIO_MSG_SET_CONFIG			0x06

/* SET_CONFIG request; GET_CONFIG and SET_CONFIG responses. */
struct virtio_msg_config {
	uint32_t generation;
	uint32_t offset;
	uint32_t length;
	uint8_t data[];
} __packed;

#define VIRTIO_MSG_GET_DEVICE_STATUS		0x07
#define VIRTIO_MSG_SET_DEVICE_STATUS		0x08

/* GET_DEVICE_STATUS response; SET_DEVICE_STATUS request/response. */
struct virtio_msg_status {
	uint32_t status;
} __packed;

#define VIRTIO_MSG_GET_VQUEUE			0x09

struct virtio_msg_get_vqueue_req {
	uint32_t index;
} __packed;

struct virtio_msg_get_vqueue_resp {
	uint32_t index;
	uint32_t max_size;
	uint32_t size;
	uint32_t state;
	uint64_t desc;
	uint64_t driver;
	uint64_t device;
} __packed;

#define VIRTIO_MSG_SET_VQUEUE			0x0a

struct virtio_msg_set_vqueue_req {
	uint32_t index;
#define VIRTIO_MSG_VQ_STATE_MASK		GENMASK_32(1, 0)
#define VIRTIO_MSG_VQ_ENABLE			1
#define VIRTIO_MSG_VQ_KEEP_STATE		2
#define VIRTIO_MSG_VQ_IGNORE_SIZE		BIT32(2)
#define VIRTIO_MSG_VQ_IGNORE_DESC		BIT32(3)
#define VIRTIO_MSG_VQ_IGNORE_DRIVER		BIT32(4)
#define VIRTIO_MSG_VQ_IGNORE_DEVICE		BIT32(5)
#define VIRTIO_MSG_VQ_FLAGS_MASK		GENMASK_32(5, 0)
	uint32_t flags;
	uint32_t size;
	uint32_t reserved;
	uint64_t desc;
	uint64_t driver;
	uint64_t device;
} __packed;

#define VIRTIO_MSG_RESET_VQUEUE			0x0b

struct virtio_msg_reset_vqueue_req {
	uint32_t index;
} __packed;

#define VIRTIO_MSG_GET_SHM			0x0c

struct virtio_msg_get_shm_req {
	uint32_t shmid;
} __packed;

struct virtio_msg_get_shm_resp {
	uint32_t shmid;
	uint32_t reserved;
	uint64_t size;
	uint64_t base;
} __packed;

#define VIRTIO_MSG_EVENT_CONFIG			0x40

struct virtio_msg_config_event {
	uint32_t status;
	uint32_t generation;
	uint32_t offset;
	uint32_t length;
	uint8_t data[];
} __packed;

#define VIRTIO_MSG_EVENT_AVAIL			0x41

struct virtio_msg_avail_event {
	uint32_t index;
	uint32_t reserved;
} __packed;

#define VIRTIO_MSG_EVENT_USED			0x42

struct virtio_msg_used_event {
	uint32_t index;
} __packed;

#define VIRTIO_BUS_MSG_GET_DEVICES		0x02

struct virtio_msg_bus_get_devices_req {
	uint16_t offset;
	uint16_t count;
} __packed;

struct virtio_msg_bus_get_devices_resp {
	uint16_t offset;
	uint16_t next;
	uint16_t count;
	uint8_t bitmap[];
} __packed;

#define VIRTIO_BUS_MSG_PING			0x03

/* PING request and response. */
struct virtio_msg_bus_ping {
	uint32_t value;
} __packed;

#define VIRTIO_BUS_MSG_EVENT_DEVICE		0x40

struct virtio_msg_bus_device_event {
	uint16_t dev_num;
#define VIRTIO_BUS_DEVICE_STATE_ADDED		0x0001
#define VIRTIO_BUS_DEVICE_STATE_REMOVED		0x0002
	uint16_t state;
} __packed;

struct virtio_msg_header {
	uint8_t type;
	uint8_t msg_id;
	uint16_t dev_num;
	uint16_t token;
	uint16_t msg_size;
};

/* Clear and frame a message; return its payload, or NULL if it cannot fit. */
static inline void *
virtio_msg_init(struct virtio_msg *msg, size_t size,
		uint8_t type, uint8_t id, uint16_t dev_num, uint16_t token,
		size_t payload_size)
{
	uint16_t msg_size = 0;

	if (ADD_OVERFLOW(sizeof(*msg), payload_size, &msg_size) ||
	    msg_size > size)
		return NULL;

	msg->type = type;
	msg->msg_id = id;
	msg->dev_num = TEE_U16_TO_LITTLE_ENDIAN(dev_num);
	msg->token = TEE_U16_TO_LITTLE_ENDIAN(token);
	msg->msg_size = TEE_U16_TO_LITTLE_ENDIAN(msg_size);
	/* Reset payload; filled by the caller. */
	memset(msg->payload, 0, payload_size);

	return msg->payload;
}

/* Transport requests and events identify their target or origin device. */
static inline void *
virtio_msg_init_transport(void *buffer, size_t size, uint8_t id,
			  uint16_t dev_num, uint16_t token, size_t payload_size)
{
	return virtio_msg_init(buffer, size, 0, id, dev_num, token,
			       payload_size);
}

/* Initialize a transport response to @request. */
static inline void *
virtio_msg_init_transport_response(void *buffer, size_t size,
				   const struct virtio_msg_header *request,
				   size_t payload_size)
{
	return virtio_msg_init(buffer, size, VIRTIO_MSG_TYPE_RESPONSE,
			       request->msg_id, request->dev_num,
			       request->token, payload_size);
}

/* Bus requests and events use device number zero. */
static inline void *
virtio_msg_init_bus(void *buffer, size_t size, uint8_t id, uint16_t token,
		    size_t payload_size)
{
	return virtio_msg_init(buffer, size, VIRTIO_MSG_TYPE_BUS, id, 0, token,
			       payload_size);
}

/* Initialize a bus response to @request. */
static inline void *
virtio_msg_init_bus_response(void *buffer, size_t size,
			     const struct virtio_msg_header *request,
			     size_t payload_size)
{
	return virtio_msg_init(buffer, size,
			       VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE,
			       request->msg_id, 0, request->token,
			       payload_size);
}

static inline bool virtio_msg_is_bus(uint8_t type)
{
	return type & VIRTIO_MSG_TYPE_BUS;
}

static inline bool virtio_msg_is_transport(uint8_t type)
{
	return !virtio_msg_is_bus(type);
}

static inline bool virtio_msg_is_response(uint8_t type)
{
	return type & VIRTIO_MSG_TYPE_RESPONSE;
}

static inline bool virtio_msg_is_event(uint8_t msg_id)
{
	return msg_id & VIRTIO_MSG_ID_EVENT;
}

/* virtio_msg_common.c */

/* Decode an unaligned header; bytes after msg_size are carrier padding. */
TEE_Result virtio_msg_read_header(const void *buffer, size_t size,
				  size_t max_size,
				  struct virtio_msg_header *header);

#define VIRTIO_MSG_REQUIRED_FEATURES { \
	.words[VIRTIO_FEATURE_WORD(VIRTIO_F_ACCESS_PLATFORM)] = \
		VIRTIO_FEATURE_MASK(VIRTIO_F_ACCESS_PLATFORM), \
}

/* Frontend API: carrier operations, buses and devices. */

struct virtio_msg_bus;
struct virtio_msg_dev;
TAILQ_HEAD(virtio_msg_devices, virtio_msg_dev);

/* Carrier operations. */
struct virtio_msg_ops {
	/* @dev is NULL for bus requests. */
	/* Finish using both caller buffers before returning, also on error. */
	TEE_Result (*exchange)(struct virtio_msg_bus *bus,
			       struct virtio_msg_dev *dev,
			       void *request, size_t request_size,
			       void *response, size_t *response_size);
	/* Copy on success; retain nothing on error; never dispatch inline. */
	TEE_Result (*send_event)(struct virtio_msg_dev *dev, const void *event,
				 size_t size);
};

struct virtio_msg_bus {
	const struct virtio_msg_ops *ops;
	struct virtio_msg_devices devices;
	struct virtio_msg_bus_config config;
	/* All devices on the bus allocate rings and buffers from @memory. */
	struct virtio_mem_region memory;
	tee_mm_pool_t pool;
};

/* Owner serializes control from request preparation to response parsing. */
/* Drain incoming events and control users before deinit. */
struct virtio_msg_dev {
	struct virtio_device vdev;
	TAILQ_ENTRY(virtio_msg_dev) link;
	struct virtio_msg_bus *bus;
	uint16_t dev_num;
	/* Maximum queue count advertised by the peer in GET_DEVICE_INFO. */
	uint32_t max_queues;
	/* Carrier-supplied limit on the number of descriptors per queue. */
	uint16_t queue_size;
	/* Shared resources may remain in use after reset fails. */
	bool reset_failed;
};

/* virtio_msg.c */

TEE_Result virtio_msg_dev_init(struct virtio_msg_dev *dev,
			       struct virtio_msg_bus *bus, uint16_t dev_num,
			       uint16_t queue_size);
/* Publish @dev on success. The caller de-initializes @dev on failure. */
TEE_Result virtio_msg_dev_start(struct virtio_msg_dev *dev);
void virtio_msg_dev_deinit(struct virtio_msg_dev *dev);
TEE_Result virtio_msg_dev_get_shm(struct virtio_msg_dev *dev, uint32_t shmid,
				  uint64_t *address, uint64_t *size);

TEE_Result
virtio_msg_bus_init(struct virtio_msg_bus *bus,
		    const struct virtio_msg_bus_config *config,
		    const struct virtio_msg_ops *ops);
/*
 * The carrier must align both virtual and transport addresses to 16 bytes
 * and keep @memory mapped until bus teardown completes. The transport
 * address range must be contiguous and must not wrap.
 */
TEE_Result virtio_msg_bus_set_memory(struct virtio_msg_bus *bus,
				     const struct virtio_mem_region *memory);
/* Remove all devices and release the empty allocation pool. */
void virtio_msg_bus_deinit(struct virtio_msg_bus *bus);

/* Fill @devices or pass NULL with @count set to zero to query the count. */
TEE_Result virtio_msg_bus_get_devices(struct virtio_msg_bus *bus,
				      uint16_t *devices, size_t *count);
TEE_Result virtio_msg_bus_ping(struct virtio_msg_bus *bus, uint32_t value);

/* The owner excludes discovery, event dispatch and teardown from each other. */
struct virtio_msg_dev *virtio_msg_bus_get_device(struct virtio_msg_bus *bus,
						 uint16_t dev_num);

struct virtio_msg_bus_device_event_info {
	uint16_t dev_num;
	uint16_t state;
};

TEE_Result
virtio_msg_bus_read_device_event(const void *buffer, size_t size,
				 size_t max_size,
				 struct virtio_msg_bus_device_event_info *info);

/* Dispatch on a live bus. Events return zero bytes in @response_size. */
TEE_Result virtio_msg_bus_dispatch(struct virtio_msg_bus *bus,
				   const void *request, size_t request_size,
				   void *response, size_t *response_size);

/* Backend API: carrier operations, buses and devices. */

struct virtio_msg_be_dev;
TAILQ_HEAD(virtio_msg_be_devices, virtio_msg_be_dev);

/* Carrier callbacks may be invoked concurrently by queue and control users. */
struct virtio_msg_be_ops {
	TEE_Result (*pin)(struct virtio_msg_be_dev *dev,
			  uint64_t address, size_t size,
			  size_t alignment, enum virtio_memory_access access,
			  struct virtio_mem_region *region);
	void (*release)(struct virtio_msg_be_dev *dev,
			struct virtio_mem_region *region);
	/* Copy on success; retain nothing on error; never dispatch inline. */
	TEE_Result (*send_event)(struct virtio_msg_be_dev *dev,
				 const void *event, size_t size);
};

/* One peer's devices; the owner serializes control and excludes teardown. */
struct virtio_msg_bus_be {
	const struct virtio_msg_be_ops *ops;
	struct virtio_msg_be_devices devices;
	struct virtio_msg_bus_config config;
};

/* Carrier-owned backend device belonging to one peer bus. */
struct virtio_msg_be_dev {
	struct virtio_be_dev vbe_dev;
	TAILQ_ENTRY(virtio_msg_be_dev) link;
	struct virtio_msg_bus_be *bus;
	uint16_t dev_num;
	/* Queue parameters staged before enabling. */
	struct virtio_queue_config *queue_configs;
};

/* virtio_msg_be.c */

TEE_Result virtio_msg_be_dev_init(struct virtio_msg_be_dev *dev,
				  struct virtio_msg_bus_be *bus,
				  uint16_t dev_num, const char *name);
/* Carrier drains requests, events and event builders before deinit. */
void virtio_msg_be_dev_deinit(struct virtio_msg_be_dev *dev);

TEE_Result virtio_msg_bus_be_init(struct virtio_msg_bus_be *bus,
				  const struct virtio_msg_bus_config *config,
				  const struct virtio_msg_be_ops *ops);
struct virtio_msg_be_dev *
virtio_msg_bus_be_get_device(const struct virtio_msg_bus_be *bus,
			     uint16_t dev_num);
/* Stop application users; deinit devices without freeing their storage. */
void virtio_msg_bus_be_deinit(struct virtio_msg_bus_be *bus);
/* NOT_SUPPORTED leaves bus-specific messages to the carrier. */
/* For transport messages, ITEM_NOT_FOUND means the device number is unknown. */
/* Device requests need max_size response capacity. Events have no reply. */
/* @response_size is capacity on entry and reply length on success. */
/* Caller keeps @request stable and any @response separate until return. */
TEE_Result virtio_msg_bus_be_dispatch(struct virtio_msg_bus_be *bus,
				      const void *request, size_t request_size,
				      void *response, size_t *response_size);

#endif /* __DRIVERS_VIRTIO_MSG_H */
