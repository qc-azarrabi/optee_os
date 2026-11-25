/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __DRIVERS_VIRTIO_FFA_H
#define __DRIVERS_VIRTIO_FFA_H

/* Direct-message control and polled events for the Virtio-msg/FF-A binding. */

#include <drivers/virtio_msg.h>
#include <kernel/ffa_service.h>
#include <kernel/ffa_memory.h>
#include <mm/tee_mm.h>

#define VIRTIO_FFA_DRIVER_UUID \
	{ 0x89d07fbd, 0x2b479567, 0x0cdb7fb4, 0x9d719a5d }
#define VIRTIO_FFA_DEVICE_UUID \
	{ 0xb52860c6, 0xa14a9824, 0xda77e79d, 0xf0ab2261 }

#define VIRTIO_FFA_VERSION		0x00010000
#define VIRTIO_FFA_MAX_SIZE		104
#define VIRTIO_FFA_MAX_AREAS		4

#define FFA_BUS_AREA_OFFSET_MASK	GENMASK_64(47, 0)

/* FF-A bus wire payloads; multibyte fields are little-endian. */

#define FFA_BUS_MSG_VERSION		0x80

struct virtio_ffa_msg_version_req {
	uint32_t bus_version;
	uint32_t transport_revision;
	uint32_t protocol_version;
} __packed;

struct virtio_ffa_msg_version_resp {
	uint32_t bus_version;
	uint32_t transport_revision;
	uint32_t protocol_version;
	uint32_t features;
#define FFA_BUS_F_DIRECT_RECV		BIT32(0)
#define FFA_BUS_F_DIRECT_SEND		BIT32(1)
	uint32_t bus_features;
	uint16_t max_areas;
} __packed;

#define FFA_BUS_MSG_AREA_SHARE		0x81

struct virtio_ffa_msg_area_share_req {
	uint16_t id;
	uint64_t handle;
	uint64_t tag;
	uint32_t pages;
#define FFA_BUS_AREA_WRITE		BIT32(2)
#define FFA_BUS_AREA_OUTER_SHAREABLE	SHIFT_U32(2, 4)
#define FFA_BUS_AREA_INNER_SHAREABLE	SHIFT_U32(3, 4)
#define FFA_BUS_AREA_WRITE_BACK		SHIFT_U32(3, 6)
#define FFA_BUS_AREA_NORMAL		SHIFT_U32(2, 8)
#define FFA_BUS_AREA_NON_SECURE		BIT32(10)
#define FFA_BUS_AREA_RETAIN		BIT32(11)
	uint32_t attributes;
} __packed;

#define FFA_BUS_MSG_AREA_UNSHARE	0x82
#define FFA_BUS_EVENT_AREA_RELEASE	0xc0

/* AREA_UNSHARE request; AREA_RELEASE event. */
struct virtio_ffa_msg_area_id {
	uint16_t id;
} __packed;

/* AREA_SHARE and AREA_UNSHARE responses. */
struct virtio_ffa_msg_area_resp {
	uint16_t id;
#define FFA_BUS_RESULT_SUCCESS		0
#define FFA_BUS_RESULT_ERROR		1
#define FFA_BUS_RESULT_BUSY		2
	uint16_t result;
} __packed;

#define FFA_BUS_MSG_RESET		0x83

/* RESET and EVENT_CONFIGURE responses. */
struct virtio_ffa_msg_result_resp {
	uint16_t result;
} __packed;

#define FFA_BUS_MSG_EVENT_CONFIGURE	0x85

struct virtio_ffa_msg_event_configure_req {
#define FFA_BUS_EVENT_DELIV_POLL		0
#define FFA_BUS_EVENT_DELIV_NOTIF		1
#define FFA_BUS_EVENT_DELIV_INDIRECT		2
#define FFA_BUS_EVENT_DELIV_FIFO		3
	uint8_t delivery;
	uint8_t reserved;
	uint16_t notification_id;
} __packed;

#define FFA_BUS_MSG_FIFO_CONFIGURE	0x86

struct virtio_ffa_msg_fifo_configure_req {
	uint64_t handle;
	uint16_t pages;
	uint16_t notification_id;
} __packed;

struct virtio_ffa_msg_fifo_configure_resp {
	uint16_t result;
	uint16_t notification_id;
} __packed;

#define FFA_BUS_MSG_ERROR		0x87

struct virtio_ffa_msg_error_resp {
	uint8_t failed_header[VIRTIO_MSG_HEADER_SIZE];
#define FFA_BUS_ERR_UNSPECIFIED		0
#define FFA_BUS_ERR_MALFORMED		1
#define FFA_BUS_ERR_UNSUPPORTED		2
#define FFA_BUS_ERR_STATE		3
#define FFA_BUS_ERR_DEVICE		4
#define FFA_BUS_ERR_TRANSPORT_REJECTED	5
#define FFA_BUS_ERR_TRANSPORT_RESPONSE	6
	uint16_t code;
	uint16_t reserved;
} __packed;

/* EVENT_POLL uses only the common message header. */
#define FFA_BUS_MSG_EVENT_POLL		0x84

struct virtio_ffa_area;
TAILQ_HEAD(virtio_ffa_area_head, virtio_ffa_area);

/* Frontend association; the owner serializes polling and excludes teardown. */
struct virtio_ffa {
	SLIST_ENTRY(virtio_ffa) link;
	unsigned int direct_users;
	bool closing;
	struct virtio_msg_bus bus;
	struct virtio_msg_dev *devices;
	struct virtio_msg_dev *starting_dev;
	/* Shared pool, assigned before initializing message devices. */
	struct virtio_ffa_area *device_area;
	/* Serializes control calls and their correlation state. */
	struct mutex mutex;
	uint16_t endpoint;
	uint16_t next_token;
	bool negotiated;
	bool events_enabled;
	bool failed;
	bool pending;
	bool touched;
	uint16_t max_areas;
	struct virtio_ffa_area_head areas;
	/* Retain continuation registers until the accepted call completes. */
	struct thread_smc_1_2_regs regs;
	uint32_t resume_target;
};

#ifdef CFG_DT
/* Discover device endpoints and deliver polled events in yielding context. */
TEE_Result virtio_ffa_fe_poll(void);
/* Supply dedicated pages whose backing stays pinned by the mobj reference. */
TEE_Result virtio_ffa_fe_bind(uint16_t endpoint, struct mobj *mobj,
			      uint16_t queue_size);
#endif

TEE_Result virtio_ffa_init(struct virtio_ffa *ffa, uint16_t endpoint);
/* Reset the association before releasing local control resources. */
TEE_Result virtio_ffa_deinit(struct virtio_ffa *ffa);
TEE_Result virtio_ffa_negotiate(struct virtio_ffa *ffa);
/* Fill @devices; @count is capacity, then the required count. */
TEE_Result virtio_ffa_get_devices(struct virtio_ffa *ffa, uint16_t *devices,
				  size_t *count);
TEE_Result virtio_ffa_enable_events(struct virtio_ffa *ffa);
/* Retrieve one event; callers immediately repeat until ITEM_NOT_FOUND. */
TEE_Result virtio_ffa_poll_event(struct virtio_ffa *ffa, void *event,
				 size_t *size);
/* Exchange an admitted message; use helpers for FF-A-specific bus requests. */
TEE_Result virtio_ffa_request(struct virtio_ffa *ffa, const void *request,
			      size_t request_size, void *response,
			      size_t *response_size);
/* Complete pending calls and reset; failure retains remote ownership. */
TEE_Result virtio_ffa_reset(struct virtio_ffa *ffa);

/* Caller-owned pool; backing pages remain pinned until unshare succeeds. */
struct virtio_ffa_area {
	TAILQ_ENTRY(virtio_ffa_area) link;
	struct virtio_ffa *ffa;
	struct mobj *mobj;
	uint64_t handle;
	uint16_t id;
	bool accepted;
	bool reclaimable;
	bool waiting;
	size_t refs;
	/* Sixteen-byte allocation units satisfy all split-ring alignments. */
	tee_mm_pool_t pool;
};

/* Zero @area before use; retain it on failure while area->ffa is non-NULL. */
TEE_Result virtio_ffa_share(struct virtio_ffa *ffa,
			    struct virtio_ffa_area *area,
			    struct mobj *mobj, uint64_t tag);
/* BUSY waits for AREA_RELEASE; failure retains the pool and its identifier. */
TEE_Result virtio_ffa_unshare(struct virtio_ffa_area *area);
TEE_Result virtio_ffa_area_alloc(struct virtio_ffa_area *area, size_t size,
				 struct virtio_mem_region *region);
void virtio_ffa_area_free(struct virtio_ffa_area *area,
			  struct virtio_mem_region *region);

/* Enumerate using @area and retain device storage until cleanup succeeds. */
TEE_Result virtio_ffa_probe_devices(struct virtio_ffa *ffa,
				    struct virtio_ffa_area *area,
				    uint16_t queue_size);
struct virtio_ffa_device_config {
	uint16_t peer_id;
	const char *type_name;
};

/* Register @devices during platform boot, before accepting direct requests. */
TEE_Result virtio_ffa_be_init(const struct virtio_ffa_device_config *devices,
			      size_t count);

#endif /* __DRIVERS_VIRTIO_FFA_H */
