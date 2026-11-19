/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __VIRTIO_FFA_PRIVATE_H
#define __VIRTIO_FFA_PRIVATE_H

#include <drivers/virtio_ffa.h>

#define VIRTIO_FFA_PAYLOAD_SIZE	(FFA_DIRECT_MSG_WORDS * sizeof(uint64_t))

struct virtio_ffa_event {
	size_t size;
	uint8_t data[VIRTIO_FFA_MAX_SIZE];
};

enum virtio_ffa_area_state {
	FFA_AREA_FREE,
	FFA_AREA_SHARED,
	FFA_AREA_RELEASE_PENDING,
	FFA_AREA_RELINQUISHING,
};

/* An association-local ID remains reserved until relinquish completes. */
struct virtio_ffa_be_area {
	enum virtio_ffa_area_state state;
	bool retrieving;
	bool failed;
	uint16_t id;
	uint64_t handle;
	uint64_t tag;
	uint32_t pages;
	uint32_t attributes;
	size_t refs;
	struct ffa_memory memory;
};

#define VIRTIO_FFA_EVENT_COUNT	16

#define VIRTIO_FFA_PEER_NEGOTIATED		BIT32(0)
#define VIRTIO_FFA_PEER_RESETTING		BIT32(1)
#define VIRTIO_FFA_PEER_EVENTS_CONFIGURED	BIT32(2)
#define VIRTIO_FFA_PEER_FAULTED			BIT32(3)

struct virtio_ffa_be_peer {
	SLIST_ENTRY(virtio_ffa_be_peer) link;
	struct virtio_ffa_be *be;
	struct mutex dispatch_mutex;
	struct virtio_msg_bus_be bus;
	struct virtio_msg_be_dev *devices;
	size_t device_count;
	uint16_t source;
	/* Peer flags protected by be->lock. */
	uint32_t flags;
	size_t event_head;
	size_t event_count;
	struct virtio_ffa_event events[VIRTIO_FFA_EVENT_COUNT];
	struct virtio_ffa_be_area areas[VIRTIO_FFA_MAX_AREAS];
};

extern const struct virtio_msg_ops virtio_ffa_msg_ops;

SLIST_HEAD(virtio_ffa_be_peers, virtio_ffa_be_peer);

struct virtio_ffa_be {
	const struct virtio_ffa_device_config *config;
	size_t config_count;
	struct virtio_ffa_be_peers peers;
	/* Protects peer flags, event queues and area metadata. */
	unsigned int lock;
};

TEE_Result virtio_ffa_bus_be_init(struct virtio_ffa_be_peer *peer);
void virtio_ffa_bus_be_deinit(struct virtio_ffa_be_peer *peer);
TEE_Result virtio_ffa_be_queue_event(struct virtio_ffa_be_peer *peer,
				     const void *event, size_t size);
TEE_Result virtio_ffa_be_map(struct virtio_ffa_be_peer *peer, uint64_t address,
			     size_t size, size_t alignment,
			     enum virtio_memory_access access,
			     struct virtio_mem_region *region);
void virtio_ffa_be_unmap(struct virtio_ffa_be_peer *peer,
			 struct virtio_mem_region *region);
TEE_Result virtio_ffa_deinit_devices(struct virtio_ffa *ffa);
bool virtio_ffa_valid_attributes(uint32_t attributes);
uint16_t
virtio_ffa_be_share(struct virtio_ffa_be *be, struct virtio_ffa_be_peer *peer,
		    const struct virtio_ffa_msg_area_share_req *req);
uint16_t virtio_ffa_be_unshare(struct virtio_ffa_be *be,
			       struct virtio_ffa_be_peer *peer, uint16_t id);
TEE_Result virtio_ffa_be_release_areas(struct virtio_ffa_be_peer *peer);
/* Frontend helpers are called with the association mutex held. */
void virtio_ffa_areas_reset(struct virtio_ffa *ffa);
TEE_Result virtio_ffa_areas_reclaim(struct virtio_ffa *ffa);
TEE_Result virtio_ffa_area_event(struct virtio_ffa *ffa, const uint8_t *event,
				 size_t size);

void virtio_ffa_decode_regs(const uint64_t *regs, void *buffer);
void virtio_ffa_encode_regs(const void *buffer, size_t size, uint64_t *regs);
TEE_Result virtio_ffa_error(const void *failed_header, uint16_t code,
			    void *response, size_t *response_size);

static inline uint16_t virtio_ffa_bus_result_from_tee(TEE_Result res)
{
	if (res == TEE_ERROR_BUSY)
		return FFA_BUS_RESULT_BUSY;
	if (res)
		return FFA_BUS_RESULT_ERROR;
	return FFA_BUS_RESULT_SUCCESS;
}

/* Caller holds the association mutex; no other exchange may use its token. */
TEE_Result virtio_ffa_exchange(struct virtio_ffa *ffa, void *request,
			       size_t request_size, void *response,
			       size_t *response_size);

#endif /* __VIRTIO_FFA_PRIVATE_H */
