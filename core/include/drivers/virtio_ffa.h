/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __DRIVERS_VIRTIO_FFA_H
#define __DRIVERS_VIRTIO_FFA_H

/* Direct-message control and polled events for the Virtio-msg/FF-A binding. */

#include <drivers/virtio_msg.h>

#define VIRTIO_FFA_DRIVER_UUID \
	{ 0x89d07fbd, 0x2b479567, 0x0cdb7fb4, 0x9d719a5d }
#define VIRTIO_FFA_DEVICE_UUID \
	{ 0xb52860c6, 0xa14a9824, 0xda77e79d, 0xf0ab2261 }

#define VIRTIO_FFA_VERSION		0x00010000
#define VIRTIO_FFA_MAX_SIZE		104
#define VIRTIO_FFA_MAX_AREAS		4
/* Notification ID zero is valid. */
#define VIRTIO_FFA_NO_NOTIF		UINT16_MAX

/* Bus address bits [63:48] hold the area ID and [47:0] the byte offset. */
#define FFA_BUS_AREA_ID_SHIFT		48
#define FFA_BUS_AREA_OFFSET_MASK	GENMASK_64(47, 0)

#define FFA_BUS_ADDR(id, off) \
	(SHIFT_U64(id, FFA_BUS_AREA_ID_SHIFT) | \
	 ((off) & FFA_BUS_AREA_OFFSET_MASK))
#define FFA_BUS_ADDR_AREA_ID(addr) \
	((uint16_t)((uint64_t)(addr) >> FFA_BUS_AREA_ID_SHIFT))
#define FFA_BUS_ADDR_OFFSET(addr)	((addr) & FFA_BUS_AREA_OFFSET_MASK)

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
#define FFA_BUS_F_NOTIF_SEND		BIT32(5)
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

struct virtio_ffa_device_config {
	uint16_t peer_id;
	const char *type_name;
};

/* Register @devices during platform boot, before accepting direct requests. */
TEE_Result virtio_ffa_be_init(const struct virtio_ffa_device_config *devices,
			      size_t count);

#endif /* __DRIVERS_VIRTIO_FFA_H */
