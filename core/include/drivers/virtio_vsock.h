/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __DRIVERS_VIRTIO_VSOCK_H
#define __DRIVERS_VIRTIO_VSOCK_H

/* Standard socket-device packets and the OP-TEE driver/device adapters. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tee_api_types.h>

#define VIRTIO_ID_VSOCK			19
#define VIRTIO_VSOCK_F_STREAM		0
#define VIRTIO_VSOCK_F_SEQPACKET		1
#define VIRTIO_VSOCK_F_NO_IMPLIED_STREAM	2
#define VIRTIO_VSOCK_HDR_SIZE		44
#define VIRTIO_VSOCK_TYPE_STREAM		1
#define VIRTIO_VSOCK_TYPE_SEQPACKET	2

#define VIRTIO_VSOCK_OP_REQUEST		1
#define VIRTIO_VSOCK_OP_RESPONSE		2
#define VIRTIO_VSOCK_OP_RST			3
#define VIRTIO_VSOCK_OP_SHUTDOWN		4
#define VIRTIO_VSOCK_OP_RW			5
#define VIRTIO_VSOCK_OP_CREDIT_UPDATE	6
#define VIRTIO_VSOCK_OP_CREDIT_REQUEST	7
#define VIRTIO_VSOCK_SHUTDOWN_RCV		1
#define VIRTIO_VSOCK_SHUTDOWN_SEND		2
#define VIRTIO_VSOCK_EVENT_TRANSPORT_RESET	0

#define VIRTIO_VSOCK_VQ_RX			0
#define VIRTIO_VSOCK_VQ_TX			1
#define VIRTIO_VSOCK_VQ_EVENT		2
#define VIRTIO_VSOCK_VQ_COUNT		3
#define VIRTIO_VSOCK_BE_NAME		"virtio-vsock"

/* Codecs access these fields through the 44-byte little-endian wire header. */
struct virtio_vsock_hdr {
	uint64_t src_cid;
	uint64_t dst_cid;
	uint32_t src_port;
	uint32_t dst_port;
	uint32_t len;
	uint16_t type;
	uint16_t op;
	uint32_t flags;
	uint32_t buf_alloc;
	uint32_t fwd_cnt;
};

void virtio_vsock_decode_header(const void *buffer,
				struct virtio_vsock_hdr *hdr);
void virtio_vsock_encode_header(void *buffer,
				const struct virtio_vsock_hdr *hdr);

struct virtio_device;
struct virtio_be_dev;
struct tee_vsock_endpoint;

/* Acquire by local CID. Release with tee_vsock_endpoint_put(). */
struct tee_vsock_endpoint *virtio_vsock_acquire_endpoint(uint64_t cid);

/* Caller retains @vdev. Concurrent progress returns TEE_ERROR_BUSY. */
TEE_Result virtio_vsock_process(struct virtio_device *vdev, size_t budget);

/* Configure before exposing the device; guest CID must be in [3, 2^32-2]. */
TEE_Result virtio_vsock_be_set_cid(struct virtio_be_dev *vbe_dev, uint64_t cid);
struct tee_vsock_endpoint *
virtio_vsock_be_get_endpoint(struct virtio_be_dev *vbe_dev);
/* The owner retains the device. Overlapping work returns TEE_ERROR_BUSY. */
TEE_Result virtio_vsock_be_process(struct virtio_be_dev *vbe_dev,
				   size_t budget);
/* Acquire by guest CID. Release with tee_vsock_endpoint_put(). */
struct tee_vsock_endpoint *virtio_vsock_be_acquire_endpoint(uint64_t cid);
/* Serialize with device control. Active packet processing returns BUSY. */
TEE_Result virtio_vsock_be_transport_reset(struct virtio_be_dev *vbe_dev,
					   uint64_t cid);

#endif /* __DRIVERS_VIRTIO_VSOCK_H */
