// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <drivers/virtio_msg.h>
#include <utee_defines.h>

static_assert(VIRTIO_MSG_HEADER_SIZE == 8);

/* @size includes carrier padding. @max_size limits the message length. */
TEE_Result virtio_msg_read_header(const void *buffer, size_t size,
				  size_t max_size,
				  struct virtio_msg_header *header)
{
	const struct virtio_msg *msg = buffer;

	if (size < VIRTIO_MSG_HEADER_SIZE)
		return TEE_ERROR_BAD_FORMAT;

	*header = (struct virtio_msg_header){
		.type = msg->type & VIRTIO_MSG_TYPE_MASK,
		.msg_id = msg->msg_id,
		.dev_num = TEE_U16_FROM_LITTLE_ENDIAN(msg->dev_num),
		.token = TEE_U16_FROM_LITTLE_ENDIAN(msg->token),
		.msg_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size),
	};

	if (header->msg_size < VIRTIO_MSG_HEADER_SIZE ||
	    header->msg_size > size || header->msg_size > max_size)
		return TEE_ERROR_BAD_FORMAT;

	if (virtio_msg_is_event(header->msg_id) &&
	    virtio_msg_is_response(header->type))
		return TEE_ERROR_BAD_FORMAT;

	return TEE_SUCCESS;
}
