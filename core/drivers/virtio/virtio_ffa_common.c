// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

bool virtio_ffa_valid_attributes(uint32_t attributes)
{
	uint32_t shareability = attributes & GENMASK_32(5, 4);
	uint32_t allowed = FFA_BUS_AREA_WRITE | FFA_BUS_AREA_RETAIN |
			   GENMASK_32(5, 4) | FFA_BUS_AREA_WRITE_BACK |
			   FFA_BUS_AREA_NORMAL | FFA_BUS_AREA_NON_SECURE;
	uint32_t required = FFA_BUS_AREA_WRITE_BACK | FFA_BUS_AREA_NORMAL |
			    FFA_BUS_AREA_NON_SECURE;

	/* This coherent-memory profile uses SHARE without execute access. */
	return !(attributes & ~allowed) &&
	       (attributes & required) == required &&
	       (shareability == FFA_BUS_AREA_INNER_SHAREABLE ||
		shareability == FFA_BUS_AREA_OUTER_SHAREABLE);
}

void virtio_ffa_decode_regs(const uint64_t *regs, void *buffer)
{
	uint64_t words[FFA_DIRECT_MSG_WORDS] = { };
	size_t n = 0;

	for (n = 0; n < FFA_DIRECT_MSG_WORDS; n++)
		words[n] = TEE_U64_TO_LITTLE_ENDIAN(regs[n]);
	memcpy(buffer, words, sizeof(words));
}

void virtio_ffa_encode_regs(const void *buffer, size_t size, uint64_t *regs)
{
	uint64_t words[FFA_DIRECT_MSG_WORDS] = { };
	size_t n = 0;

	memcpy(words, buffer, size);
	for (n = 0; n < FFA_DIRECT_MSG_WORDS; n++)
		regs[n] = TEE_U64_FROM_LITTLE_ENDIAN(words[n]);
}

TEE_Result virtio_ffa_error(const void *failed_header, uint16_t code,
			    void *response, size_t *response_size)
{
	struct virtio_msg *msg = response;
	struct virtio_ffa_msg_error_resp *resp = NULL;

	resp = virtio_msg_init(msg, *response_size,
			       VIRTIO_MSG_TYPE_BUS | VIRTIO_MSG_TYPE_RESPONSE,
			       FFA_BUS_MSG_ERROR, 0, 0, sizeof(*resp));
	if (!resp)
		return TEE_ERROR_SHORT_BUFFER;

	if (failed_header)
		memcpy(resp->failed_header, failed_header,
		       sizeof(resp->failed_header));
	resp->code = TEE_U16_TO_LITTLE_ENDIAN(code);

	*response_size = TEE_U16_FROM_LITTLE_ENDIAN(msg->msg_size);

	return TEE_SUCCESS;
}
