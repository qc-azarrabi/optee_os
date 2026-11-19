// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <string.h>
#include <utee_defines.h>

#include "virtio_ffa_private.h"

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
