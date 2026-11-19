/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __VIRTIO_FFA_PRIVATE_H
#define __VIRTIO_FFA_PRIVATE_H

#include <drivers/virtio_ffa.h>
#include <kernel/ffa_service.h>

#define VIRTIO_FFA_PAYLOAD_SIZE	(FFA_DIRECT_MSG_WORDS * sizeof(uint64_t))

#define VIRTIO_FFA_MEMORY_ATTEMPTS	8
#define VIRTIO_FFA_MEMORY_RETRY_US	50

void virtio_ffa_decode_regs(const uint64_t *regs, void *buffer);
void virtio_ffa_encode_regs(const void *buffer, size_t size, uint64_t *regs);

#endif /* __VIRTIO_FFA_PRIVATE_H */
