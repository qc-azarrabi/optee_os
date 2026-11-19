// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_vsock.h>
#include <io.h>

void virtio_vsock_decode_header(const void *buffer,
				struct virtio_vsock_hdr *hdr)
{
	const uint8_t *p = buffer;

	*hdr = (struct virtio_vsock_hdr){
		.src_cid = get_unaligned_le64(p),
		.dst_cid = get_unaligned_le64(p + 8),
		.src_port = get_unaligned_le32(p + 16),
		.dst_port = get_unaligned_le32(p + 20),
		.len = get_unaligned_le32(p + 24),
		.type = get_unaligned_le16(p + 28),
		.op = get_unaligned_le16(p + 30),
		.flags = get_unaligned_le32(p + 32),
		.buf_alloc = get_unaligned_le32(p + 36),
		.fwd_cnt = get_unaligned_le32(p + 40),
	};
}

void virtio_vsock_encode_header(void *buffer,
				const struct virtio_vsock_hdr *hdr)
{
	uint8_t *p = buffer;

	put_unaligned_le64(p, hdr->src_cid);
	put_unaligned_le64(p + 8, hdr->dst_cid);
	put_unaligned_le32(p + 16, hdr->src_port);
	put_unaligned_le32(p + 20, hdr->dst_port);
	put_unaligned_le32(p + 24, hdr->len);
	put_unaligned_le16(p + 28, hdr->type);
	put_unaligned_le16(p + 30, hdr->op);
	put_unaligned_le32(p + 32, hdr->flags);
	put_unaligned_le32(p + 36, hdr->buf_alloc);
	put_unaligned_le32(p + 40, hdr->fwd_cnt);
}
