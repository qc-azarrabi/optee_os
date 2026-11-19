/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __TEE_TEE_VSOCK_H
#define __TEE_TEE_VSOCK_H

/* Bounded stream sockets for one explicitly authorized pair of endpoints. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <tee_api_types.h>

#define TEE_VSOCK_CID_HOST		2
#define TEE_VSOCK_PORT_ANY		UINT32_MAX
#define TEE_VSOCK_MAX_CONNECTIONS	8
#define TEE_VSOCK_MAX_LISTENERS		4
#define TEE_VSOCK_BUFFER_SIZE		4096
#define TEE_VSOCK_MAX_PAYLOAD		4096

struct tee_vsock;
struct tee_vsock_endpoint;
struct virtio_vsock_hdr;

struct tee_vsock_endpoint_ops {
	/* Try to send queued packets after releasing the socket lock. */
	void (*transmit)(struct tee_vsock_endpoint *ep);
	/* Request deferred processing without blocking. */
	void (*schedule)(struct tee_vsock_endpoint *ep);
};

enum tee_vsock_state {
	TEE_VSOCK_LISTEN,
	TEE_VSOCK_CONNECTING,
	TEE_VSOCK_ESTABLISHED,
	TEE_VSOCK_CLOSING,
	TEE_VSOCK_CLOSED,
};

/* Socket operations are nonblocking. Retry on TEE_ERROR_BUSY. */
TEE_Result tee_vsock_listen(struct tee_vsock_endpoint *ep, uint32_t port,
			    size_t backlog, struct tee_vsock **sockp);
TEE_Result tee_vsock_accept(struct tee_vsock *listener,
			    struct tee_vsock **sockp);
TEE_Result tee_vsock_connect(struct tee_vsock_endpoint *ep,
			     uint32_t local_port, uint32_t peer_port,
			     struct tee_vsock **sockp);
TEE_Result tee_vsock_get_state(struct tee_vsock *sock,
			       enum tee_vsock_state *state);
TEE_Result tee_vsock_send(struct tee_vsock *sock, const void *buffer,
			  size_t size, size_t *sent);

/* A successful zero-byte read at peer send shutdown denotes EOF. */
TEE_Result tee_vsock_recv(struct tee_vsock *sock, void *buffer,
			  size_t size, size_t *received);
TEE_Result tee_vsock_shutdown(struct tee_vsock *sock, uint32_t flags);

/* The connection may await a peer reset after the handle is released. */
TEE_Result tee_vsock_close(struct tee_vsock *sock);

/* The transport holds an endpoint reference throughout each operation. */
TEE_Result tee_vsock_endpoint_create(uint64_t local_cid, uint64_t peer_cid,
				     const struct tee_vsock_endpoint_ops *ops,
				     struct tee_vsock_endpoint **epp);

/* Wake socket users after processing the queues on a yielding thread. */
void tee_vsock_endpoint_notify(struct tee_vsock_endpoint *ep);

/* Discard old flows on the next endpoint access while preserving listeners. */
void tee_vsock_endpoint_reset_flows(struct tee_vsock_endpoint *ep);

/* Caller holds a live endpoint reference. */
struct tee_vsock_endpoint *
tee_vsock_endpoint_get(struct tee_vsock_endpoint *ep);
void tee_vsock_endpoint_put(struct tee_vsock_endpoint *ep);

/* Start @generation at zero. Retry the socket operation after each wakeup. */
TEE_Result tee_vsock_endpoint_wait(struct tee_vsock_endpoint *ep,
				   uint32_t *generation,
				   uint32_t timeout_ms);

/* Permanently close the endpoint and disconnect its application sockets. */
void tee_vsock_endpoint_disconnect(struct tee_vsock_endpoint *ep);

/* Mark disconnected and return true if users still need to be woken. */
bool tee_vsock_endpoint_retire(struct tee_vsock_endpoint *ep);

/* Disconnect flows and update CIDs. BUSY leaves the endpoint unchanged. */
TEE_Result tee_vsock_endpoint_reset(struct tee_vsock_endpoint *ep,
				    uint64_t local_cid, uint64_t peer_cid);

/* Reserve RX storage and hold the endpoint mutex before borrowing a chain. */
TEE_Result tee_vsock_rx_acquire(struct tee_vsock_endpoint *ep);

/* Return the payload destination, or NULL if no payload copy is needed. */
void *tee_vsock_rx_prepare(struct tee_vsock_endpoint *ep,
			   const struct virtio_vsock_hdr *hdr,
			   uint64_t available);

/* Commit the prepared packet, or pass NULL to discard it, then unlock. */
void tee_vsock_rx_release(struct tee_vsock_endpoint *ep,
			  const struct virtio_vsock_hdr *hdr);

/* BUSY/OUT_OF_MEMORY leave the incoming packet unconsumed for retry. */
TEE_Result tee_vsock_receive(struct tee_vsock_endpoint *ep,
			     const struct virtio_vsock_hdr *hdr,
			     const void *payload, size_t size);

/* Process pending work and borrow a packet under the endpoint mutex. */
TEE_Result tee_vsock_tx_acquire(struct tee_vsock_endpoint *ep,
				struct virtio_vsock_hdr *hdr,
				const void **payload);

/* Publish @size payload bytes, or leave the packet queued when !sent. */
void tee_vsock_tx_release(struct tee_vsock_endpoint *ep, size_t size,
			  bool sent);

#endif /* __TEE_TEE_VSOCK_H */
