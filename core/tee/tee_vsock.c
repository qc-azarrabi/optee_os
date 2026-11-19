// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <atomic.h>
#include <drivers/virtio_vsock.h>
#include <kernel/delay.h>
#include <kernel/mutex.h>
#include <kernel/panic.h>
#include <kernel/refcount.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <sys/queue.h>
#include <tee/tee_vsock.h>
#include <util.h>

#define VSOCK_RESET_FLOWS	BIT32(0)
#define VSOCK_DISCONNECT	BIT32(1)

#define VSOCK_SHUTDOWN_BOTH \
	(VIRTIO_VSOCK_SHUTDOWN_RCV | VIRTIO_VSOCK_SHUTDOWN_SEND)
#define VSOCK_CONNECT_TIMEOUT_US	5000000
#define VSOCK_CLOSE_TIMEOUT_US		1000000
#define VSOCK_EPHEMERAL_PORT_START	49152

#define VSOCK_DATA_PACKETS	8
#define VSOCK_CONTROL_PACKETS	16
#define VSOCK_SOCKET_COUNT \
	(TEE_VSOCK_MAX_CONNECTIONS + TEE_VSOCK_MAX_LISTENERS)

struct tee_vsock {
	/* A free socket slot has no endpoint. */
	struct tee_vsock_endpoint *ep;
	enum tee_vsock_state state;
	uint32_t local_port;
	uint32_t peer_port;
	uint32_t shutdown;
	uint32_t peer_shutdown;
	uint64_t deadline;
	bool reset_error;

	/* Reserved transmissions, published bytes and peer consumption. */
	struct {
		uint32_t tx_cnt;
		uint32_t sent_cnt;
		uint32_t peer_fwd_cnt;
		uint32_t peer_buf_alloc;
		bool credit_requested;
	} tx;

	/* Receive buffers and credits returned to the peer. */
	struct {
		STAILQ_HEAD(, vsock_packet) queue;
		struct vsock_packet *tail;
		size_t bytes;
		uint32_t fwd_cnt;
		bool credit_pending;
		bool credit_queued;
	} rx;

	/* Pending connection. */
	struct tee_vsock *parent;
	STAILQ_ENTRY(tee_vsock) accept_link;

	/* Listening socket. */
	STAILQ_HEAD(, tee_vsock) accept_queue;
	size_t backlog;
	size_t pending;
};

struct vsock_packet {
	STAILQ_ENTRY(vsock_packet) link;
	struct tee_vsock *sock;
	struct virtio_vsock_hdr hdr;
	size_t offset;
	uint8_t data[];
};

struct vsock_rx {
	struct vsock_packet *spare;
	struct vsock_packet *reply;
	struct vsock_packet *packet;
	struct tee_vsock *sock;
	bool valid;
	bool waiting_for_spare;
};

struct tee_vsock_endpoint {
	struct refcount refs;
	bool disconnected;
	uint32_t reset_pending;
	uint32_t wake_on_unlock;
	const struct tee_vsock_endpoint_ops *ops;
	/* Acquire the endpoint mutex before locking a queue. */
	struct mutex mutex;
	struct condvar activity;
	uint32_t generation;
	uint64_t local_cid;
	uint64_t peer_cid;
	uint32_t next_port;
	size_t data_packets;
	size_t control_packets;
	struct vsock_rx rx;

	STAILQ_HEAD(, vsock_packet) packets;
	struct tee_vsock sockets[VSOCK_SOCKET_COUNT];
};

static bool valid_cids(uint64_t local, uint64_t peer)
{
	return local != peer &&
	       local >= TEE_VSOCK_CID_HOST && local < UINT32_MAX &&
	       peer >= TEE_VSOCK_CID_HOST && peer < UINT32_MAX;
}

static struct vsock_packet *alloc_packet(struct tee_vsock_endpoint *ep,
					 size_t size)
{
	struct vsock_packet *pkt = NULL;

	if ((size && ep->data_packets == VSOCK_DATA_PACKETS) ||
	    (!size && ep->control_packets == VSOCK_CONTROL_PACKETS))
		return NULL;

	pkt = calloc(1, sizeof(*pkt) + size);
	if (!pkt)
		return NULL;

	if (size)
		ep->data_packets++;
	else
		ep->control_packets++;

	return pkt;
}

static void free_packet(struct tee_vsock_endpoint *ep, struct vsock_packet *pkt)
{
	if (pkt->hdr.op == VIRTIO_VSOCK_OP_RW)
		ep->data_packets--;
	else
		ep->control_packets--;
	if (pkt->sock && pkt->hdr.op == VIRTIO_VSOCK_OP_CREDIT_UPDATE)
		pkt->sock->rx.credit_queued = false;
	free(pkt);
}

static void enqueue(struct vsock_packet *pkt, struct tee_vsock *sock,
		    uint16_t op, uint32_t flags)
{
	struct tee_vsock_endpoint *ep = sock->ep;

	/* A reset may outlive its socket. */
	if (op != VIRTIO_VSOCK_OP_RST)
		pkt->sock = sock;
	pkt->hdr = (struct virtio_vsock_hdr){
		.src_cid = ep->local_cid,
		.dst_cid = ep->peer_cid,
		.src_port = sock->local_port,
		.dst_port = sock->peer_port,
		.type = VIRTIO_VSOCK_TYPE_STREAM,
		.op = op,
		.flags = flags,
		.buf_alloc = TEE_VSOCK_BUFFER_SIZE,
		.fwd_cnt = sock->rx.fwd_cnt,
	};
	if (op == VIRTIO_VSOCK_OP_CREDIT_UPDATE)
		sock->rx.credit_queued = true;
	STAILQ_INSERT_TAIL(&ep->packets, pkt, link);
}

/* Keep control packets when only the peer receive side has closed. */
static void purge_packets(struct tee_vsock *sock, bool data_only)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = NULL;
	struct vsock_packet *next = NULL;

	STAILQ_FOREACH_SAFE(pkt, &ep->packets, link, next) {
		if (pkt->sock != sock)
			continue;
		if (data_only && pkt->hdr.op != VIRTIO_VSOCK_OP_RW)
			continue;
		STAILQ_REMOVE(&ep->packets, pkt, vsock_packet, link);
		if (pkt->hdr.op == VIRTIO_VSOCK_OP_RW)
			sock->tx.tx_cnt -= pkt->hdr.len - pkt->offset;
		free_packet(ep, pkt);
	}
}

static struct vsock_packet *alloc_rx_packet(void)
{
	return calloc(1, sizeof(struct vsock_packet) + TEE_VSOCK_MAX_PAYLOAD);
}

static void pop_rx_packet(struct tee_vsock *sock)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = STAILQ_FIRST(&sock->rx.queue);

	STAILQ_REMOVE_HEAD(&sock->rx.queue, link);
	if (STAILQ_EMPTY(&sock->rx.queue))
		sock->rx.tail = NULL;
	if (ep->rx.spare) {
		free(pkt);
	} else {
		pkt->hdr.len = 0;
		pkt->offset = 0;
		ep->rx.spare = pkt;
		if (ep->rx.waiting_for_spare) {
			ep->rx.waiting_for_spare = false;
			ep->ops->schedule(ep);
		}
	}
}

static void discard_rx(struct tee_vsock *sock)
{
	while (!STAILQ_EMPTY(&sock->rx.queue))
		pop_rx_packet(sock);
	sock->rx.bytes = 0;
}

static void free_socket(struct tee_vsock *sock)
{
	purge_packets(sock, false);
	if (sock->parent) {
		STAILQ_REMOVE(&sock->parent->accept_queue, sock, tee_vsock,
			      accept_link);
		sock->parent->pending--;
	}
	discard_rx(sock);
	*sock = (struct tee_vsock){ };
}

static void close_flow(struct tee_vsock *sock, bool error)
{
	if (sock->parent || sock->state == TEE_VSOCK_CLOSING) {
		free_socket(sock);
		return;
	}

	purge_packets(sock, false);
	sock->state = TEE_VSOCK_CLOSED;
	sock->reset_error = error;
}

static struct tee_vsock *alloc_socket(struct tee_vsock_endpoint *ep,
				      bool listen)
{
	size_t count = 0;
	size_t n = 0;
	struct tee_vsock *slot = NULL;

	for (n = 0; n < VSOCK_SOCKET_COUNT; n++) {
		struct tee_vsock *sock = &ep->sockets[n];
		bool is_listener = sock->state == TEE_VSOCK_LISTEN;

		if (!sock->ep) {
			if (!slot)
				slot = sock;
			continue;
		}
		if (is_listener == listen)
			count++;
	}
	if (!slot || count >= (listen ? TEE_VSOCK_MAX_LISTENERS :
				      TEE_VSOCK_MAX_CONNECTIONS))
		return NULL;

	*slot = (struct tee_vsock){ .ep = ep };
	STAILQ_INIT(&slot->accept_queue);
	STAILQ_INIT(&slot->rx.queue);

	return slot;
}

static struct tee_vsock *find_socket(struct tee_vsock_endpoint *ep,
				     const struct virtio_vsock_hdr *hdr)
{
	struct tee_vsock *listener = NULL;
	size_t n = 0;

	for (n = 0; n < VSOCK_SOCKET_COUNT; n++) {
		struct tee_vsock *sock = &ep->sockets[n];

		if (!sock->ep || sock->local_port != hdr->dst_port)
			continue;

		/* Prefer an existing connection over its listener. */
		if (sock->state == TEE_VSOCK_LISTEN) {
			if (hdr->op == VIRTIO_VSOCK_OP_REQUEST)
				listener = sock;
			continue;
		}
		if (sock->state != TEE_VSOCK_CLOSED &&
		    sock->peer_port == hdr->src_port)
			return sock;
	}

	return listener;
}

static bool port_used(struct tee_vsock_endpoint *ep, uint32_t port)
{
	size_t n = 0;

	for (n = 0; n < VSOCK_SOCKET_COUNT; n++)
		if (ep->sockets[n].ep && ep->sockets[n].local_port == port)
			return true;

	return false;
}

static uint32_t peer_space(struct tee_vsock *sock)
{
	uint32_t limit = MIN(sock->tx.peer_buf_alloc, (uint32_t)INT32_MAX);
	uint32_t outstanding = sock->tx.tx_cnt - sock->tx.peer_fwd_cnt;

	/* A smaller peer window must not turn subtraction into free credits. */
	if (outstanding >= limit)
		return 0;

	return limit - outstanding;
}

static bool update_peer_credit(struct tee_vsock *sock,
			       const struct virtio_vsock_hdr *hdr)
{
	uint32_t forwarded = hdr->fwd_cnt - sock->tx.peer_fwd_cnt;
	uint32_t outstanding = sock->tx.sent_cnt - sock->tx.peer_fwd_cnt;

	/* The peer cannot consume bytes that have not reached the wire. */
	if (forwarded > outstanding)
		return false;

	sock->tx.peer_fwd_cnt = hdr->fwd_cnt;
	sock->tx.peer_buf_alloc = hdr->buf_alloc;
	if (hdr->op == VIRTIO_VSOCK_OP_CREDIT_UPDATE || peer_space(sock))
		sock->tx.credit_requested = false;

	return true;
}

static void request_credit(struct tee_vsock *sock)
{
	struct vsock_packet *pkt = NULL;

	if (sock->tx.credit_requested)
		return;

	pkt = alloc_packet(sock->ep, 0);
	if (!pkt)
		return;

	enqueue(pkt, sock, VIRTIO_VSOCK_OP_CREDIT_REQUEST, 0);
	sock->tx.credit_requested = true;
}

static void return_credit(struct tee_vsock *sock, size_t size)
{
	if (!size)
		return;

	sock->rx.fwd_cnt += size;
	sock->rx.credit_pending = true;
}

static void send_pending_credit(struct tee_vsock *sock)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = NULL;

	if (!sock->rx.credit_pending || sock->rx.credit_queued)
		return;

	/* Any queued packet for this socket carries the latest credits. */
	STAILQ_FOREACH(pkt, &ep->packets, link)
		if (pkt->sock == sock)
			return;

	pkt = alloc_packet(ep, 0);
	if (pkt)
		enqueue(pkt, sock, VIRTIO_VSOCK_OP_CREDIT_UPDATE, 0);
}

static void reset_reply(struct tee_vsock_endpoint *ep,
			struct vsock_packet *reply,
			const struct virtio_vsock_hdr *hdr,
			struct tee_vsock *sock)
{
	reply->hdr = (struct virtio_vsock_hdr){
		.src_cid = ep->local_cid,
		.dst_cid = ep->peer_cid,
		.src_port = hdr->dst_port,
		.dst_port = hdr->src_port,
		.type = hdr->type,
		.op = VIRTIO_VSOCK_OP_RST,
	};
	/* Rejecting a connection request must leave the listener open. */
	if (sock && sock->state != TEE_VSOCK_LISTEN) {
		reply->hdr.buf_alloc = TEE_VSOCK_BUFFER_SIZE;
		reply->hdr.fwd_cnt = sock->rx.fwd_cnt;
		close_flow(sock, true);
	}
	/* Responding to RST would create an endless reset exchange. */
	if (hdr->op == VIRTIO_VSOCK_OP_RST)
		free_packet(ep, reply);
	else
		STAILQ_INSERT_TAIL(&ep->packets, reply, link);
}

static bool finish_peer_close(struct tee_vsock *sock,
			      struct vsock_packet *reply)
{
	if (sock->peer_shutdown != VSOCK_SHUTDOWN_BOTH || sock->rx.bytes)
		return false;

	enqueue(reply, sock, VIRTIO_VSOCK_OP_RST, 0);
	close_flow(sock, false);

	return true;
}

TEE_Result tee_vsock_endpoint_create(uint64_t local_cid, uint64_t peer_cid,
				     const struct tee_vsock_endpoint_ops *ops,
				     struct tee_vsock_endpoint **epp)
{
	struct tee_vsock_endpoint *ep = NULL;

	if (!valid_cids(local_cid, peer_cid) || !ops || !ops->transmit ||
	    !ops->schedule)
		return TEE_ERROR_BAD_PARAMETERS;

	ep = calloc(1, sizeof(*ep));
	if (!ep)
		return TEE_ERROR_OUT_OF_MEMORY;

	ep->rx.spare = alloc_rx_packet();
	if (!ep->rx.spare) {
		free(ep);
		return TEE_ERROR_OUT_OF_MEMORY;
	}

	ep->local_cid = local_cid;
	ep->peer_cid = peer_cid;
	ep->ops = ops;
	ep->next_port = VSOCK_EPHEMERAL_PORT_START;

	refcount_set(&ep->refs, 1);
	mutex_init(&ep->mutex);
	condvar_init(&ep->activity);
	STAILQ_INIT(&ep->packets);

	*epp = ep;

	return TEE_SUCCESS;
}

struct tee_vsock_endpoint *
tee_vsock_endpoint_get(struct tee_vsock_endpoint *ep)
{
	if (!refcount_inc(&ep->refs))
		panic();

	return ep;
}

static void reset_sockets(struct tee_vsock_endpoint *ep)
{
	struct vsock_packet *pkt = NULL;
	size_t n = 0;

	while ((pkt = STAILQ_FIRST(&ep->packets))) {
		STAILQ_REMOVE_HEAD(&ep->packets, link);
		free_packet(ep, pkt);
	}
	for (n = 0; n < VSOCK_SOCKET_COUNT; n++) {
		struct tee_vsock *sock = &ep->sockets[n];

		if (!sock->ep ||
		    (!ep->disconnected && sock->state == TEE_VSOCK_LISTEN))
			continue;
		discard_rx(sock);
		close_flow(sock, true);
	}
}

/* Apply a reset under the endpoint mutex or on the last reference. */
static void apply_pending_reset(struct tee_vsock_endpoint *ep)
{
	uint32_t flags = __atomic_exchange_n(&ep->reset_pending, 0,
					     __ATOMIC_ACQUIRE);

	if (flags & VSOCK_DISCONNECT)
		ep->disconnected = true;
	if (flags)
		reset_sockets(ep);
}

void tee_vsock_endpoint_put(struct tee_vsock_endpoint *ep)
{
	if (refcount_dec(&ep->refs)) {
		/* The last user may have held the mutex during bus teardown. */
		apply_pending_reset(ep);
		free(ep->rx.spare);
		condvar_destroy(&ep->activity);
		mutex_destroy(&ep->mutex);
		free(ep);
	}
}

static void unlock_endpoint(struct tee_vsock_endpoint *ep)
{
	mutex_unlock(&ep->mutex);
	if (__atomic_exchange_n(&ep->wake_on_unlock, 0, __ATOMIC_ACQ_REL))
		ep->ops->schedule(ep);
}

/* The driver takes the endpoint mutex again in tee_vsock_tx_acquire(). */
static void unlock_and_transmit(struct tee_vsock_endpoint *ep)
{
	bool pending = !STAILQ_EMPTY(&ep->packets);

	unlock_endpoint(ep);
	if (pending)
		ep->ops->transmit(ep);
}

/* A contended worker is woken by the socket user that releases the mutex. */
static bool lock_endpoint(struct tee_vsock_endpoint *ep, bool worker)
{
	if (worker)
		__atomic_store_n(&ep->wake_on_unlock, 1, __ATOMIC_RELEASE);
	if (!mutex_trylock(&ep->mutex))
		return false;
	if (worker)
		atomic_store_u32(&ep->wake_on_unlock, 0);
	apply_pending_reset(ep);

	return true;
}

/* Notify applications after the worker has released its queue locks. */
void tee_vsock_endpoint_notify(struct tee_vsock_endpoint *ep)
{
	mutex_lock(&ep->mutex);
	apply_pending_reset(ep);
	ep->generation++;
	condvar_broadcast(&ep->activity);
	unlock_endpoint(ep);
}

TEE_Result tee_vsock_endpoint_wait(struct tee_vsock_endpoint *ep,
				   uint32_t *generation,
				   uint32_t timeout_ms)
{
	TEE_Result res = TEE_SUCCESS;

	if (!timeout_ms)
		return TEE_ERROR_BAD_PARAMETERS;

	mutex_lock(&ep->mutex);
	apply_pending_reset(ep);
	/* A worker may have completed between the socket call and this wait. */
	if (!ep->disconnected && ep->generation == *generation)
		res = condvar_wait_timeout(&ep->activity, &ep->mutex,
					   timeout_ms);

	if (ep->disconnected)
		res = TEE_ERROR_COMMUNICATION;
	*generation = ep->generation;
	unlock_endpoint(ep);

	return res;
}

void tee_vsock_endpoint_reset_flows(struct tee_vsock_endpoint *ep)
{
	__atomic_fetch_or(&ep->reset_pending, VSOCK_RESET_FLOWS,
			  __ATOMIC_RELEASE);
}

TEE_Result tee_vsock_endpoint_reset(struct tee_vsock_endpoint *ep,
				    uint64_t local_cid, uint64_t peer_cid)
{
	if (!valid_cids(local_cid, peer_cid))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!lock_endpoint(ep, true))
		return TEE_ERROR_BUSY;

	if (ep->disconnected) {
		unlock_endpoint(ep);
		return TEE_ERROR_BAD_STATE;
	}
	reset_sockets(ep);
	ep->local_cid = local_cid;
	ep->peer_cid = peer_cid;
	unlock_endpoint(ep);

	return TEE_SUCCESS;
}

void tee_vsock_endpoint_disconnect(struct tee_vsock_endpoint *ep)
{
	mutex_lock(&ep->mutex);
	ep->disconnected = true;
	reset_sockets(ep);
	condvar_broadcast(&ep->activity);
	unlock_endpoint(ep);
}

bool tee_vsock_endpoint_retire(struct tee_vsock_endpoint *ep)
{
	/* The caller may have no thread context for the endpoint mutex. */
	__atomic_fetch_or(&ep->reset_pending, VSOCK_DISCONNECT,
			  __ATOMIC_RELEASE);

	return refcount_val(&ep->refs) > 1;
}

TEE_Result tee_vsock_listen(struct tee_vsock_endpoint *ep, uint32_t port,
			    size_t backlog, struct tee_vsock **sockp)
{
	struct tee_vsock *sock = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (port == TEE_VSOCK_PORT_ANY || !backlog ||
	    backlog > TEE_VSOCK_MAX_CONNECTIONS)
		return TEE_ERROR_BAD_PARAMETERS;

	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (ep->disconnected) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	if (port_used(ep, port)) {
		res = TEE_ERROR_ACCESS_CONFLICT;
		goto out;
	}

	sock = alloc_socket(ep, true);
	if (!sock) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}

	sock->state = TEE_VSOCK_LISTEN;
	sock->local_port = port;
	sock->backlog = backlog;
	tee_vsock_endpoint_get(ep);
	*sockp = sock;

out:
	unlock_endpoint(ep);

	return res;
}

TEE_Result tee_vsock_accept(struct tee_vsock *listener,
			    struct tee_vsock **sockp)
{
	struct tee_vsock_endpoint *ep = listener->ep;
	struct tee_vsock *sock = NULL;
	TEE_Result res = TEE_ERROR_BUSY;

	if (!lock_endpoint(ep, false))
		return res;

	if (listener->state != TEE_VSOCK_LISTEN) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}

	sock = STAILQ_FIRST(&listener->accept_queue);
	if (sock) {
		STAILQ_REMOVE_HEAD(&listener->accept_queue, accept_link);
		sock->parent = NULL;
		listener->pending--;
		tee_vsock_endpoint_get(ep);
		*sockp = sock;
		res = TEE_SUCCESS;
	}

out:
	unlock_endpoint(ep);

	return res;
}

TEE_Result tee_vsock_connect(struct tee_vsock_endpoint *ep,
			     uint32_t local_port, uint32_t peer_port,
			     struct tee_vsock **sockp)
{
	struct tee_vsock *sock = NULL;
	struct vsock_packet *pkt = NULL;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	if (peer_port == TEE_VSOCK_PORT_ANY)
		return TEE_ERROR_BAD_PARAMETERS;

	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (ep->disconnected) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}

	if (local_port == TEE_VSOCK_PORT_ANY) {
		for (n = 0; n <= VSOCK_SOCKET_COUNT; n++) {
			local_port = ep->next_port++;
			if (ep->next_port == TEE_VSOCK_PORT_ANY)
				ep->next_port = VSOCK_EPHEMERAL_PORT_START;
			if (!port_used(ep, local_port))
				break;
		}
	} else if (port_used(ep, local_port)) {
		res = TEE_ERROR_ACCESS_CONFLICT;
		goto out;
	}

	pkt = alloc_packet(ep, 0);
	if (!pkt) {
		res = TEE_ERROR_BUSY;
		goto out;
	}

	sock = alloc_socket(ep, false);
	if (!sock) {
		free_packet(ep, pkt);
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}

	sock->state = TEE_VSOCK_CONNECTING;
	sock->local_port = local_port;
	sock->peer_port = peer_port;
	sock->deadline = timeout_init_us(VSOCK_CONNECT_TIMEOUT_US);
	enqueue(pkt, sock, VIRTIO_VSOCK_OP_REQUEST, 0);
	tee_vsock_endpoint_get(ep);
	*sockp = sock;

out:
	unlock_and_transmit(ep);

	return res;
}

TEE_Result tee_vsock_get_state(struct tee_vsock *sock,
			       enum tee_vsock_state *state)
{
	struct tee_vsock_endpoint *ep = sock->ep;

	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	*state = sock->state;
	unlock_endpoint(ep);

	return TEE_SUCCESS;
}

TEE_Result tee_vsock_send(struct tee_vsock *sock, const void *buffer,
			  size_t size, size_t *sent)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = NULL;
	uint32_t available = 0;
	TEE_Result res = TEE_SUCCESS;

	*sent = 0;
	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (sock->state == TEE_VSOCK_CONNECTING) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	if (sock->state != TEE_VSOCK_ESTABLISHED ||
	    (sock->shutdown & VIRTIO_VSOCK_SHUTDOWN_SEND) ||
	    (sock->peer_shutdown & VIRTIO_VSOCK_SHUTDOWN_RCV)) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	if (!size)
		goto out;

	available = peer_space(sock);
	if (!available) {
		request_credit(sock);
		res = TEE_ERROR_BUSY;
		goto out;
	}

	size = MIN(size, (size_t)available);
	size = MIN(size, (size_t)TEE_VSOCK_MAX_PAYLOAD);
	pkt = alloc_packet(ep, size);
	if (!pkt) {
		res = TEE_ERROR_BUSY;
		goto out;
	}

	memcpy(pkt->data, buffer, size);
	enqueue(pkt, sock, VIRTIO_VSOCK_OP_RW, 0);
	pkt->hdr.len = size;
	sock->tx.tx_cnt += size;
	*sent = size;

out:
	unlock_and_transmit(ep);

	return res;
}

TEE_Result tee_vsock_recv(struct tee_vsock *sock, void *buffer,
			  size_t size, size_t *received)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	size_t done = 0;
	TEE_Result res = TEE_SUCCESS;

	*received = 0;
	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (sock->state == TEE_VSOCK_LISTEN) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	if (!size || (sock->shutdown & VIRTIO_VSOCK_SHUTDOWN_RCV))
		goto out;
	if (!sock->rx.bytes) {
		if (sock->reset_error)
			res = TEE_ERROR_COMMUNICATION;
		else if (!(sock->peer_shutdown & VIRTIO_VSOCK_SHUTDOWN_SEND))
			res = TEE_ERROR_BUSY;
		goto out;
	}

	size = MIN(size, sock->rx.bytes);
	while (done < size) {
		struct vsock_packet *pkt = STAILQ_FIRST(&sock->rx.queue);
		size_t len = MIN(size - done, pkt->hdr.len - pkt->offset);

		memcpy((uint8_t *)buffer + done, pkt->data + pkt->offset, len);
		pkt->offset += len;
		done += len;
		if (pkt->offset == pkt->hdr.len)
			pop_rx_packet(sock);
	}

	sock->rx.bytes -= size;
	return_credit(sock, size);
	*received = size;

out:
	unlock_endpoint(ep);
	if (done)
		ep->ops->transmit(ep);
	return res;
}

static void shutdown_socket(struct tee_vsock *sock, struct vsock_packet *pkt,
			    uint32_t flags)
{
	sock->shutdown |= flags;
	if (flags & VIRTIO_VSOCK_SHUTDOWN_RCV) {
		return_credit(sock, sock->rx.bytes);
		discard_rx(sock);
	}
	enqueue(pkt, sock, VIRTIO_VSOCK_OP_SHUTDOWN, sock->shutdown);
}

TEE_Result tee_vsock_shutdown(struct tee_vsock *sock, uint32_t flags)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!flags || (flags & ~VSOCK_SHUTDOWN_BOTH))
		return TEE_ERROR_BAD_PARAMETERS;

	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (sock->state != TEE_VSOCK_ESTABLISHED) {
		res = TEE_ERROR_BAD_STATE;
		goto out;
	}
	if ((sock->shutdown & flags) == flags)
		goto out;

	pkt = alloc_packet(ep, 0);
	if (!pkt) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	shutdown_socket(sock, pkt, flags);

out:
	unlock_and_transmit(ep);

	return res;
}

static TEE_Result close_listener(struct tee_vsock *listener)
{
	struct tee_vsock_endpoint *ep = listener->ep;
	struct vsock_packet *replies[TEE_VSOCK_MAX_CONNECTIONS] = { };
	struct tee_vsock *child = NULL;
	size_t n = 0;

	/* Reserve every reset before removing any pending connection. */
	for (n = 0; n < listener->pending; n++) {
		replies[n] = alloc_packet(ep, 0);
		if (!replies[n]) {
			while (n)
				free_packet(ep, replies[--n]);
			return TEE_ERROR_BUSY;
		}
	}

	while ((child = STAILQ_FIRST(&listener->accept_queue))) {
		enqueue(replies[--n], child, VIRTIO_VSOCK_OP_RST, 0);
		free_socket(child);
	}
	free_socket(listener);

	return TEE_SUCCESS;
}

TEE_Result tee_vsock_close(struct tee_vsock *sock)
{
	struct tee_vsock_endpoint *ep = sock->ep;
	struct vsock_packet *pkt = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!lock_endpoint(ep, false))
		return TEE_ERROR_BUSY;

	if (sock->state == TEE_VSOCK_LISTEN) {
		res = close_listener(sock);
		goto out;
	}
	if (sock->state == TEE_VSOCK_CLOSED) {
		free_socket(sock);
		goto out;
	}

	pkt = alloc_packet(ep, 0);
	if (!pkt) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	if (sock->state == TEE_VSOCK_CONNECTING) {
		enqueue(pkt, sock, VIRTIO_VSOCK_OP_RST, 0);
		free_socket(sock);
		goto out;
	}

	sock->state = TEE_VSOCK_CLOSING;
	sock->deadline = timeout_init_us(VSOCK_CLOSE_TIMEOUT_US);
	shutdown_socket(sock, pkt, VSOCK_SHUTDOWN_BOTH);

out:
	unlock_and_transmit(ep);
	if (!res)
		tee_vsock_endpoint_put(ep);
	return res;
}

TEE_Result tee_vsock_rx_acquire(struct tee_vsock_endpoint *ep)
{
	TEE_Result res = TEE_ERROR_BUSY;

	if (!lock_endpoint(ep, true))
		return res;
	if (ep->disconnected) {
		res = TEE_ERROR_BAD_STATE;
		goto err;
	}
	if (!ep->rx.spare) {
		/* A socket reader returns a spare and wakes the worker. */
		ep->rx.spare = alloc_rx_packet();
		ep->rx.waiting_for_spare = !ep->rx.spare;
		if (ep->rx.waiting_for_spare)
			goto err;
	}
	ep->rx.reply = alloc_packet(ep, 0);
	if (ep->rx.reply)
		return TEE_SUCCESS;

err:
	unlock_endpoint(ep);

	return res;
}

static bool valid_header(const struct virtio_vsock_hdr *hdr, uint64_t available)
{
	if (hdr->type != VIRTIO_VSOCK_TYPE_STREAM ||
	    hdr->len > available || hdr->len > TEE_VSOCK_MAX_PAYLOAD)
		return false;
	if (hdr->op != VIRTIO_VSOCK_OP_RW && hdr->len)
		return false;
	if (hdr->op == VIRTIO_VSOCK_OP_SHUTDOWN)
		return !(hdr->flags & ~VSOCK_SHUTDOWN_BOTH);

	return !hdr->flags;
}

void *tee_vsock_rx_prepare(struct tee_vsock_endpoint *ep,
			   const struct virtio_vsock_hdr *hdr,
			   uint64_t available)
{
	struct vsock_rx *rx = &ep->rx;
	struct tee_vsock *sock = find_socket(ep, hdr);
	struct vsock_packet *pkt = NULL;

	rx->sock = sock;
	rx->valid = valid_header(hdr, available);
	if (!rx->valid || !sock || hdr->op != VIRTIO_VSOCK_OP_RW)
		return NULL;
	if ((sock->peer_shutdown & VIRTIO_VSOCK_SHUTDOWN_SEND) ||
	    hdr->len > TEE_VSOCK_BUFFER_SIZE - sock->rx.bytes) {
		rx->valid = false;
		return NULL;
	}
	if (!hdr->len || (sock->shutdown & VIRTIO_VSOCK_SHUTDOWN_RCV))
		return NULL;

	/* Append small stream writes directly to the last receive buffer. */
	pkt = sock->rx.tail;
	if (!pkt || hdr->len > TEE_VSOCK_MAX_PAYLOAD - pkt->hdr.len)
		pkt = rx->spare;
	rx->packet = pkt;

	return pkt->data + pkt->hdr.len;
}

/* Disposition of the reply reserved by tee_vsock_rx_acquire(). */
enum rx_action {
	RX_NO_REPLY,
	RX_REPLY_QUEUED,
	RX_RESET,
};

static enum rx_action recv_listen(struct tee_vsock *listener,
				  const struct virtio_vsock_hdr *hdr)
{
	struct tee_vsock_endpoint *ep = listener->ep;
	struct tee_vsock *sock = NULL;

	if (hdr->fwd_cnt || listener->pending >= listener->backlog)
		return RX_RESET;

	sock = alloc_socket(ep, false);
	if (!sock)
		return RX_RESET;

	sock->state = TEE_VSOCK_ESTABLISHED;
	sock->local_port = hdr->dst_port;
	sock->peer_port = hdr->src_port;
	sock->tx.peer_buf_alloc = hdr->buf_alloc;
	sock->parent = listener;
	STAILQ_INSERT_TAIL(&listener->accept_queue, sock, accept_link);
	listener->pending++;
	enqueue(ep->rx.reply, sock, VIRTIO_VSOCK_OP_RESPONSE, 0);

	return RX_REPLY_QUEUED;
}

static enum rx_action recv_connecting(struct tee_vsock *sock,
				      const struct virtio_vsock_hdr *hdr)
{
	if (hdr->op != VIRTIO_VSOCK_OP_RESPONSE)
		return RX_RESET;

	sock->state = TEE_VSOCK_ESTABLISHED;

	return RX_NO_REPLY;
}

static enum rx_action recv_control(struct tee_vsock *sock,
				   const struct virtio_vsock_hdr *hdr)
{
	struct vsock_packet *reply = sock->ep->rx.reply;

	switch (hdr->op) {
	case VIRTIO_VSOCK_OP_CREDIT_REQUEST:
		if (sock->rx.credit_queued)
			return RX_NO_REPLY;
		enqueue(reply, sock, VIRTIO_VSOCK_OP_CREDIT_UPDATE, 0);
		return RX_REPLY_QUEUED;
	case VIRTIO_VSOCK_OP_CREDIT_UPDATE:
		return RX_NO_REPLY;
	case VIRTIO_VSOCK_OP_SHUTDOWN:
		sock->peer_shutdown |= hdr->flags;
		if (sock->peer_shutdown & VIRTIO_VSOCK_SHUTDOWN_RCV)
			purge_packets(sock, true);
		if (finish_peer_close(sock, reply))
			return RX_REPLY_QUEUED;
		return RX_NO_REPLY;
	default:
		return RX_RESET;
	}
}

static enum rx_action recv_closing(struct tee_vsock *sock,
				   const struct virtio_vsock_hdr *hdr)
{
	if (hdr->op != VIRTIO_VSOCK_OP_RW)
		return recv_control(sock, hdr);

	/* Return credit for data in flight when the receive side closed. */
	return_credit(sock, hdr->len);

	return RX_NO_REPLY;
}

static enum rx_action recv_established(struct tee_vsock *sock,
				       const struct virtio_vsock_hdr *hdr)
{
	struct vsock_rx *rx = &sock->ep->rx;
	struct vsock_packet *pkt = rx->packet;

	if (sock->shutdown & VIRTIO_VSOCK_SHUTDOWN_RCV)
		return recv_closing(sock, hdr);
	if (hdr->op != VIRTIO_VSOCK_OP_RW)
		return recv_control(sock, hdr);
	if (!hdr->len)
		return RX_NO_REPLY;

	if (pkt == rx->spare) {
		rx->spare = NULL;
		STAILQ_INSERT_TAIL(&sock->rx.queue, pkt, link);
		sock->rx.tail = pkt;
	}
	pkt->hdr.len += hdr->len;
	sock->rx.bytes += hdr->len;

	return RX_NO_REPLY;
}

static enum rx_action process_packet(struct vsock_rx *rx,
				     const struct virtio_vsock_hdr *hdr)
{
	struct tee_vsock *sock = rx->sock;

	if (!rx->valid || !sock)
		return RX_RESET;
	if (sock->state == TEE_VSOCK_LISTEN)
		return recv_listen(sock, hdr);

	if (!update_peer_credit(sock, hdr))
		return RX_RESET;
	if (hdr->op == VIRTIO_VSOCK_OP_RST) {
		close_flow(sock, true);
		return RX_NO_REPLY;
	}

	switch (sock->state) {
	case TEE_VSOCK_CONNECTING:
		return recv_connecting(sock, hdr);
	case TEE_VSOCK_ESTABLISHED:
		return recv_established(sock, hdr);
	case TEE_VSOCK_CLOSING:
		return recv_closing(sock, hdr);
	default:
		return RX_RESET;
	}
}

void tee_vsock_rx_release(struct tee_vsock_endpoint *ep,
			  const struct virtio_vsock_hdr *hdr)
{
	struct vsock_rx *rx = &ep->rx;
	enum rx_action action = RX_NO_REPLY;

	/* Only accept packets from the configured peer. */
	if (hdr && hdr->src_cid == ep->peer_cid &&
	    hdr->dst_cid == ep->local_cid &&
	    hdr->src_port != TEE_VSOCK_PORT_ANY &&
	    hdr->dst_port != TEE_VSOCK_PORT_ANY)
		action = process_packet(rx, hdr);

	if (action == RX_RESET)
		reset_reply(ep, rx->reply, hdr, rx->sock);
	else if (action == RX_NO_REPLY)
		free_packet(ep, rx->reply);

	rx->sock = NULL;
	rx->packet = NULL;
	rx->reply = NULL;
	unlock_endpoint(ep);
}

TEE_Result tee_vsock_receive(struct tee_vsock_endpoint *ep,
			     const struct virtio_vsock_hdr *hdr,
			     const void *payload, size_t size)
{
	void *dst = NULL;
	TEE_Result res = TEE_SUCCESS;

	res = tee_vsock_rx_acquire(ep);
	if (res)
		return res;

	dst = tee_vsock_rx_prepare(ep, hdr, payload ? size : 0);
	if (dst)
		memcpy(dst, payload, hdr->len);

	tee_vsock_rx_release(ep, hdr);

	return TEE_SUCCESS;
}

/* Process timeouts and pending replies under the endpoint mutex. */
static void process_pending(struct tee_vsock_endpoint *ep)
{
	size_t n = 0;

	for (n = 0; n < VSOCK_SOCKET_COUNT; n++) {
		struct tee_vsock *sock = &ep->sockets[n];
		struct vsock_packet *pkt = NULL;

		if (!sock->ep)
			continue;

		switch (sock->state) {
		case TEE_VSOCK_CONNECTING:
		case TEE_VSOCK_CLOSING:
			if (!timeout_elapsed(sock->deadline))
				break;
			pkt = alloc_packet(ep, 0);
			if (!pkt)
				break;
			enqueue(pkt, sock, VIRTIO_VSOCK_OP_RST, 0);
			close_flow(sock, true);
			break;
		case TEE_VSOCK_ESTABLISHED:
			if (sock->peer_shutdown == VSOCK_SHUTDOWN_BOTH &&
			    !sock->rx.bytes) {
				pkt = alloc_packet(ep, 0);
				if (pkt)
					finish_peer_close(sock, pkt);
			} else {
				send_pending_credit(sock);
			}
			break;
		default:
			break;
		}
	}
}

TEE_Result tee_vsock_tx_acquire(struct tee_vsock_endpoint *ep,
				struct virtio_vsock_hdr *hdr,
				const void **payload)
{
	struct vsock_packet *pkt = NULL;

	if (!lock_endpoint(ep, true))
		return TEE_ERROR_BUSY;

	process_pending(ep);
	pkt = STAILQ_FIRST(&ep->packets);
	if (!pkt) {
		unlock_endpoint(ep);
		return TEE_ERROR_ITEM_NOT_FOUND;
	}

	*hdr = pkt->hdr;
	if (pkt->sock)
		hdr->fwd_cnt = pkt->sock->rx.fwd_cnt;
	hdr->len -= pkt->offset;
	*payload = pkt->data + pkt->offset;

	return TEE_SUCCESS;
}

void tee_vsock_tx_release(struct tee_vsock_endpoint *ep, size_t size,
			  bool sent)
{
	struct vsock_packet *pkt = STAILQ_FIRST(&ep->packets);

	assert(pkt && size <= pkt->hdr.len - pkt->offset);
	if (sent) {
		pkt->offset += size;
		if (pkt->sock) {
			pkt->sock->tx.sent_cnt += size;
			pkt->sock->rx.credit_pending = false;
		}
		if (pkt->offset == pkt->hdr.len) {
			STAILQ_REMOVE_HEAD(&ep->packets, link);
			free_packet(ep, pkt);
		}
	}
	unlock_endpoint(ep);
}
