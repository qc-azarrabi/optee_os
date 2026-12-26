// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_vsock.h>
#include <kernel/delay.h>
#include <kernel/mutex.h>
#include <kernel/tee_time.h>
#include <malloc.h>
#include <pta_invoke_tests.h>
#include <string.h>
#include <tee/tee_vsock.h>
#include <trace.h>
#include <util.h>

#include "misc.h"

#define TEST_PORT	1234
/* Cross two credit windows and end with a partial packet. */
#define TEST_SIZE	(2 * TEE_VSOCK_BUFFER_SIZE + 37)
#define TIMEOUT_US	10000000
#define CLOSE_TIMEOUT_US	1000000

static struct mutex test_lock = MUTEX_INITIALIZER;
/* Each partition runs one side of the test at a time. */
static struct tee_vsock_endpoint *server_ep;
static struct tee_vsock *listener;
static struct tee_vsock *stream;

/* A busy close leaves the socket with the caller. */
static TEE_Result close_socket(struct tee_vsock **sock)
{
	uint64_t deadline = timeout_init_us(CLOSE_TIMEOUT_US);
	TEE_Result res = TEE_SUCCESS;

	if (!*sock)
		return TEE_SUCCESS;
	do {
		res = tee_vsock_close(*sock);
		if (res != TEE_ERROR_BUSY)
			break;
		tee_time_wait(1);
	} while (!timeout_elapsed(deadline));

	if (!res)
		*sock = NULL;

	return res;
}

static TEE_Result test_stream(struct tee_vsock_endpoint *ep,
			      struct tee_vsock *sock, const uint8_t *data)
{
	uint64_t deadline = timeout_init_us(TIMEOUT_US);
	uint32_t generation = 0;
	uint8_t buf[317] = { };
	size_t sent = 0;
	size_t received = 0;
	bool shutdown = false;
	TEE_Result res = TEE_SUCCESS;

	for (;;) {
		size_t written = 0;
		size_t len = 0;
		int elapsed = timeout_elapsed_us(deadline);

		if (elapsed >= 0)
			return TEE_ERROR_TIMEOUT;

		if (sent < TEST_SIZE) {
			res = tee_vsock_send(sock, data + sent,
					     TEST_SIZE - sent, &written);
			if (res && res != TEE_ERROR_BUSY)
				return res;
			sent += written;
		} else if (!shutdown) {
			res = tee_vsock_shutdown(sock,
						 VIRTIO_VSOCK_SHUTDOWN_SEND);
			if (res && res != TEE_ERROR_BUSY)
				return res;
			shutdown = !res;
		}

		res = tee_vsock_recv(sock, buf, sizeof(buf), &len);
		if (res && res != TEE_ERROR_BUSY)
			return res;
		if (!res && !len) {
			if (!shutdown || received != TEST_SIZE)
				return TEE_ERROR_BAD_STATE;
			return TEE_SUCCESS;
		}
		if (len > TEST_SIZE - received ||
		    memcmp(buf, data + received, len))
			return TEE_ERROR_CORRUPT_OBJECT;
		received += len;
		if (written || len)
			continue;

		/* Only the regular endpoint workers may drive the queues. */
		res = tee_vsock_endpoint_wait(ep, &generation,
					      ROUNDUP_DIV(-elapsed, 1000));
		if (res) {
			EMSG("vsock stalled after %zu sent, %zu received",
			     sent, received);
			return res;
		}
	}
}

TEE_Result core_vsock_client(void)
{
	struct tee_vsock_endpoint *ep = NULL;
	uint64_t deadline = 0;
	uint8_t *data = NULL;
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;
	TEE_Result close_res = TEE_SUCCESS;

	if (!mutex_trylock(&test_lock))
		return TEE_ERROR_BUSY;

	if (server_ep) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	res = close_socket(&stream);
	if (res)
		goto out;

	ep = virtio_vsock_acquire_endpoint(CFG_VIRTIO_VSOCK_CID);
	if (!ep) {
		res = TEE_ERROR_ITEM_NOT_FOUND;
		goto out;
	}
	data = malloc(TEST_SIZE);
	if (!data) {
		res = TEE_ERROR_OUT_OF_MEMORY;
		goto out;
	}
	for (n = 0; n < TEST_SIZE; n++)
		data[n] = n ^ (n >> 8);

	deadline = timeout_init_us(TIMEOUT_US);
	do {
		res = tee_vsock_connect(ep, TEE_VSOCK_PORT_ANY,
					TEST_PORT, &stream);
		if (res != TEE_ERROR_BUSY)
			break;
		tee_time_wait(1);
	} while (!timeout_elapsed(deadline));
	if (res)
		goto out;

	res = test_stream(ep, stream, data);
	close_res = close_socket(&stream);
	if (!res)
		res = close_res;
out:
	if (res)
		EMSG("vsock echo failed: %#"PRIx32, res);
	free(data);
	if (ep)
		tee_vsock_endpoint_put(ep);
	mutex_unlock(&test_lock);

	return res;
}

/* Return only after the client can connect, even if ECHO has not started. */
static TEE_Result listen_server(void **ctx)
{
	uint64_t deadline = timeout_init_us(TIMEOUT_US);
	TEE_Result res = TEE_SUCCESS;

	if (server_ep)
		return TEE_ERROR_BUSY;
	res = close_socket(&stream);
	if (!res)
		res = close_socket(&listener);
	if (res)
		return res;

	server_ep = virtio_vsock_be_acquire_endpoint(CFG_VIRTIO_VSOCK_CID);
	if (!server_ep)
		return TEE_ERROR_ITEM_NOT_FOUND;

	/* The previous connection may still be waiting for its final reset. */
	do {
		res = tee_vsock_listen(server_ep, TEST_PORT, 1, &listener);
		if (res != TEE_ERROR_BUSY && res != TEE_ERROR_ACCESS_CONFLICT)
			break;
		tee_time_wait(1);
	} while (!timeout_elapsed(deadline));
	if (res) {
		tee_vsock_endpoint_put(server_ep);
		server_ep = NULL;
		return res;
	}

	*ctx = server_ep;
	return TEE_SUCCESS;
}

static TEE_Result echo_stream(void)
{
	uint64_t deadline = timeout_init_us(TIMEOUT_US);
	uint32_t generation = 0;
	uint8_t buf[256] = { };
	size_t offset = 0;
	size_t len = 0;
	TEE_Result res = TEE_SUCCESS;

	for (;;) {
		int elapsed = timeout_elapsed_us(deadline);
		size_t written = 0;

		if (elapsed >= 0)
			return TEE_ERROR_TIMEOUT;

		if (!stream) {
			res = tee_vsock_accept(listener, &stream);
		} else if (!len) {
			offset = 0;
			res = tee_vsock_recv(stream, buf, sizeof(buf), &len);
			if (!res && !len)
				return TEE_SUCCESS;
		} else {
			res = tee_vsock_send(stream, buf + offset, len,
					     &written);
			offset += written;
			len -= written;
		}
		if (res == TEE_ERROR_BUSY) {
			uint32_t timeout_ms = ROUNDUP_DIV(-elapsed, 1000);

			res = tee_vsock_endpoint_wait(server_ep, &generation,
						      timeout_ms);
		}
		if (res)
			return res;
	}
}

TEE_Result core_vsock_server(void **ctx, uint32_t action)
{
	TEE_Result res = TEE_SUCCESS;
	TEE_Result close_res = TEE_SUCCESS;

	if (!mutex_trylock(&test_lock))
		return TEE_ERROR_BUSY;

	switch (action) {
	case PTA_INVOKE_TESTS_VSOCK_LISTEN:
		res = listen_server(ctx);
		break;
	case PTA_INVOKE_TESTS_VSOCK_ECHO:
		if (!*ctx || *ctx != server_ep || stream) {
			res = TEE_ERROR_BAD_STATE;
			break;
		}
		res = echo_stream();
		close_res = close_socket(&stream);
		if (!res)
			res = close_res;
		break;
	default:
		res = TEE_ERROR_BAD_PARAMETERS;
		break;
	}
	mutex_unlock(&test_lock);
	return res;
}

void core_vsock_server_close(void *ctx)
{
	mutex_lock(&test_lock);
	if (ctx == server_ep) {
		close_socket(&stream);
		close_socket(&listener);
		tee_vsock_endpoint_put(server_ep);
		server_ep = NULL;
	}
	mutex_unlock(&test_lock);
}
