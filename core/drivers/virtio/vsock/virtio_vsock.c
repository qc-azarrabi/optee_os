// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <drivers/virtio.h>
#include <drivers/virtio_vsock.h>
#include <initcall.h>
#include <io.h>
#include <kernel/mutex.h>
#include <kernel/spinlock.h>
#include <kernel/thread.h>
#include <malloc.h>
#include <string.h>
#include <sys/queue.h>
#include <tee/tee_vsock.h>
#include <trace.h>

#include "virtio_vsock_private.h"

#define VSOCK_RX_BUFFERS	4
#define VSOCK_TX_BUFFERS	8
#define VSOCK_EVENT_BUFFERS	2
#define VSOCK_PACKET_SIZE	(VIRTIO_VSOCK_HDR_SIZE + TEE_VSOCK_MAX_PAYLOAD)

struct vsock_buffer {
	struct virtio_mem_region region;
	bool posted;
};

struct virtio_vsock {
	LIST_ENTRY(virtio_vsock) link;
	TAILQ_ENTRY(virtio_vsock) pending_link;
	bool queued;
	struct virtio_device *vdev;
	struct condvar idle;
	bool processing;
	bool rerun;
	struct tee_vsock_endpoint *ep;
	struct virtqueue *vqs[VIRTIO_VSOCK_VQ_COUNT];
	uint64_t guest_cid;
	bool queues_ready;

	/* A completed RX buffer can wait for private reply capacity. */
	struct vsock_buffer *input;
	struct virtio_vsock_hdr input_hdr;
	bool reset_pending;
	struct vsock_buffer rx[VSOCK_RX_BUFFERS];
	struct vsock_buffer events[VSOCK_EVENT_BUFFERS];
	struct vsock_buffer tx[VSOCK_TX_BUFFERS];
};

/* Protect device lookup and serialize queue processing with removal. */
static struct mutex devices_lock = MUTEX_INITIALIZER;
static LIST_HEAD(, virtio_vsock) devices = LIST_HEAD_INITIALIZER(devices);

/* Changing membership in devices takes devices_lock then pending_lock. */
static unsigned int pending_lock __nex_bss;
static TAILQ_HEAD(, virtio_vsock) pending_devices __nex_data =
	TAILQ_HEAD_INITIALIZER(pending_devices);

static void run_frontend(struct tee_vsock_endpoint *ep, enum vsock_work mode);

struct tee_vsock_endpoint *virtio_vsock_acquire_endpoint(uint64_t cid)
{
	struct virtio_vsock *vsock = NULL;
	struct tee_vsock_endpoint *ep = NULL;

	mutex_lock(&devices_lock);
	LIST_FOREACH(vsock, &devices, link) {
		if (vsock->guest_cid != cid)
			continue;

		/* Different backends may assign the same guest CID. */
		if (ep) {
			ep = NULL;
			break;
		}
		ep = vsock->ep;
	}
	if (ep)
		tee_vsock_endpoint_get(ep);
	mutex_unlock(&devices_lock);

	return ep;
}

/* Caller holds devices_lock. */
static struct virtio_vsock *find_device(struct virtio_device *vdev)
{
	struct virtio_vsock *vsock = NULL;

	LIST_FOREACH(vsock, &devices, link)
		if (vsock->vdev == vdev)
			return vsock;

	return NULL;
}

/* Caller holds devices_lock or pending_lock. */
static struct virtio_vsock *find_endpoint(struct tee_vsock_endpoint *ep)
{
	struct virtio_vsock *vsock = NULL;

	LIST_FOREACH(vsock, &devices, link)
		if (vsock->ep == ep)
			return vsock;

	return NULL;
}

/* Caller holds devices_lock. */
static void unpublish_device(struct virtio_vsock *vsock)
{
	uint32_t exceptions = 0;

	if (find_device(vsock->vdev) != vsock)
		return;

	exceptions = cpu_spin_lock_xsave(&pending_lock);
	LIST_REMOVE(vsock, link);
	if (vsock->queued) {
		TAILQ_REMOVE(&pending_devices, vsock, pending_link);
		vsock->queued = false;
	}
	cpu_spin_unlock_xrestore(&pending_lock, exceptions);
}

/* Frontend scheduling. */

static void frontend_schedule(struct tee_vsock_endpoint *ep)
{
	struct virtio_vsock *vsock = NULL;
	uint32_t exceptions = 0;
	bool signal = false;

	if (!bottom_half_enabled())
		return;

	exceptions = cpu_spin_lock_xsave(&pending_lock);
	vsock = find_endpoint(ep);
	if (vsock && !vsock->queued) {
		signal = TAILQ_EMPTY(&pending_devices);
		TAILQ_INSERT_TAIL(&pending_devices, vsock, pending_link);
		vsock->queued = true;
	}
	cpu_spin_unlock_xrestore(&pending_lock, exceptions);
	if (signal)
		request_bottom_half();
}

static void frontend_started(struct notif_driver *nd __unused,
			     enum notif_event ev, uint16_t guest_id)
{
	uint32_t exceptions = 0;

	if (ev != NOTIF_EVENT_STARTED || guest_id)
		return;
	exceptions = cpu_spin_lock_xsave(&pending_lock);
	if (!TAILQ_EMPTY(&pending_devices))
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
	cpu_spin_unlock_xrestore(&pending_lock, exceptions);
}
DECLARE_KEEP_PAGER(frontend_started);

static void frontend_bottom_half(struct notif_driver *nd __unused,
				 enum notif_event ev)
{
	struct virtio_vsock *vsock = NULL;
	struct tee_vsock_endpoint *ep = NULL;
	uint32_t exceptions = 0;
	bool more = false;

	if (!can_run_bottom_half(ev))
		return;

	exceptions = cpu_spin_lock_xsave(&pending_lock);
	vsock = TAILQ_FIRST(&pending_devices);
	if (vsock) {
		TAILQ_REMOVE(&pending_devices, vsock, pending_link);
		vsock->queued = false;
		ep = tee_vsock_endpoint_get(vsock->ep);
		more = !TAILQ_EMPTY(&pending_devices);
	}
	cpu_spin_unlock_xrestore(&pending_lock, exceptions);
	if (!ep)
		return;
	if (more)
		request_bottom_half();

	run_frontend(ep, VSOCK_ALL_QUEUES);
	tee_vsock_endpoint_put(ep);
}

static struct notif_driver frontend_notif __nex_data = {
	.atomic_cb = frontend_started,
	.yielding_cb = frontend_bottom_half,
};

static void frontend_transmit(struct tee_vsock_endpoint *ep)
{
	run_frontend(ep, VSOCK_TX_ONLY);
}

static const struct tee_vsock_endpoint_ops endpoint_ops = {
	.transmit = frontend_transmit,
	.schedule = frontend_schedule,
};

/* Device configuration and setup. */

static TEE_Result read_cid(struct virtio_device *vdev, uint64_t *cid)
{
	uint8_t config[sizeof(uint64_t)] = { };
	TEE_Result res = virtio_config_read(vdev, 0, config, sizeof(config));

	if (res)
		return res;
	*cid = get_unaligned_le64(config);
	if (*cid <= TEE_VSOCK_CID_HOST || *cid >= UINT32_MAX)
		return TEE_ERROR_BAD_FORMAT;
	return TEE_SUCCESS;
}

static TEE_Result negotiate_features(struct virtio_device *vdev __unused,
				     struct virtio_features *feat)
{
	/* Older peers imply STREAM; do not disable that fallback on its own. */
	if (!virtio_feature_test(feat, VIRTIO_VSOCK_F_STREAM))
		virtio_feature_clear(feat, VIRTIO_VSOCK_F_NO_IMPLIED_STREAM);
	return TEE_SUCCESS;
}

static TEE_Result fill_queue(struct virtio_vsock *vsock, uint16_t qid,
			     bool *added)
{
	struct vsock_buffer *buffers = vsock->rx;
	size_t count = ARRAY_SIZE(vsock->rx);
	uint32_t size = VSOCK_PACKET_SIZE;
	size_t n = 0;

	if (qid == VIRTIO_VSOCK_VQ_EVENT) {
		buffers = vsock->events;
		count = ARRAY_SIZE(vsock->events);
		size = sizeof(uint32_t);
	}

	for (n = 0; n < count; n++) {
		struct vsock_buffer *buffer = &buffers[n];
		struct virtio_sg sg = { &buffer->region, size };
		TEE_Result res = TEE_SUCCESS;

		if (buffer->posted || buffer == vsock->input)
			continue;
		/* Reuse the same allocation each time the buffer is posted. */
		if (!buffer->region.va) {
			res = virtio_alloc_buffer(vsock->vdev, size,
						  &buffer->region);
			if (res)
				return res;
		}
		res = virtqueue_add_sgs(vsock->vqs[qid], &sg, 0, 1, buffer);
		if (res == TEE_ERROR_BUSY)
			return TEE_SUCCESS;
		if (res)
			return res;
		buffer->posted = true;
		added[qid] = true;
	}

	return TEE_SUCCESS;
}

static TEE_Result refill_queues(struct virtio_vsock *vsock, bool *added)
{
	TEE_Result res = fill_queue(vsock, VIRTIO_VSOCK_VQ_EVENT, added);

	if (res)
		return res;

	return fill_queue(vsock, VIRTIO_VSOCK_VQ_RX, added);
}

/* Kick each queue at most once per batch. */
static TEE_Result kick_queues(struct virtio_vsock *vsock, const bool *added)
{
	uint16_t qid = 0;
	TEE_Result res = TEE_SUCCESS;

	for (qid = 0; qid < ARRAY_SIZE(vsock->vqs); qid++) {
		if (!added[qid])
			continue;
		res = virtqueue_kick(vsock->vqs[qid]);
		if (res)
			return res;
	}

	return TEE_SUCCESS;
}

static void schedule_device(struct virtio_device *vdev)
{
	struct virtio_vsock *vsock = virtio_get_drvdata(vdev);

	frontend_schedule(vsock->ep);
}

static void queue_used(struct virtqueue *vq)
{
	struct virtio_device *vdev = virtqueue_get_device(vq);
	struct virtio_vsock *vsock = virtio_get_drvdata(vdev);

	/* Assisted polling already runs on a yielding thread. */
	if (thread_is_in_normal_mode() &&
	    thread_get_id_may_fail() != THREAD_ID_INVALID)
		run_frontend(vsock->ep, VSOCK_ALL_QUEUES);
	else
		frontend_schedule(vsock->ep);
}

static TEE_Result probe(struct virtio_device *vdev)
{
	static const struct virtqueue_info info[] = {
		{ .name = "vsock-rx", .callback = queue_used },
		{ .name = "vsock-tx", .callback = queue_used },
		{ .name = "vsock-event", .callback = queue_used },
	};
	struct virtio_vsock *vsock = NULL;
	uint64_t cid = 0;
	uint32_t exceptions = 0;
	bool added[VIRTIO_VSOCK_VQ_COUNT] = { };
	TEE_Result res = read_cid(vdev, &cid);

	if (res)
		return res;

	vsock = calloc(1, sizeof(*vsock));
	if (!vsock)
		return TEE_ERROR_OUT_OF_MEMORY;
	res = tee_vsock_endpoint_create(cid, TEE_VSOCK_CID_HOST, &endpoint_ops,
					&vsock->ep);
	if (res) {
		free(vsock);
		return res;
	}

	vsock->vdev = vdev;
	vsock->guest_cid = cid;
	condvar_init(&vsock->idle);
	virtio_set_drvdata(vdev, vsock);

	res = virtio_setup_queues(vdev, ARRAY_SIZE(info), info, vsock->vqs);
	if (res)
		return res;
	vsock->queues_ready = true;

	res = refill_queues(vsock, added);
	if (res)
		return res;

	res = virtio_device_ready(vdev);
	if (res)
		return res;

	res = kick_queues(vsock, added);
	if (res)
		return res;

	mutex_lock(&devices_lock);
	exceptions = cpu_spin_lock_xsave(&pending_lock);
	LIST_INSERT_HEAD(&devices, vsock, link);
	cpu_spin_unlock_xrestore(&pending_lock, exceptions);
	mutex_unlock(&devices_lock);
	frontend_schedule(vsock->ep);

	return TEE_SUCCESS;
}

static void free_buffers(struct virtio_device *vdev,
			 struct vsock_buffer *buffers, size_t count)
{
	size_t n = 0;

	for (n = 0; n < count; n++)
		if (buffers[n].region.va)
			virtio_free_buffer(vdev, &buffers[n].region);
}

static void cancel_buffers(struct virtio_vsock *vsock)
{
	uint16_t qid = 0;

	for (qid = 0; qid < ARRAY_SIZE(vsock->vqs); qid++) {
		struct virtqueue *vq = vsock->vqs[qid];
		void *token = NULL;
		TEE_Result res = TEE_SUCCESS;

		while (!(res = virtqueue_cancel(vq, &token))) {
			struct vsock_buffer *buffer = token;

			if (qid == VIRTIO_VSOCK_VQ_TX)
				virtio_free_buffer(vsock->vdev,
						   &buffer->region);
		}
		assert(res == TEE_ERROR_ITEM_NOT_FOUND);
	}

	free_buffers(vsock->vdev, vsock->rx, ARRAY_SIZE(vsock->rx));
	free_buffers(vsock->vdev, vsock->events, ARRAY_SIZE(vsock->events));
}

static void remove_device(struct virtio_device *vdev)
{
	struct virtio_vsock *vsock = virtio_get_drvdata(vdev);

	/* Probe may have failed before allocating an endpoint. */
	if (!vsock) {
		virtio_stop_device(vdev);
		return;
	}

	mutex_lock(&devices_lock);
	unpublish_device(vsock);
	while (vsock->processing)
		condvar_wait(&vsock->idle, &devices_lock);
	mutex_unlock(&devices_lock);

	tee_vsock_endpoint_disconnect(vsock->ep);
	virtio_stop_device(vdev);
	if (vsock->queues_ready)
		cancel_buffers(vsock);
	virtio_release_queues(vdev);

	tee_vsock_endpoint_put(vsock->ep);
	condvar_destroy(&vsock->idle);
	free(vsock);
}

static const struct virtio_driver_ops ops = {
	.probe = probe,
	.remove = remove_device,
	.negotiate_features = negotiate_features,
	.config_changed = schedule_device,
};

static const struct virtio_id ids[] = {
	{ VIRTIO_ID_VSOCK, VIRTIO_VENDOR_ANY },
};

static struct virtio_driver driver = {
	.name = "virtio-vsock",
	.ids = ids,
	.num_ids = ARRAY_SIZE(ids),
	.optional_features.words[0] = BIT32(VIRTIO_VSOCK_F_STREAM) |
				     BIT32(VIRTIO_VSOCK_F_NO_IMPLIED_STREAM),
	.ops = &ops,
};

static TEE_Result register_vsock(void)
{
	TEE_Result res = virtio_register_driver(&driver);

	if (!res && bottom_half_enabled())
		notif_register_driver(&frontend_notif);
	return res;
}
driver_init(register_vsock);

/* Queue processing. */

/* An empty queue returns success with no buffer. */
static TEE_Result get_used_buffer(struct virtqueue *vq,
				  struct vsock_buffer **buffer,
				  uint32_t *written, bool *progress)
{
	void *token = NULL;
	TEE_Result res = TEE_SUCCESS;

	res = virtqueue_get_used(vq, &token, written);
	if (res == TEE_ERROR_ITEM_NOT_FOUND) {
		*buffer = NULL;
		return TEE_SUCCESS;
	}
	if (res)
		return res;

	*buffer = token;
	(*buffer)->posted = false;
	*progress = true;

	return TEE_SUCCESS;
}

static TEE_Result reap_tx(struct virtio_vsock *vsock, bool *progress)
{
	struct vsock_buffer *buffer = NULL;
	uint32_t written = 0;
	TEE_Result res = TEE_SUCCESS;

	res = get_used_buffer(vsock->vqs[VIRTIO_VSOCK_VQ_TX], &buffer,
			      &written, progress);
	if (!res && buffer)
		virtio_free_buffer(vsock->vdev, &buffer->region);

	return res;
}

static TEE_Result send_packet(struct virtio_vsock *vsock, bool *added,
			      bool *progress)
{
	struct virtio_vsock_hdr hdr = { };
	struct vsock_buffer *buffer = NULL;
	const void *payload = NULL;
	struct virtio_sg sg = { };
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	res = tee_vsock_tx_acquire(vsock->ep, &hdr, &payload);
	if (res == TEE_ERROR_ITEM_NOT_FOUND)
		return TEE_SUCCESS;
	if (res)
		return res;

	for (n = 0; n < ARRAY_SIZE(vsock->tx); n++)
		if (!vsock->tx[n].posted)
			break;
	if (n == ARRAY_SIZE(vsock->tx)) {
		res = TEE_ERROR_BUSY;
		goto out;
	}
	buffer = &vsock->tx[n];
	sg.region = &buffer->region;
	sg.size = VIRTIO_VSOCK_HDR_SIZE + hdr.len;
	res = virtio_alloc_buffer(vsock->vdev, sg.size, &buffer->region);
	if (res)
		goto out;
	virtio_vsock_encode_header(buffer->region.va, &hdr);
	if (hdr.len)
		memcpy((uint8_t *)buffer->region.va + VIRTIO_VSOCK_HDR_SIZE,
		       payload, hdr.len);
	res = virtqueue_add_sgs(vsock->vqs[VIRTIO_VSOCK_VQ_TX], &sg, 1, 0,
				buffer);
	if (res) {
		virtio_free_buffer(vsock->vdev, &buffer->region);
		goto out;
	}
	buffer->posted = true;
	added[VIRTIO_VSOCK_VQ_TX] = true;
	*progress = true;
out:
	/* Published TX memory remains owned until completion or reset. */
	tee_vsock_tx_release(vsock->ep, hdr.len, !res);
	return res;
}

static TEE_Result receive_packet(struct virtio_vsock *vsock, bool *progress)
{
	struct virtio_vsock_hdr *hdr = &vsock->input_hdr;
	const uint8_t *data = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!vsock->input) {
		struct vsock_buffer *buffer = NULL;
		uint32_t written = 0;

		res = get_used_buffer(vsock->vqs[VIRTIO_VSOCK_VQ_RX], &buffer,
				      &written, progress);
		if (res || !buffer)
			return res;

		/* A short completion cannot contain a socket packet header. */
		if (written < VIRTIO_VSOCK_HDR_SIZE)
			return TEE_SUCCESS;
		/* Keep a private header while delivery waits for space. */
		virtio_vsock_decode_header(buffer->region.va, hdr);
		if (hdr->len > written - VIRTIO_VSOCK_HDR_SIZE)
			return TEE_SUCCESS;
		vsock->input = buffer;
	}
	data = vsock->input->region.va;
	res = tee_vsock_receive(vsock->ep, hdr, data + VIRTIO_VSOCK_HDR_SIZE,
				hdr->len);
	if (res == TEE_ERROR_BUSY || res == TEE_ERROR_OUT_OF_MEMORY)
		return TEE_SUCCESS;
	if (res)
		return res;
	vsock->input = NULL;
	*progress = true;
	return TEE_SUCCESS;
}

static TEE_Result receive_event(struct virtio_vsock *vsock, bool *progress)
{
	struct virtqueue *vq = vsock->vqs[VIRTIO_VSOCK_VQ_EVENT];
	struct vsock_buffer *buffer = NULL;
	uint32_t written = 0;
	uint64_t cid = 0;
	TEE_Result res = TEE_SUCCESS;

	if (!vsock->reset_pending) {
		res = get_used_buffer(vq, &buffer, &written, progress);
		if (res || !buffer)
			return res;
		if (written != sizeof(uint32_t) ||
		    get_unaligned_le32(buffer->region.va) !=
		    VIRTIO_VSOCK_EVENT_TRANSPORT_RESET)
			return TEE_SUCCESS;

		/* Retry the reset if the endpoint is busy. */
		vsock->reset_pending = true;
	}

	res = read_cid(vsock->vdev, &cid);
	if (res)
		return res;

	mutex_lock(&devices_lock);
	res = tee_vsock_endpoint_reset(vsock->ep, cid, TEE_VSOCK_CID_HOST);
	if (!res)
		vsock->guest_cid = cid;
	mutex_unlock(&devices_lock);
	if (res)
		return res;

	vsock->input = NULL;
	vsock->reset_pending = false;
	*progress = true;

	return TEE_SUCCESS;
}

static TEE_Result process_queues(struct virtio_vsock *vsock, size_t budget,
				 bool *added, enum vsock_work mode)
{
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	budget = MIN(budget, (size_t)64);
	for (n = 0; n < budget; n++) {
		bool progress = false;

		if (mode == VSOCK_ALL_QUEUES) {
			res = receive_event(vsock, &progress);
			if (res)
				return res;
			res = reap_tx(vsock, &progress);
			if (res)
				return res;
		}

		res = send_packet(vsock, added, &progress);
		if (res && (mode == VSOCK_TX_ONLY || res != TEE_ERROR_BUSY))
			return res;

		if (mode == VSOCK_ALL_QUEUES) {
			/* Keep receiving even when the TX queue is full. */
			res = receive_packet(vsock, &progress);
			if (res)
				return res;
			res = refill_queues(vsock, added);
			if (res)
				return res;
		}
		if (!progress)
			return TEE_SUCCESS;
	}
	frontend_schedule(vsock->ep);

	return TEE_SUCCESS;
}

/* Recheck the rings for completions published while notifications were off. */
static TEE_Result set_notifications(struct virtio_vsock *vsock, bool enable)
{
	uint16_t qid = 0;

	for (qid = 0; qid < ARRAY_SIZE(vsock->vqs); qid++) {
		bool pending = false;
		TEE_Result res = TEE_SUCCESS;

		res = virtqueue_set_notifications(vsock->vqs[qid], enable,
						  &pending);
		if (res)
			return res;
		if (enable && pending)
			frontend_schedule(vsock->ep);
	}

	return TEE_SUCCESS;
}

/* Caller claims processing under devices_lock before using the queues. */
static TEE_Result run_device(struct virtio_vsock *vsock, size_t budget,
			     enum vsock_work mode)
{
	bool added[VIRTIO_VSOCK_VQ_COUNT] = { };
	TEE_Result res = TEE_SUCCESS;
	TEE_Result kick_res = TEE_SUCCESS;
	bool retry = false;
	bool stop = false;

	if (mode == VSOCK_ALL_QUEUES)
		res = set_notifications(vsock, false);
	else if (vsock->reset_pending)
		res = TEE_ERROR_BUSY;
	if (!res) {
		res = process_queues(vsock, budget, added, mode);
		kick_res = kick_queues(vsock, added);
		if (!res)
			res = kick_res;
	}

	stop = kick_res || res == TEE_ERROR_SECURITY ||
	       res == TEE_ERROR_BAD_STATE;
	if (!stop && mode == VSOCK_ALL_QUEUES &&
	    set_notifications(vsock, true)) {
		res = TEE_ERROR_BAD_STATE;
		stop = true;
	}
	if (stop)
		tee_vsock_endpoint_disconnect(vsock->ep);
	else if (mode == VSOCK_ALL_QUEUES)
		tee_vsock_endpoint_notify(vsock->ep);

	/* Retry inline sends once in a full pass that reclaims TX buffers. */
	if (mode == VSOCK_TX_ONLY)
		retry = res == TEE_ERROR_BUSY || res == TEE_ERROR_OUT_OF_MEMORY;

	mutex_lock(&devices_lock);
	if (stop)
		unpublish_device(vsock);
	else if (vsock->rerun || retry)
		frontend_schedule(vsock->ep);
	vsock->rerun = false;
	vsock->processing = false;
	condvar_signal(&vsock->idle);
	mutex_unlock(&devices_lock);
	return res;
}

static void run_frontend(struct tee_vsock_endpoint *ep, enum vsock_work mode)
{
	struct virtio_vsock *vsock = NULL;

	if (!mutex_trylock(&devices_lock)) {
		frontend_schedule(ep);
		return;
	}
	vsock = find_endpoint(ep);
	if (!vsock || vsock->processing) {
		if (vsock)
			vsock->rerun = true;
		mutex_unlock(&devices_lock);
		return;
	}

	vsock->processing = true;
	mutex_unlock(&devices_lock);
	run_device(vsock, 32, mode);
}

TEE_Result virtio_vsock_process(struct virtio_device *vdev, size_t budget)
{
	struct virtio_vsock *vsock = NULL;
	TEE_Result res = TEE_SUCCESS;

	if (!budget)
		return TEE_ERROR_BAD_PARAMETERS;
	mutex_lock(&devices_lock);
	vsock = find_device(vdev);
	if (!vsock)
		res = TEE_ERROR_BAD_STATE;
	else if (vsock->processing)
		res = TEE_ERROR_BUSY;
	else
		vsock->processing = true;
	mutex_unlock(&devices_lock);
	if (res)
		return res;

	return run_device(vsock, budget, VSOCK_ALL_QUEUES);
}
