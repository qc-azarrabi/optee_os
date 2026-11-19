// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <atomic.h>
#include <drivers/virtio_be.h>
#include <drivers/virtio_vsock.h>
#include <initcall.h>
#include <io.h>
#include <kernel/spinlock.h>
#include <malloc.h>
#include <string.h>
#include <tee/tee_vsock.h>
#include <trace.h>

#include "virtio_vsock_private.h"

struct virtio_vsock_be {
	LIST_ENTRY(virtio_vsock_be) link;
	TAILQ_ENTRY(virtio_vsock_be) pending_link;
	bool queued;
	struct virtio_be_dev *vbe_dev;
	/* Reserve the replacement CID until the endpoint accepts it. */
	uint64_t reserved_cid;
	uintptr_t start_seq;
	bool working;
	bool wake_pending;
	struct tee_vsock_endpoint *ep;
	uint64_t guest_cid;
	uint32_t generation;
	bool started;
	bool reset_pending;
};

struct vsock_be_work {
	struct tee_vsock_endpoint *ep;
	uintptr_t start_seq;
	uint32_t saved_exceptions;
	bool reset_pending;
	bool progress;
	bool notify[VIRTIO_VSOCK_VQ_COUNT];
};

static LIST_HEAD(, virtio_vsock_be) instances =
	LIST_HEAD_INITIALIZER(instances);
static TAILQ_HEAD(, virtio_vsock_be) pending_devices __nex_data =
	TAILQ_HEAD_INITIALIZER(pending_devices);
/* Protect instance lookup, CID reservations and pending work. */
static unsigned int instances_lock __nex_bss;

/* Caller holds instances_lock. */
static struct virtio_vsock_be *find_started(struct tee_vsock_endpoint *ep)
{
	struct virtio_vsock_be *vsock = NULL;

	LIST_FOREACH(vsock, &instances, link)
		if (vsock->started && vsock->ep == ep)
			return vsock;

	return NULL;
}

/* Caller holds instances_lock. */
static bool cid_in_use(uint64_t cid, const struct virtio_vsock_be *except)
{
	struct virtio_vsock_be *vsock = NULL;

	LIST_FOREACH(vsock, &instances, link)
		if (vsock != except &&
		    (vsock->guest_cid == cid || vsock->reserved_cid == cid))
			return true;
	return false;
}

/* Backend scheduling. */

/* Caller holds instances_lock. Signal only when the queue was empty. */
static bool queue_backend(struct virtio_vsock_be *vsock)
{
	bool signal = TAILQ_EMPTY(&pending_devices);

	if (vsock->queued)
		return false;
	TAILQ_INSERT_TAIL(&pending_devices, vsock, pending_link);
	vsock->queued = true;
	return signal;
}

static void backend_schedule(struct tee_vsock_endpoint *ep)
{
	struct virtio_vsock_be *vsock = NULL;
	uint32_t exceptions = 0;
	bool signal = false;

	if (!bottom_half_enabled())
		return;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock = find_started(ep);
	if (vsock)
		signal = queue_backend(vsock);
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (signal)
		request_bottom_half();
}

static void backend_started(struct notif_driver *nd __unused,
			    enum notif_event ev, uint16_t guest_id)
{
	uint32_t exceptions = 0;

	if (ev != NOTIF_EVENT_STARTED || guest_id)
		return;
	exceptions = cpu_spin_lock_xsave(&instances_lock);
	if (!TAILQ_EMPTY(&pending_devices))
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
}
DECLARE_KEEP_PAGER(backend_started);

static void backend_bottom_half(struct notif_driver *nd, enum notif_event ev);
static void backend_transmit(struct tee_vsock_endpoint *ep);

static struct notif_driver backend_notif __nex_data = {
	.atomic_cb = backend_started,
	.yielding_cb = backend_bottom_half,
};

static const struct tee_vsock_endpoint_ops endpoint_ops = {
	.transmit = backend_transmit,
	.schedule = backend_schedule,
};

/* Device configuration and setup. */

static TEE_Result create(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = calloc(1, sizeof(*vsock));
	uint64_t cid = CFG_VIRTIO_VSOCK_CID;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	static_assert(CFG_VIRTIO_VSOCK_CID > TEE_VSOCK_CID_HOST);
	static_assert(CFG_VIRTIO_VSOCK_CID < UINT32_MAX);
	if (!vsock)
		return TEE_ERROR_OUT_OF_MEMORY;
	vsock->vbe_dev = vbe_dev;
	exceptions = cpu_spin_lock_xsave(&instances_lock);
	while (cid < UINT32_MAX && cid_in_use(cid, NULL))
		cid++;
	if (cid < UINT32_MAX) {
		vsock->guest_cid = cid;
		LIST_INSERT_HEAD(&instances, vsock, link);
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (cid == UINT32_MAX) {
		free(vsock);
		return TEE_ERROR_OUT_OF_MEMORY;
	}
	res = tee_vsock_endpoint_create(TEE_VSOCK_CID_HOST, cid, &endpoint_ops,
					&vsock->ep);
	if (res) {
		exceptions = cpu_spin_lock_xsave(&instances_lock);
		LIST_REMOVE(vsock, link);
		cpu_spin_unlock_xrestore(&instances_lock, exceptions);
		free(vsock);
		return res;
	}
	virtio_be_dev_set_data(vbe_dev, vsock);
	return TEE_SUCCESS;
}

static void destroy(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);
	uint32_t exceptions = 0;
	bool signal = false;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	assert(!vsock->started);
	LIST_REMOVE(vsock, link);
	vsock->vbe_dev = NULL;
	/* Wake socket users on a yielding thread. */
	if (tee_vsock_endpoint_retire(vsock->ep) && bottom_half_enabled()) {
		signal = queue_backend(vsock);
		cpu_spin_unlock_xrestore(&instances_lock, exceptions);
		if (signal)
			request_bottom_half();
		return;
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	tee_vsock_endpoint_put(vsock->ep);
	free(vsock);
}

struct tee_vsock_endpoint *virtio_vsock_be_acquire_endpoint(uint64_t cid)
{
	struct virtio_vsock_be *vsock = NULL;
	struct tee_vsock_endpoint *ep = NULL;
	uint32_t exceptions = 0;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	LIST_FOREACH(vsock, &instances, link) {
		if (vsock->started && vsock->guest_cid == cid &&
		    !vsock->reserved_cid) {
			ep = tee_vsock_endpoint_get(vsock->ep);
			break;
		}
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	return ep;
}

static TEE_Result validate_features(struct virtio_be_dev *vbe_dev __unused,
				    const struct virtio_features *feat)
{
	if (virtio_feature_test(feat, VIRTIO_VSOCK_F_NO_IMPLIED_STREAM) &&
	    !virtio_feature_test(feat, VIRTIO_VSOCK_F_STREAM))
		return TEE_ERROR_NOT_SUPPORTED;
	return TEE_SUCCESS;
}

static TEE_Result start(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	if (vsock->start_seq == UINTPTR_MAX)
		return TEE_ERROR_OVERFLOW;
	res = virtio_be_dev_ready(vbe_dev);
	if (res)
		return res;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock->start_seq++;
	vsock->started = true;
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	backend_schedule(vsock->ep);
	return TEE_SUCCESS;
}

static void stop(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);
	uint32_t exceptions = 0;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	/* The core stopped the queues. Close lookup before they are unbound. */
	vsock->started = false;
	vsock->working = false;
	vsock->wake_pending = false;
	vsock->reset_pending = false;
	if (vsock->queued) {
		TAILQ_REMOVE(&pending_devices, vsock, pending_link);
		vsock->queued = false;
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	tee_vsock_endpoint_reset_flows(vsock->ep);
}

static uint32_t get_generation(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);

	return atomic_load_u32(&vsock->generation);
}

static TEE_Result read_config(struct virtio_be_dev *vbe_dev, uint32_t offset,
			      void *buffer, size_t size, uint32_t *generation)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);
	uint8_t config[sizeof(uint64_t)] = { };
	uint32_t exceptions = 0;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	put_unaligned_le64(config, vsock->guest_cid);
	*generation = get_generation(vbe_dev);
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (size)
		memcpy(buffer, config + offset, size);
	return TEE_SUCCESS;
}

static void queue_kicked(struct virtio_be_dev *vbe_dev, uint16_t qid __unused)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);

	backend_schedule(vsock->ep);
}

static const struct virtio_be_ops ops = {
	.create = create,
	.destroy = destroy,
	.validate_features = validate_features,
	.start = start,
	.stop = stop,
	.queue_kicked = queue_kicked,
	.get_generation = get_generation,
	.read_config = read_config,
};

static struct virtio_be_dev_type type = {
	.name = VIRTIO_VSOCK_BE_NAME,
	.device = VIRTIO_ID_VSOCK,
	.vendor = UINT32_MAX,
	.features.words[0] = BIT32(VIRTIO_VSOCK_F_STREAM) |
			     BIT32(VIRTIO_VSOCK_F_NO_IMPLIED_STREAM),
	.config_size = sizeof(uint64_t),
	.queue_count = VIRTIO_VSOCK_VQ_COUNT,
	.max_queue_size = 32,
	.ops = &ops,
};

static TEE_Result register_vsock(void)
{
	TEE_Result res = virtio_be_register_type(&type);

	if (!res && bottom_half_enabled())
		notif_register_driver(&backend_notif);
	return res;
}
driver_init(register_vsock);

static TEE_Result change_cid(struct virtio_vsock_be *vsock, uint64_t cid)
{
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	if (cid <= TEE_VSOCK_CID_HOST || cid >= UINT32_MAX)
		return TEE_ERROR_BAD_PARAMETERS;
	exceptions = cpu_spin_lock_xsave(&instances_lock);
	if (vsock->working) {
		cpu_spin_unlock_xrestore(&instances_lock, exceptions);
		return TEE_ERROR_BUSY;
	}
	if (cid_in_use(cid, vsock)) {
		cpu_spin_unlock_xrestore(&instances_lock, exceptions);
		return TEE_ERROR_ACCESS_CONFLICT;
	}
	vsock->reserved_cid = cid;
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	res = tee_vsock_endpoint_reset(vsock->ep, TEE_VSOCK_CID_HOST, cid);
	exceptions = cpu_spin_lock_xsave(&instances_lock);
	if (!res) {
		vsock->guest_cid = cid;
		vsock->reset_pending = vsock->started;
		__atomic_add_fetch(&vsock->generation, 1, __ATOMIC_RELAXED);
	}
	vsock->reserved_cid = 0;
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	backend_schedule(vsock->ep);
	return res;
}

TEE_Result virtio_vsock_be_set_cid(struct virtio_be_dev *vbe_dev, uint64_t cid)
{
	if (virtio_be_dev_get_status(vbe_dev))
		return TEE_ERROR_BAD_STATE;
	return change_cid(virtio_be_dev_get_data(vbe_dev), cid);
}

TEE_Result virtio_vsock_be_transport_reset(struct virtio_be_dev *vbe_dev,
					   uint64_t cid)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);
	TEE_Result res = TEE_SUCCESS;

	if (!vsock->started)
		return TEE_ERROR_BAD_STATE;
	res = change_cid(vsock, cid);
	if (res)
		return res;
	virtio_be_dev_notify_config(vbe_dev);
	return TEE_SUCCESS;
}

struct tee_vsock_endpoint *
virtio_vsock_be_get_endpoint(struct virtio_be_dev *vbe_dev)
{
	struct virtio_vsock_be *vsock = virtio_be_dev_get_data(vbe_dev);

	return vsock->ep;
}

/* Queue processing. */

static TEE_Result lock_work_queue(struct vsock_be_work *work, uint16_t qid,
				  struct virtqueue_be **vqp)
{
	struct virtio_vsock_be *vsock = NULL;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_ERROR_BAD_STATE;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock = find_started(work->ep);
	if (vsock && vsock->start_seq == work->start_seq) {
		res = virtio_be_dev_lock_queue(vsock->vbe_dev, qid, vqp);
		if (res == TEE_ERROR_BAD_STATE)
			res = TEE_ERROR_ITEM_NOT_FOUND;
	}
	if (res) {
		cpu_spin_unlock_xrestore(&instances_lock, exceptions);
		return res;
	}
	/* Keep exceptions masked until the queue lock is released. */
	work->saved_exceptions = exceptions;
	cpu_spin_unlock(&instances_lock);
	return TEE_SUCCESS;
}

static bool queue_idle(TEE_Result res)
{
	return res == TEE_ERROR_ITEM_NOT_FOUND || res == TEE_ERROR_BUSY;
}

static void unlock_work_queue(struct vsock_be_work *work,
			      struct virtqueue_be *vq, TEE_Result res)
{
	if (res && !queue_idle(res))
		virtio_be_dev_needs_reset(virtqueue_be_get_device(vq));
	virtqueue_be_unlock(vq);
	thread_unmask_exceptions(work->saved_exceptions);
}

/* TX is readable by the device. RX and event buffers are writable. */
static TEE_Result get_request(struct virtqueue_be *vq,
			      struct virtio_be_request **reqp, uint64_t *size)
{
	uint16_t qid = virtqueue_be_get_qid(vq);
	size_t min_size = VIRTIO_VSOCK_HDR_SIZE;
	uint64_t readable = 0;
	uint64_t writable = 0;
	TEE_Result res = TEE_SUCCESS;

	res = virtqueue_be_get_request(vq, reqp);
	if (res)
		return res;

	res = virtio_be_request_remaining(*reqp, &readable, &writable);
	if (res)
		return res;

	if (qid == VIRTIO_VSOCK_VQ_TX) {
		if (writable || readable < VIRTIO_VSOCK_HDR_SIZE)
			return TEE_ERROR_BAD_FORMAT;
		*size = readable;
		return TEE_SUCCESS;
	}

	if (qid == VIRTIO_VSOCK_VQ_EVENT)
		min_size = sizeof(uint32_t);
	if (readable || writable < min_size)
		return TEE_ERROR_BAD_FORMAT;
	*size = writable;

	return TEE_SUCCESS;
}

/* Return each borrowed chain before releasing its queue lock. */
static TEE_Result finish_request(struct vsock_be_work *work,
				 struct virtqueue_be *vq,
				 struct virtio_be_request *req, TEE_Result res)
{
	if (!res)
		res = virtio_be_request_complete(&req);
	if (res && req)
		virtio_be_request_cancel(&req);
	if (!res) {
		work->progress = true;
		work->notify[virtqueue_be_get_qid(vq)] = true;
	}
	unlock_work_queue(work, vq, res);

	return res;
}

/* Copy a TX payload into socket storage before returning the chain. */
static TEE_Result receive_packet(struct vsock_be_work *work)
{
	struct tee_vsock_endpoint *ep = work->ep;
	struct virtio_vsock_hdr hdr = { };
	struct virtqueue_be *vq = NULL;
	struct virtio_be_request *req = NULL;
	uint8_t header[VIRTIO_VSOCK_HDR_SIZE] = { };
	uint64_t readable = 0;
	void *payload = NULL;
	size_t copied = 0;
	TEE_Result res = TEE_SUCCESS;

	res = tee_vsock_rx_acquire(ep);
	if (res)
		return res;

	res = lock_work_queue(work, VIRTIO_VSOCK_VQ_TX, &vq);
	if (res)
		goto out;

	res = get_request(vq, &req, &readable);
	if (res)
		goto finish;

	res = virtio_be_request_copy_from(req, header, sizeof(header), &copied);
	if (res)
		goto finish;
	if (copied != sizeof(header)) {
		res = TEE_ERROR_BAD_FORMAT;
		goto finish;
	}

	virtio_vsock_decode_header(header, &hdr);
	payload = tee_vsock_rx_prepare(ep, &hdr, readable - sizeof(header));
	if (payload) {
		res = virtio_be_request_copy_from(req, payload, hdr.len,
						  &copied);
		if (!res && copied != hdr.len)
			res = TEE_ERROR_BAD_FORMAT;
	}

finish:
	res = finish_request(work, vq, req, res);
out:
	tee_vsock_rx_release(ep, res ? NULL : &hdr);

	return res;
}

static TEE_Result write_request(struct virtio_be_request *req,
				const void *data, size_t size)
{
	size_t copied = 0;
	TEE_Result res = TEE_SUCCESS;

	res = virtio_be_request_copy_to(req, data, size, &copied);
	if (!res && copied != size)
		return TEE_ERROR_BAD_FORMAT;

	return res;
}

static TEE_Result send_packet(struct vsock_be_work *work)
{
	struct virtio_vsock_hdr hdr = { };
	struct virtqueue_be *vq = NULL;
	struct virtio_be_request *req = NULL;
	const void *payload = NULL;
	uint8_t header[VIRTIO_VSOCK_HDR_SIZE] = { };
	uint64_t writable = 0;
	size_t size = 0;
	bool sent = false;
	TEE_Result res = TEE_SUCCESS;

	res = tee_vsock_tx_acquire(work->ep, &hdr, &payload);
	if (res)
		return res;

	res = lock_work_queue(work, VIRTIO_VSOCK_VQ_RX, &vq);
	if (res)
		goto out;

	res = get_request(vq, &req, &writable);
	if (res)
		goto finish;

	/* Return a header-only buffer unused if the packet needs data. */
	size = MIN((uint64_t)hdr.len, writable - sizeof(header));
	if (hdr.len && !size)
		goto finish;

	hdr.len = size;
	virtio_vsock_encode_header(header, &hdr);
	res = write_request(req, header, sizeof(header));
	if (!res && size)
		res = write_request(req, payload, size);
	sent = !res;

finish:
	res = finish_request(work, vq, req, res);
out:
	tee_vsock_tx_release(work->ep, size, sent && !res);

	return res;
}

static TEE_Result send_reset_event(struct vsock_be_work *work)
{
	struct virtqueue_be *vq = NULL;
	struct virtio_be_request *req = NULL;
	uint8_t event[sizeof(uint32_t)] = { };
	uint64_t writable = 0;
	TEE_Result res = TEE_SUCCESS;

	res = lock_work_queue(work, VIRTIO_VSOCK_VQ_EVENT, &vq);
	if (res)
		return res;

	res = get_request(vq, &req, &writable);
	if (!res) {
		put_unaligned_le32(event, VIRTIO_VSOCK_EVENT_TRANSPORT_RESET);
		res = write_request(req, event, sizeof(event));
	}

	res = finish_request(work, vq, req, res);
	if (!res)
		work->reset_pending = false;

	return res;
}

static TEE_Result process_queues(struct vsock_be_work *work, size_t budget,
				 bool *rerun, enum vsock_work mode)
{
	size_t n = 0;
	TEE_Result res = TEE_SUCCESS;

	/* Wait for an event buffer before resuming packets. */
	if (work->reset_pending) {
		res = send_reset_event(work);
		if (queue_idle(res))
			return TEE_SUCCESS;
		if (res)
			return res;
	}

	budget = MIN(budget, (size_t)64);
	for (n = 0; n < budget; n++) {
		work->progress = false;

		/* Drain output while input waits for reply storage. */
		res = send_packet(work);
		if (res && !queue_idle(res))
			return res;
		/* A socket send leaves incoming packets to the bottom half. */
		if (mode == VSOCK_ALL_QUEUES) {
			res = receive_packet(work);
			if (res && !queue_idle(res))
				return res;
		} else if (res == TEE_ERROR_BUSY) {
			return res;
		}
		if (!work->progress)
			break;
	}
	*rerun = n == budget;

	return TEE_SUCCESS;
}

/* Send one notification per used queue after a batch of packets. */
static TEE_Result notify_queues(struct vsock_be_work *work)
{
	uint16_t qid = 0;

	for (qid = 0; qid < ARRAY_SIZE(work->notify); qid++) {
		struct virtqueue_be *vq = NULL;
		TEE_Result res = TEE_SUCCESS;

		if (!work->notify[qid])
			continue;
		res = lock_work_queue(work, qid, &vq);
		if (res)
			return res;
		res = virtqueue_be_notify(vq);
		unlock_work_queue(work, vq, res);
		if (res)
			return res;
	}

	return TEE_SUCCESS;
}

static TEE_Result process_endpoint(struct tee_vsock_endpoint *ep, uintptr_t seq,
				   size_t budget, enum vsock_work mode)
{
	struct vsock_be_work work = { .ep = ep };
	struct virtio_vsock_be *vsock = NULL;
	uint32_t exceptions = 0;
	bool rerun = false;
	TEE_Result notify_res = TEE_SUCCESS;
	TEE_Result res = TEE_ERROR_BAD_STATE;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock = find_started(ep);
	if (!vsock || (mode == VSOCK_ALL_QUEUES && seq != vsock->start_seq))
		goto out;
	if (virtio_be_dev_get_status(vsock->vbe_dev) &
	    (VIRTIO_STATUS_FAILED | VIRTIO_STATUS_DEVICE_NEEDS_RESET))
		goto out;
	if (vsock->working || vsock->reserved_cid) {
		vsock->wake_pending = true;
		res = TEE_ERROR_BUSY;
		goto out;
	}
	vsock->working = true;
	work.start_seq = vsock->start_seq;
	work.reset_pending = vsock->reset_pending;
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);

	res = process_queues(&work, budget, &rerun, mode);
	if (mode == VSOCK_TX_ONLY && res == TEE_ERROR_BUSY)
		rerun = true;
	notify_res = notify_queues(&work);
	if (!res)
		res = notify_res;
	if (res && !queue_idle(res))
		EMSG("vsock backend processing: %#"PRIx32, res);

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock = find_started(ep);
	if (!vsock || vsock->start_seq != work.start_seq) {
		rerun = false;
		goto out;
	}
	vsock->reset_pending = work.reset_pending;
	rerun |= vsock->wake_pending;
	vsock->wake_pending = false;
	vsock->working = false;
out:
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (rerun)
		backend_schedule(ep);
	return res;
}

TEE_Result virtio_vsock_be_process(struct virtio_be_dev *vbe_dev, size_t budget)
{
	struct virtio_vsock_be *vsock = NULL;
	struct tee_vsock_endpoint *ep = NULL;
	uintptr_t seq = 0;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_ERROR_BAD_STATE;

	if (!budget)
		return TEE_ERROR_BAD_PARAMETERS;
	exceptions = cpu_spin_lock_xsave(&instances_lock);
	LIST_FOREACH(vsock, &instances, link) {
		if (vsock->vbe_dev == vbe_dev && vsock->started) {
			ep = tee_vsock_endpoint_get(vsock->ep);
			seq = vsock->start_seq;
			break;
		}
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (ep) {
		res = process_endpoint(ep, seq, budget, VSOCK_ALL_QUEUES);
		tee_vsock_endpoint_put(ep);
	}
	return res;
}

static void backend_transmit(struct tee_vsock_endpoint *ep)
{
	process_endpoint(ep, 0, 32, VSOCK_TX_ONLY);
}

static void backend_bottom_half(struct notif_driver *nd __unused,
				enum notif_event ev)
{
	struct virtio_vsock_be *vsock = NULL;
	struct tee_vsock_endpoint *ep = NULL;
	uint32_t exceptions = 0;
	uintptr_t seq = 0;
	bool more = false;

	if (!can_run_bottom_half(ev))
		return;

	exceptions = cpu_spin_lock_xsave(&instances_lock);
	vsock = TAILQ_FIRST(&pending_devices);
	if (vsock) {
		TAILQ_REMOVE(&pending_devices, vsock, pending_link);
		vsock->queued = false;
		more = !TAILQ_EMPTY(&pending_devices);
		/* A detached instance retains its endpoint until cleanup. */
		if (vsock->vbe_dev) {
			assert(vsock->started);
			ep = tee_vsock_endpoint_get(vsock->ep);
			seq = vsock->start_seq;
		}
	}
	cpu_spin_unlock_xrestore(&instances_lock, exceptions);
	if (!vsock)
		return;
	if (more)
		request_bottom_half();
	if (ep) {
		process_endpoint(ep, seq, 32, VSOCK_ALL_QUEUES);
	} else {
		ep = vsock->ep;
		free(vsock);
	}
	tee_vsock_endpoint_notify(ep);
	tee_vsock_endpoint_put(ep);
}
