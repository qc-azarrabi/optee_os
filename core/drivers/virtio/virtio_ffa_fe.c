// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <drivers/virtio_ffa.h>
#include <drivers/virtio_ring.h>
#include <ffa.h>
#include <initcall.h>
#include <kernel/callout.h>
#include <kernel/delay.h>
#include <kernel/dt.h>
#include <kernel/notif.h>
#include <kernel/thread_private.h>
#include <kernel/thread_spmc.h>
#include <libfdt.h>
#include <malloc.h>
#include <mm/core_memprot.h>
#include <string.h>

#define RESCAN_US	1000000
#define POLL_MS		10
#define POLL_BUDGET	8
#define PEER_PAGES	16
#define QUEUE_SIZE	32
#define MANIFEST_RW_NS	(BIT32(0) | BIT32(1) | BIT32(3))

struct frontend_peer {
	TAILQ_ENTRY(frontend_peer) link;
	struct virtio_ffa ffa;
	struct virtio_ffa_area area;
	bool seen;
	bool closing;
	bool bound;
	tee_mm_entry_t *pages;
};

/* One yielding owner changes membership, polls and tears down associations. */
static struct mutex owner_lock = MUTEX_INITIALIZER;
static TAILQ_HEAD(, frontend_peer) peers = TAILQ_HEAD_INITIALIZER(peers);
static uint64_t next_scan;
static bool enabled;
static tee_mm_pool_t pool;

/* Caller holds owner_lock. */
static struct frontend_peer *find_peer(uint16_t id)
{
	struct frontend_peer *peer = NULL;

	TAILQ_FOREACH(peer, &peers, link)
		if (peer->ffa.endpoint == id)
			return peer;
	return NULL;
}

static TEE_Result open_peer(uint16_t id)
{
	struct frontend_peer *peer = calloc(1, sizeof(*peer));
	TEE_Result res = TEE_SUCCESS;

	if (!peer)
		return TEE_ERROR_OUT_OF_MEMORY;
	res = virtio_ffa_init(&peer->ffa, id);
	if (res) {
		free(peer);
		return res;
	}
	peer->seen = true;
	TAILQ_INSERT_TAIL(&peers, peer, link);
	res = virtio_ffa_negotiate(&peer->ffa);
	if (!res)
		res = virtio_ffa_enable_events(&peer->ffa);
	if (!res && !pool.entry) {
		size_t count = 0;

		res = virtio_ffa_get_devices(&peer->ffa, NULL, &count);
		if (res == TEE_ERROR_SHORT_BUFFER)
			res = TEE_SUCCESS;
		if (!res)
			IMSG("FF-A peer %#x: %zu devices, no frontend queue pool",
			     id, count);
	}
	peer->closing = !!res;
	return res;
}

static TEE_Result discover_peers(void)
{
	static const uint32_t uuid[4] = VIRTIO_FFA_DEVICE_UUID;
	struct ffa_service_partition *parts = NULL;
	struct frontend_peer *peer = NULL;
	size_t count = 0;
	size_t n = 0;
	TEE_Result res = ffa_service_discover(uuid, NULL, &count);

	if (res == TEE_ERROR_SHORT_BUFFER) {
		parts = calloc(count, sizeof(*parts));
		if (!parts)
			return TEE_ERROR_OUT_OF_MEMORY;
		res = ffa_service_discover(uuid, parts, &count);
	}
	if (res && res != TEE_ERROR_ITEM_NOT_FOUND)
		goto out;

	/* Reconcile only a complete inventory. A failed scan removes no peer. */
	TAILQ_FOREACH(peer, &peers, link)
		peer->seen = false;
	for (n = 0; n < count; n++) {
		uint16_t id = parts[n].id;

		if (id == thread_spmc_get_endpoint_id() ||
		    !(parts[n].properties & FFA_PART_PROP_DIRECT_REQ2_RECV))
			continue;
		peer = find_peer(id);
		if (peer) {
			peer->seen = true;
			continue;
		}
		res = open_peer(id);
		if (res)
			DMSG("FF-A peer %#x negotiation: %#"PRIx32, id, res);
	}
	TAILQ_FOREACH(peer, &peers, link)
		if (!peer->seen)
			peer->closing = true;
	res = TEE_SUCCESS;
out:
	free(parts);
	return res;
}

static TEE_Result bind_devices(struct frontend_peer *peer, struct mobj *mobj,
			       uint16_t queue_size)
{
	TEE_Result res = virtio_ffa_share(&peer->ffa, &peer->area, mobj, 0);

	if (!res)
		res = virtio_ffa_probe_devices(&peer->ffa, &peer->area,
					       queue_size);
	peer->bound = !res;
	peer->closing = !!res;
	return res;
}

TEE_Result virtio_ffa_fe_bind(uint16_t endpoint, struct mobj *mobj,
			      uint16_t queue_size)
{
	struct frontend_peer *peer = NULL;
	TEE_Result res = TEE_ERROR_ITEM_NOT_FOUND;

	if (!mobj || !mobj_get_va(mobj, 0, mobj->size) ||
	    !IS_POWER_OF_TWO(queue_size) ||
	    queue_size > VRING_MAX_SIZE)
		return TEE_ERROR_BAD_PARAMETERS;
	if (!mutex_trylock(&owner_lock))
		return TEE_ERROR_BUSY;
	peer = find_peer(endpoint);
	if (peer) {
		if (peer->closing || peer->bound)
			res = TEE_ERROR_BAD_STATE;
		else
			res = bind_devices(peer, mobj, queue_size);
	}
	mutex_unlock(&owner_lock);
	return res;
}

/* Each association gets exclusive pages until its FF-A handle is reclaimed. */
static TEE_Result provision_peer(struct frontend_peer *peer)
{
	paddr_t pages[PEER_PAGES] = { };
	const size_t size = PEER_PAGES * SMALL_PAGE_SIZE;
	struct mobj *mobj = NULL;
	TEE_Result res = TEE_SUCCESS;
	size_t n = 0;

	peer->pages = tee_mm_alloc(&pool, size);
	if (!peer->pages)
		return TEE_ERROR_OUT_OF_MEMORY;
	for (n = 0; n < ARRAY_SIZE(pages); n++)
		pages[n] = tee_mm_get_smem(peer->pages) + n * SMALL_PAGE_SIZE;
	mobj = ffa_memory_map(pages, ARRAY_SIZE(pages));
	if (!mobj) {
		tee_mm_free(peer->pages);
		peer->pages = NULL;
		return TEE_ERROR_OUT_OF_MEMORY;
	}
	/* A different peer may have used these pages before reclamation. */
	memset(mobj_get_va(mobj, 0, size), 0, size);
	res = bind_devices(peer, mobj, QUEUE_SIZE);
	mobj_put(mobj);
	return res;
}

static TEE_Result poll_peer(struct frontend_peer *peer, bool *more)
{
	size_t n = 0;

	for (n = 0; n < POLL_BUDGET; n++) {
		uint8_t event[VIRTIO_FFA_MAX_SIZE] = { };
		const struct virtio_msg *msg = (const void *)event;
		size_t size = sizeof(event);
		size_t response_size = 0;
		TEE_Result res = virtio_ffa_poll_event(&peer->ffa, event, &size);

		if (res == TEE_ERROR_ITEM_NOT_FOUND)
			return TEE_SUCCESS;
		if (res)
			return res;
		if (msg->type & VIRTIO_MSG_TYPE_BUS) {
			/* Re-enumerate a changed inventory on a fresh bus. */
			if (msg->msg_id == VIRTIO_BUS_EVENT_DEVICE ||
			    (msg->msg_id == FFA_BUS_EVENT_AREA_RELEASE &&
			     peer->area.reclaimable))
				return TEE_ERROR_BAD_STATE;
			continue;
		}
		/* Poll released the exchange mutex before this class callback. */
		res = virtio_msg_bus_dispatch(&peer->ffa.bus, event, size,
					      NULL, &response_size);
		if (res && res != TEE_ERROR_ITEM_NOT_FOUND &&
		    res != TEE_ERROR_NOT_SUPPORTED)
			return res;
	}
	*more = true;
	return TEE_SUCCESS;
}

static void close_peer(struct frontend_peer *peer)
{
	TEE_Result res = virtio_ffa_deinit(&peer->ffa);

	if (res) {
		DMSG("FF-A peer %#x teardown: %#"PRIx32, peer->ffa.endpoint,
		     res);
		return;
	}
	tee_mm_free(peer->pages);
	TAILQ_REMOVE(&peers, peer, link);
	free(peer);
}

TEE_Result virtio_ffa_fe_poll(void)
{
	struct frontend_peer *peer = NULL;
	struct frontend_peer *next = NULL;
	bool more = false;
	TEE_Result res = TEE_SUCCESS;

	if (!enabled)
		return TEE_ERROR_NOT_SUPPORTED;
	if (!mutex_trylock(&owner_lock))
		return TEE_ERROR_BUSY;
	if (timeout_elapsed(next_scan)) {
		res = discover_peers();
		next_scan = timeout_init_us(RESCAN_US);
	}
	TAILQ_FOREACH_SAFE(peer, &peers, link, next) {
		if (!peer->closing && !peer->bound && pool.entry) {
			TEE_Result rc = provision_peer(peer);

			if (rc && rc != TEE_ERROR_OUT_OF_MEMORY)
				peer->closing = true;
		}
		if (!peer->closing && peer->bound) {
			TEE_Result rc = poll_peer(peer, &more);

			if (rc && rc != TEE_ERROR_BUSY)
				peer->closing = true;
		}
		if (peer->closing)
			close_peer(peer);
	}
	mutex_unlock(&owner_lock);
	if (more && notif_async_is_started(0))
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
	return res;
}

static void started(struct notif_driver *nd __unused, enum notif_event ev,
		    uint16_t guest)
{
	if (ev == NOTIF_EVENT_STARTED && !guest)
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
}
DECLARE_KEEP_PAGER(started);

static void bottom_half(struct notif_driver *nd __unused, enum notif_event ev)
{
	if (ev == NOTIF_EVENT_DO_BOTTOM_HALF &&
	    !FFA_DST(thread_get_tsd()->rpc_target_info))
		virtio_ffa_fe_poll();
}

#ifdef CFG_CALLOUT
static struct callout timer __nex_bss;

static bool poll_tick(struct callout *co __unused)
{
	if (notif_async_is_started(0))
		notif_send_async(NOTIF_VALUE_DO_BOTTOM_HALF, 0);
	return true;
}
DECLARE_KEEP_PAGER(poll_tick);
#endif

static struct notif_driver notif __nex_data = {
	.atomic_cb = started,
	.yielding_cb = bottom_half,
};

/* The platform may supply an owned RW non-secure region for device queues. */
static TEE_Result init_pool(const void *fdt)
{
	int regions = fdt_path_offset(fdt, "/memory-regions");
	int node = -1;
	uint64_t base = 0;
	uint64_t pages = 0;
	uint64_t attrs = 0;
	size_t size = 0;
	paddr_t end = 0;

	if (regions == -FDT_ERR_NOTFOUND)
		return TEE_SUCCESS;
	if (regions < 0)
		return TEE_ERROR_BAD_FORMAT;
	node = fdt_subnode_offset(fdt, regions, "virtio-pool");
	if (node == -FDT_ERR_NOTFOUND)
		return TEE_SUCCESS;
	if (node < 0 || fdt_node_check_compatible(fdt, regions,
					"arm,ffa-manifest-memory-regions") ||
	    dt_getprop_as_number(fdt, node, "attributes", &attrs) ||
	    attrs != MANIFEST_RW_NS ||
	    dt_getprop_as_number(fdt, node, "base-address", &base) ||
	    dt_getprop_as_number(fdt, node, "pages-count", &pages) ||
	    !IS_ALIGNED(base, SMALL_PAGE_SIZE) || pages < PEER_PAGES ||
	    pages >= UINT32_MAX || MUL_OVERFLOW(pages, SMALL_PAGE_SIZE, &size) ||
	    size > UINT32_MAX || ADD_OVERFLOW(base, size - 1, &end) ||
	    !core_pbuf_is(CORE_MEM_NON_SEC, base, size))
		return TEE_ERROR_BAD_PARAMETERS;
	if (!tee_mm_init(&pool, base, size, SMALL_PAGE_SHIFT,
			 TEE_MM_POOL_NO_FLAGS))
		return TEE_ERROR_OUT_OF_MEMORY;
	return TEE_SUCCESS;
}

static TEE_Result init_frontend(void)
{
	static const uint32_t uuid[4] = VIRTIO_FFA_DRIVER_UUID;
	const void *fdt = get_manifest_dt();
	const fdt32_t *ids = NULL;
	TEE_Result res = TEE_SUCCESS;
	int len = 0;
	size_t n = 0;

	if (!fdt)
		return TEE_SUCCESS;
	ids = fdt_getprop(fdt, 0, "uuid", &len);
	for (; ids && len >= (int)sizeof(uuid); ids += ARRAY_SIZE(uuid),
	     len -= sizeof(uuid)) {
		for (n = 0; n < ARRAY_SIZE(uuid); n++)
			if (fdt32_to_cpu(ids[n]) != uuid[n])
				break;
		if (n == ARRAY_SIZE(uuid)) {
			enabled = true;
			break;
		}
	}
	if (!enabled)
		return TEE_SUCCESS;
	res = init_pool(fdt);
	if (res) {
		enabled = false;
		return res;
	}
	if (IS_ENABLED(CFG_CORE_ASYNC_NOTIF)) {
		notif_register_driver(&notif);
#ifdef CFG_CALLOUT
		callout_add(&timer, poll_tick, POLL_MS);
#endif
	}
	return TEE_SUCCESS;
}
driver_init_late(init_frontend);
