// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) 2015-2021, Linaro Limited
 */

#include <compiler.h>
#include <kernel/notif.h>
#include <kernel/spinlock.h>
#include <kernel/thread.h>
#include <kernel/wait_queue.h>
#include <tee_api_defines.h>
#include <trace.h>
#include <types_ext.h>

#ifdef CFG_CORE_FFA
#include <arm.h>
#include <kernel/panic.h>
#include <kernel/tee_time.h>
#include <kernel/thread_spmc.h>

#define WQ_RPC_POLL_MS	1
#endif

static unsigned wq_spin_lock;


void wq_init(struct wait_queue *wq)
{
	*wq = (struct wait_queue)WAIT_QUEUE_INITIALIZER;
}

static TEE_Result do_notif(bool wait, int id, uint32_t base,
			   uint32_t timeout_ms,
			   const char *cmd_str __maybe_unused,
			   const void *sync_obj __maybe_unused,
			   const char *fname, int lineno __maybe_unused)
{
	TEE_Result res = TEE_SUCCESS;

	if (fname)
		DMSG("%s thread %d %p %s:%d", cmd_str, id,
		     sync_obj, fname, lineno);
	else
		DMSG("%s thread %d %p", cmd_str, id, sync_obj);

	if (wait)
		res = notif_wait_timeout(base + id, timeout_ms);
	else
		res = notif_send_sync(base + id);
	if (res)
		DMSG("%s thread %d res %#"PRIx32, cmd_str, id, res);

	return res;
}

static void slist_add_tail(struct wait_queue *wq, struct wait_queue_elem *wqe)
{
	struct wait_queue_elem *wqe_iter;

	/* Add elem to end of wait queue */
	wqe_iter = SLIST_FIRST(wq);
	if (wqe_iter) {
		while (SLIST_NEXT(wqe_iter, link))
			wqe_iter = SLIST_NEXT(wqe_iter, link);
		SLIST_INSERT_AFTER(wqe_iter, wqe, link);
	} else
		SLIST_INSERT_HEAD(wq, wqe, link);
}

void wq_wait_init_condvar(struct wait_queue *wq, struct wait_queue_elem *wqe,
		struct condvar *cv, bool wait_read)
{
	uint32_t old_itr_status;

	wqe->handle = thread_get_id();
#ifdef CFG_CORE_FFA
	wqe->rpc_target = thread_ffa_rpc_target();
#endif
	wqe->done = false;
	wqe->wait_read = wait_read;
	wqe->cv = cv;

	old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);

	slist_add_tail(wq, wqe);

	cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);
}

static TEE_Result wq_wait_final_helper(struct wait_queue *wq,
				       struct wait_queue_elem *wqe,
				       uint32_t timeout_ms,
				       const void *sync_obj, const char *fname,
				       int lineno)
{
	uint32_t old_itr_status = 0;

	do_notif(true, wqe->handle, NOTIF_SYNC_VALUE_BASE, timeout_ms, "sleep",
		 sync_obj, fname, lineno);

	old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);
	SLIST_REMOVE(wq, wqe, wait_queue_elem, link);
	cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);

	if (wqe->done)
		return TEE_SUCCESS;
	else
		return TEE_ERROR_TIMEOUT;
}

TEE_Result wq_wait_final(struct wait_queue *wq, struct wait_queue_elem *wqe,
			 uint32_t timeout_ms, const void *sync_obj,
			 const char *fname, int lineno)
{
	return wq_wait_final_helper(wq, wqe, timeout_ms, sync_obj, fname,
				    lineno);
}

#ifdef CFG_CORE_FFA
static void wq_wait_rpc_interval(int handle)
{
	TEE_Result res = notif_wait_timeout(NOTIF_FFA_WAIT_BASE + handle,
					    WQ_RPC_POLL_MS);

	/* Give Linux a scheduling opportunity if it rejects the wait key. */
	if (res && res != TEE_ERROR_TIMEOUT)
		tee_time_wait(WQ_RPC_POLL_MS);
}

TEE_Result wq_wait_final_ffa(struct wait_queue *wq, struct wait_queue_elem *wqe,
			     uint32_t timeout_ms)
{
	uint64_t start = 0;
	uint64_t ticks = 0;
	TEE_Result res = TEE_SUCCESS;
	uint32_t exceptions = 0;

	if (timeout_ms) {
		start = barrier_read_counter_timer();
		ticks = DIV_ROUND_UP((uint64_t)timeout_ms * read_cntfrq(), 1000);
	}

	exceptions = cpu_spin_lock_xsave(&wq_spin_lock);
	while (!wqe->done) {
		if (timeout_ms &&
		    barrier_read_counter_timer() - start >= ticks) {
			res = TEE_ERROR_TIMEOUT;
			break;
		}
		cpu_spin_unlock_xrestore(&wq_spin_lock, exceptions);
		/* Unlock can mark this waiter done while it sleeps or yields. */
		if (wqe->rpc_target >= 0)
			wq_wait_rpc_interval(wqe->handle);
		else
			res = thread_ffa_yield();
		exceptions = cpu_spin_lock_xsave(&wq_spin_lock);
		if (res)
			break;
	}
	if (wqe->done)
		res = TEE_SUCCESS;
	SLIST_REMOVE(wq, wqe, wait_queue_elem, link);
	cpu_spin_unlock_xrestore(&wq_spin_lock, exceptions);

	/* An untimed lock can only continue after a wakeup. */
	if (res && !timeout_ms)
		panic("FF-A mutex waiter could not yield");

	return res;
}
#endif

void wq_wake_next(struct wait_queue *wq, bool ffa_wait __maybe_unused,
		  const void *sync_obj, const char *fname, int lineno)
{
	uint32_t old_itr_status;
	struct wait_queue_elem *wqe;
	bool wake_type_assigned = false;
	bool wake_read = false; /* avoid gcc warning */
	uint32_t base = NOTIF_SYNC_VALUE_BASE;
#ifdef CFG_CORE_FFA
	int rpc_target = -1;

	if (ffa_wait) {
		base = NOTIF_FFA_WAIT_BASE;
		rpc_target = thread_ffa_rpc_target();
	}
#endif

	/*
	 * If next type is wait_read wakeup all wqe with wait_read true.
	 * If next type isn't wait_read wakeup only the first wqe which isn't
	 * done.
	 */

	while (true) {
		int handle = -1;

		old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);

		SLIST_FOREACH(wqe, wq, link) {
			if (wqe->cv)
				continue;
			if (wqe->done)
				continue;
			if (!wake_type_assigned) {
				wake_read = wqe->wait_read;
				wake_type_assigned = true;
			}

			if (wqe->wait_read != wake_read)
				continue;

			wqe->done = true;
#ifdef CFG_CORE_FFA
			/* SEND can reach only a waiter on our RPC endpoint. */
			if (ffa_wait && (rpc_target < 0 ||
					 rpc_target != wqe->rpc_target)) {
				if (wake_read)
					continue;
				break;
			}
#endif
			handle = wqe->handle;
			break;
		}

		cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);

		if (handle < 0)
			break;
		do_notif(false, handle, base, 0, "wake ", sync_obj, fname,
			 lineno);
		if (!wake_read)
			break;
	}
}

void wq_promote_condvar(struct wait_queue *wq, struct condvar *cv,
			bool only_one, const void *sync_obj __unused,
			const char *fname, int lineno __maybe_unused)
{
	uint32_t old_itr_status;
	struct wait_queue_elem *wqe;

	if (!cv)
		return;

	old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);

	/*
	 * Find condvar waiter(s) and promote each to an active waiter.
	 * This is a bit unfair to eventual other active waiters as a
	 * condvar waiter is added to the queue when waiting for the
	 * condvar.
	 */
	SLIST_FOREACH(wqe, wq, link) {
		if (wqe->cv == cv) {
			if (fname)
				FMSG("promote thread %u %p %s:%d",
				     wqe->handle, (void *)cv->m, fname, lineno);
			else
				FMSG("promote thread %u %p",
				     wqe->handle, (void *)cv->m);

			wqe->cv = NULL;
			if (only_one)
				break;
		}
	}

	cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);
}

bool wq_have_condvar(struct wait_queue *wq, struct condvar *cv)
{
	uint32_t old_itr_status;
	struct wait_queue_elem *wqe;
	bool rc = false;

	old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);

	SLIST_FOREACH(wqe, wq, link) {
		if (wqe->cv == cv) {
			rc = true;
			break;
		}
	}

	cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);

	return rc;
}

bool wq_is_empty(struct wait_queue *wq)
{
	uint32_t old_itr_status;
	bool ret;

	old_itr_status = cpu_spin_lock_xsave(&wq_spin_lock);

	ret = SLIST_EMPTY(wq);

	cpu_spin_unlock_xrestore(&wq_spin_lock, old_itr_status);

	return ret;
}
