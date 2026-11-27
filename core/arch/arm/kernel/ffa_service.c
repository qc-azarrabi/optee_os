// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <assert.h>
#include <ffa.h>
#include <kernel/ffa_service.h>
#include <kernel/spinlock.h>
#include <kernel/thread_private.h>
#include <kernel/thread_spmc.h>
#include <string.h>
#include <util.h>

#define PARTITION_INFO_WORDS	3U
#define PARTITION_INFO_SIZE	(PARTITION_INFO_WORDS * sizeof(uint64_t))
#define PARTITION_INFO_PER_CALL	(15U / PARTITION_INFO_WORDS)

static bool uuid_is_nil(const uint32_t uuid[4])
{
	return !(uuid[0] | uuid[1] | uuid[2] | uuid[3]);
}

static uint64_t uuid_pair(const uint32_t uuid[2])
{
	return uuid[0] | (uint64_t)uuid[1] << 32;
}

/* Register discovery leaves RX/TX buffers available for memory operations. */
TEE_Result ffa_service_discover(const uint32_t uuid[4],
				struct ffa_service_partition *partitions,
				size_t *count)
{
	size_t capacity = 0;
	size_t start = 0;
	size_t total = 0;
	uint16_t tag = 0;

	if (!uuid || uuid_is_nil(uuid) || !count || (!partitions && *count))
		return TEE_ERROR_BAD_PARAMETERS;
	capacity = *count;
	*count = 0;
	if (thread_spmc_get_ffa_version() < FFA_VERSION_1_2)
		return TEE_ERROR_NOT_SUPPORTED;

	do {
		struct thread_smc_1_2_regs args = {
			.a0 = FFA_PARTITION_INFO_GET_REGS,
			.a1 = uuid_pair(uuid),
			.a2 = uuid_pair(uuid + 2),
			.a3 = start | (uint32_t)tag << 16,
		};
		size_t last = 0;
		size_t current = 0;
		size_t n = 0;

		thread_smccc_1_2(&args);
		if (args.a0 == FFA_ERROR) {
			switch ((int32_t)args.a2) {
			case FFA_NOT_SUPPORTED:
				return TEE_ERROR_NOT_SUPPORTED;
			case FFA_INVALID_PARAMETERS:
				if (start)
					return TEE_ERROR_BUSY;
				return TEE_ERROR_ITEM_NOT_FOUND;
			case FFA_BUSY:
			case FFA_RETRY:
				return TEE_ERROR_BUSY;
			default:
				return TEE_ERROR_GENERIC;
			}
		}
		if (args.a0 != FFA_SUCCESS_64 ||
		    args.a2 >> 48 != PARTITION_INFO_SIZE)
			return TEE_ERROR_BAD_FORMAT;
		last = args.a2 & UINT16_MAX;
		current = (args.a2 >> 16) & UINT16_MAX;
		if (current < start || current > last ||
		    current - start >= PARTITION_INFO_PER_CALL)
			return TEE_ERROR_BAD_FORMAT;
		if (!start) {
			total = last + 1;
			tag = (args.a2 >> 32) & UINT16_MAX;
			if (capacity < total) {
				*count = total;
				return TEE_ERROR_SHORT_BUFFER;
			}
		} else if (last + 1 != total ||
			   tag != ((args.a2 >> 32) & UINT16_MAX)) {
			return TEE_ERROR_BUSY;
		}
		for (n = start; n <= current; n++) {
			uint64_t entry =
				args.a[3 + (n - start) * PARTITION_INFO_WORDS];

			partitions[n] = (struct ffa_service_partition){
				.id = entry & UINT16_MAX,
				.execution_context = (entry >> 16) & UINT16_MAX,
				.properties = entry >> 32,
			};
		}
		start = current + 1;
	} while (start < total);

	*count = total;
	return TEE_SUCCESS;
}

void ffa_service_call(uint16_t destination, const uint32_t uuid[4],
		      struct thread_smc_1_2_regs *args)
{
	args->a0 = FFA_MSG_SEND_DIRECT_REQ2;
	args->a1 = (uint32_t)thread_spmc_get_endpoint_id() << 16 | destination;
	args->a2 = uuid_pair(uuid);
	args->a3 = uuid_pair(uuid + 2);
	thread_smccc_1_2(args);
}

static void resume_direct_request(struct thread_smc_1_2_regs *args)
{
	bool busy = false;

	while (args->a0 == FFA_MSG_YIELD || args->a0 == FFA_INTERRUPT) {
		struct thread_smc_1_2_regs run = {
			.a0 = FFA_RUN,
			.a1 = (uint32_t)args->a1,
		};

		/* Yield our own context and keep the child's RUN target. */
		if ((busy || args->a0 == FFA_MSG_YIELD) && thread_ffa_yield())
			return;

		thread_smccc_1_2(&run);
		busy = run.a0 == FFA_ERROR && (int32_t)run.a2 == FFA_BUSY;
		if (busy)
			continue;

		/* A rejected RUN alone does not terminate the original call. */
		switch (run.a0) {
		case FFA_ERROR:
			if ((int32_t)run.a2 != FFA_ABORTED)
				return;
			break;
		case FFA_MSG_YIELD:
		case FFA_INTERRUPT:
		case FFA_MSG_SEND_DIRECT_RESP2:
			break;
		default:
			return;
		}
		*args = run;
	}
}

void ffa_service_call_sync(uint16_t destination, const uint32_t uuid[4],
			   struct thread_smc_1_2_regs *args)
{
	uint32_t exceptions = 0;
	int rc = FFA_OK;

	assert_have_no_spinlock();
	rc = thread_ffa_check_yield();
	if (rc) {
		*args = (struct thread_smc_1_2_regs){
			.a0 = FFA_ERROR, .a2 = rc,
		};
		return;
	}

	/* A foreign interrupt must not migrate a thread with a pending RUN. */
	exceptions = thread_mask_exceptions(THREAD_EXCP_FOREIGN_INTR);
	ffa_service_call(destination, uuid, args);
	resume_direct_request(args);
	thread_unmask_exceptions(exceptions);
}

#ifdef CFG_FFA_SERVICE
void ffa_service_handle_request(struct thread_smc_1_2_regs *args)
{
	const struct ffa_service *service = NULL;
	uint32_t uuid[4] = {
		low32_from_64(args->a2), high32_from_64(args->a2),
		low32_from_64(args->a3), high32_from_64(args->a3),
	};
	uint32_t source_destination = args->a1;

	assert(args->a0 == FFA_MSG_SEND_DIRECT_REQ2);
	thread_check_canaries();
	if (!uuid_is_nil(uuid)) {
		SCATTERED_ARRAY_FOREACH(service, ffa_services,
					struct ffa_service) {
			if (memcmp(service->uuid, uuid, sizeof(uuid)))
				continue;
			service->direct_req(FFA_SRC(source_destination),
					    args->a + 4);
			args->a0 = FFA_MSG_SEND_DIRECT_RESP2;
			args->a1 = (uint32_t)FFA_DST(source_destination) << 16 |
				   FFA_SRC(source_destination);
			args->a2 = 0;
			args->a3 = 0;
			return;
		}
	}

	/* An unhandled service completes without side effects or payload. */
	*args = (struct thread_smc_1_2_regs){
		.a0 = FFA_MSG_SEND_DIRECT_RESP2,
		.a1 = (uint32_t)FFA_DST(source_destination) << 16 |
		      FFA_SRC(source_destination),
	};
}
#endif /* CFG_FFA_SERVICE */
