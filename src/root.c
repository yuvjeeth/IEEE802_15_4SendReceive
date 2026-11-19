/*
 * Root node (address 1:254): hands out addresses and collects DATA.
 *
 * Address table: one record per node address 1:1 .. 1:POOL_SIZE.
 *   pending - offered in a JOIN_RESPONSE, waiting for JOIN_ACKNOWLEDGE
 *   active  - the node confirmed and is part of the network
 *   free    - neither; only after an explicit release
 *
 * Requests are handled one at a time by the main loop, so two nodes
 * joining at the same moment always get different addresses.
 */

#include "app.h"

#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(root, LOG_LEVEL_INF);

struct address_record {
	uint16_t address;
	uint16_t parent;
	uint8_t hop_count;
	uint16_t request_sequence;
	bool pending;
	bool active;

	uint8_t device_id[DEVICE_ID_SIZE];
	uint16_t response_seq;       /* same seq is used when the response is re-sent */
	int response_tries;
	int64_t ack_deadline;

	/* DATA statistics */
	bool got_data;
	uint16_t expected_seq;
	uint32_t received;
	uint32_t missing;
};

static struct address_record table[POOL_SIZE];
static int64_t next_report;

/* ---------- Address table ---------- */

static bool in_use(const struct address_record *record)
{
	return record->pending || record->active;
}

/* Lowest free address first, so released addresses are reused. */
static struct address_record *take_free_address(const uint8_t id[DEVICE_ID_SIZE])
{
	for (int i = 0; i < POOL_SIZE; i++) {
		if (!in_use(&table[i])) {
			memset(&table[i], 0, sizeof(table[i]));
			table[i].address = MAKE_ADDRESS(NETWORK_ID, FIRST_NODE + i);
			table[i].pending = true;
			memcpy(table[i].device_id, id, DEVICE_ID_SIZE);
			return &table[i];
		}
	}
	return NULL;
}

static void release_address(struct address_record *record)
{
	record->pending = false;
	record->active = false;
}

static struct address_record *find_by_device(const uint8_t id[DEVICE_ID_SIZE])
{
	for (int i = 0; i < POOL_SIZE; i++) {
		if (in_use(&table[i]) && same_device(table[i].device_id, id)) {
			return &table[i];
		}
	}
	return NULL;
}

static struct address_record *find_by_address(uint16_t address)
{
	int index = (address & 0xFF) - FIRST_NODE;

	if ((address >> 8) != NETWORK_ID || index < 0 || index >= POOL_SIZE ||
	    !in_use(&table[index])) {
		return NULL;
	}
	return &table[index];
}

/* ---------- Joining ---------- */

static void send_join_response(struct address_record *record)
{
	struct message response = {
		.type = MESSAGE_TYPE_JOIN_RESPONSE,
		.source = ROOT_ADDRESS,
		.destination = UNASSIGNED_ADDRESS,
		.seq = record->response_seq,
		.reply_to_seq = record->request_sequence,
		.assigned = record->address,
		.parent = record->parent,
		.hops = record->hop_count,
		.status = JOIN_OK,
	};

	memcpy(response.device_id, record->device_id, DEVICE_ID_SIZE);
	record->response_tries++;
	record->ack_deadline = k_uptime_get() + ACK_TIMEOUT_MS;
	send_to_joining_node(&response);
}

static void send_pool_full(const struct message *request, uint8_t hops)
{
	struct message response = {
		.type = MESSAGE_TYPE_JOIN_RESPONSE,
		.source = ROOT_ADDRESS,
		.destination = UNASSIGNED_ADDRESS,
		.seq = next_seq(),
		.reply_to_seq = request->seq,
		.assigned = UNASSIGNED_ADDRESS,
		.parent = request->parent,
		.hops = hops,
		.status = JOIN_POOL_FULL,
	};

	memcpy(response.device_id, request->device_id, DEVICE_ID_SIZE);
	send_to_joining_node(&response);
}

/* The parent must be us or an active node, otherwise we cannot reach it. */
static bool hops_through(uint16_t parent, uint8_t *hops)
{
	struct address_record *record;

	if (parent == ROOT_ADDRESS) {
		*hops = 1;
		return true;
	}

	record = find_by_address(parent);
	if (record == NULL || !record->active || record->hop_count >= MAX_HOPS) {
		return false;
	}
	*hops = record->hop_count + 1;
	return true;
}

static void on_join_request(const struct message *request)
{
	struct address_record *record;
	uint8_t hops;

	if (!hops_through(request->parent, &hops)) {
		LOG_WRN("JOIN_REQUEST through unknown parent " ADDR_FMT " ignored",
			ADDR_PARTS(request->parent));
		return;
	}

	record = find_by_device(request->device_id);

	/* Same request again (our response was lost): repeat the same answer. */
	if (record != NULL && record->request_sequence == request->seq) {
		LOG_INF("Duplicate JOIN_REQUEST seq=%u: re-sending " ADDR_FMT,
			request->seq, ADDR_PARTS(record->address));
		send_join_response(record);
		return;
	}

	if (record != NULL) {
		LOG_INF("Node " ADDR_FMT " is joining again, keeping its address",
			ADDR_PARTS(record->address));
	} else {
		record = take_free_address(request->device_id);
		if (record == NULL) {
			LOG_WRN("No free addresses left, join refused");
			send_pool_full(request, hops);
			return;
		}
		LOG_INF("Reserved " ADDR_FMT " until JOIN_ACKNOWLEDGE arrives",
			ADDR_PARTS(record->address));
	}

	record->parent = request->parent;
	record->hop_count = hops;
	record->request_sequence = request->seq;
	record->pending = true;
	record->active = false;
	record->response_seq = next_seq();
	record->response_tries = 0;
	record->got_data = false;
	record->received = 0;
	record->missing = 0;

	send_join_response(record);
}

static void make_active(struct address_record *record, const char *reason)
{
	record->pending = false;
	record->active = true;
	LOG_INF("Node " ADDR_FMT " is active (parent " ADDR_FMT ", %u hop(s)) - %s",
		ADDR_PARTS(record->address), ADDR_PARTS(record->parent), record->hop_count,
		reason);
}

static void on_join_acknowledge(const struct message *ack)
{
	struct address_record *record = find_by_device(ack->device_id);

	if (record == NULL || record->address != ack->assigned) {
		LOG_WRN("JOIN_ACKNOWLEDGE for unknown address " ADDR_FMT " ignored",
			ADDR_PARTS(ack->assigned));
	} else if (record->active) {
		LOG_INF("Duplicate JOIN_ACKNOWLEDGE from " ADDR_FMT, ADDR_PARTS(record->address));
	} else {
		make_active(record, "got JOIN_ACKNOWLEDGE");
	}
}

/* Re-sends unanswered responses, and frees the address after the last try. */
static void check_pending(int64_t now)
{
	for (int i = 0; i < POOL_SIZE; i++) {
		struct address_record *record = &table[i];

		if (!record->pending || now < record->ack_deadline) {
			continue;
		}

		if (record->response_tries < RESPONSE_MAX_TRIES) {
			LOG_INF("No JOIN_ACKNOWLEDGE from " ADDR_FMT ", sending response again",
				ADDR_PARTS(record->address));
			send_join_response(record);
		} else {
			LOG_WRN("No JOIN_ACKNOWLEDGE from " ADDR_FMT ", address released",
				ADDR_PARTS(record->address));
			release_address(record);
		}
	}
}

/* ---------- Data collection ---------- */

static void on_data(const struct message *data)
{
	struct address_record *record = find_by_address(data->source);
	int16_t gap;

	if (record == NULL) {
		LOG_WRN("DATA from unknown address " ADDR_FMT " ignored", ADDR_PARTS(data->source));
		return;
	}

	/* A node only sends DATA after it got its address, so this also
	 * confirms a join whose JOIN_ACKNOWLEDGE was lost.
	 */
	if (record->pending) {
		make_active(record, "got DATA (JOIN_ACKNOWLEDGE was lost)");
	}

	if (!record->got_data) {
		record->got_data = true;
		record->expected_seq = data->seq;
	}

	gap = (int16_t)(data->seq - record->expected_seq);
	if (gap < 0) {
		LOG_WRN("Duplicate or late DATA seq=%u from " ADDR_FMT, data->seq,
			ADDR_PARTS(data->source));
		return;
	}
	if (gap > 0) {
		record->missing += gap;
		LOG_WRN("MISSING %d DATA packet(s) from " ADDR_FMT " (seq %u to %u)", gap,
			ADDR_PARTS(data->source), record->expected_seq, data->seq - 1);
	}

	record->received++;
	record->expected_seq = data->seq + 1;
}

static void print_report(void)
{
	int count = 0;

	LOG_INF("========== Root report ==========");
	for (int i = 0; i < POOL_SIZE; i++) {
		struct address_record *record = &table[i];

		if (in_use(record)) {
			LOG_INF(ADDR_FMT " %s parent=" ADDR_FMT " hops=%u received=%u missing=%u",
				ADDR_PARTS(record->address), record->active ? "active " : "pending",
				ADDR_PARTS(record->parent), record->hop_count,
				record->received, record->missing);
			count++;
		}
	}
	if (count == 0) {
		LOG_INF("No nodes yet");
	}
	LOG_INF("=================================");
}

/* ---------- Called from main.c ---------- */

void root_start(void)
{
	set_state_name("ROOT");
	next_report = k_uptime_get() + REPORT_INTERVAL_MS;
	LOG_INF("Root starts with address " ADDR_FMT, ADDR_PARTS(ROOT_ADDRESS));
}

void root_handle(const struct message *msg)
{
	if (msg->destination != ROOT_ADDRESS) {
		return;
	}

	switch (msg->type) {
	case MESSAGE_TYPE_JOIN_REQUEST:
		on_join_request(msg);
		break;
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		on_join_acknowledge(msg);
		break;
	case MESSAGE_TYPE_DATA:
		on_data(msg);
		break;
	default:
		LOG_WRN("%s is not handled by the root", message_name(msg->type));
		break;
	}
}

void root_update(int64_t now)
{
	check_pending(now);

	if (now >= next_report) {
		next_report = now + REPORT_INTERVAL_MS;
		print_report();
	}
}
