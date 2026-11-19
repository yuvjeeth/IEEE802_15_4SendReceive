/*
 * Joining node state machine.
 *
 *   UNREGISTERED -> PROBING -> WAITING_FOR_JOIN_RESPONSE -> REGISTERED
 *        ^                               |
 *        +------- join refused, or no response after JOIN_MAX_TRIES
 *
 * Each state has one timer ("deadline"); node_update() acts when it runs out.
 */

#include "app.h"

#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(node, LOG_LEVEL_INF);

/* A registered neighbour that answered our probe. */
struct candidate {
	uint16_t address;
	uint8_t hops;
	int8_t rssi;
};

static enum node_state state;
static int64_t deadline;

static uint16_t probe_seq;
static int64_t heartbeat_wait_end;
static struct candidate candidates[MAX_CANDIDATES];
static int candidate_count;

static struct message join_request;   /* kept so it can be re-sent unchanged */
static int join_tries;

static uint16_t data_seq;
static int responses_dropped;         /* test option only */

static const char *state_names[] = {
	[NODE_UNREGISTERED] = "UNREGISTERED",
	[NODE_PROBING] = "PROBING",
	[NODE_WAITING_FOR_JOIN_RESPONSE] = "WAITING_FOR_JOIN_RESPONSE",
	[NODE_REGISTERED] = "REGISTERED",
};

static void change_state(enum node_state new_state, int64_t new_deadline)
{
	if (new_state != state) {
		LOG_INF("State %s -> %s", state_names[state], state_names[new_state]);
	}
	state = new_state;
	deadline = new_deadline;
	set_state_name(state_names[state]);
}

static void start_over(int64_t now)
{
	leave_network();
	change_state(NODE_UNREGISTERED, now + RETRY_DELAY_MS);
}

/* ---------- Probing ---------- */

static void send_probe(int64_t now)
{
	struct message probe = {
		.type = MESSAGE_TYPE_PROBE,
		.source = UNASSIGNED_ADDRESS,
		.destination = BROADCAST_ADDRESS,
		.seq = next_seq(),
	};

	memcpy(probe.device_id, my_device_id(), DEVICE_ID_SIZE);
	probe_seq = probe.seq;
	candidate_count = 0;
	heartbeat_wait_end = now + HEARTBEAT_WAIT_MS;
	deadline = now + PROBE_INTERVAL_MS;

	send_broadcast(&probe);
}

static bool is_eligible(const struct message *heartbeat)
{
	/* Must answer our latest probe, not someone else's or an older one. */
	if (!same_device(heartbeat->device_id, my_device_id()) ||
	    heartbeat->reply_to_seq != probe_seq) {
		return false;
	}
	if ((heartbeat->source >> 8) != NETWORK_ID || heartbeat->hops >= MAX_HOPS) {
		return false;
	}
	if (IS_ENABLED(CONFIG_APP_TEST_IGNORE_ROOT_HEARTBEATS) &&
	    heartbeat->source == ROOT_ADDRESS) {
		LOG_INF("TEST: ignoring the root so we join through another node");
		return false;
	}
	return true;
}

/* The link is only as good as its weaker direction. */
static int8_t link_rssi(int8_t probe_rssi, int8_t heartbeat_rssi)
{
	if (probe_rssi == NO_RSSI) {
		return heartbeat_rssi;
	}
	if (heartbeat_rssi == NO_RSSI) {
		return probe_rssi;
	}
	return MIN(probe_rssi, heartbeat_rssi);
}

static void save_candidate(const struct message *heartbeat, int8_t heartbeat_rssi)
{
	struct candidate candidate = {
		.address = heartbeat->source,
		.hops = heartbeat->hops,
		.rssi = link_rssi(heartbeat->rssi, heartbeat_rssi),
	};

	if (!is_eligible(heartbeat)) {
		return;
	}

	for (int i = 0; i < candidate_count; i++) {
		if (candidates[i].address == candidate.address) {
			candidates[i] = candidate;
			return;
		}
	}
	if (candidate_count < MAX_CANDIDATES) {
		candidates[candidate_count++] = candidate;
	}
}

/*
 * Parent selection:
 *   1. fewest hops to the root
 *   2. strongest signal
 *   3. lowest address
 */
static bool is_better(const struct candidate *a, const struct candidate *b)
{
	if (a->hops != b->hops) {
		return a->hops < b->hops;
	}
	if (a->rssi != b->rssi && a->rssi != NO_RSSI && b->rssi != NO_RSSI) {
		return a->rssi > b->rssi;
	}
	return a->address < b->address;
}

static const struct candidate *choose_parent(void)
{
	const struct candidate *best = NULL;

	for (int i = 0; i < candidate_count; i++) {
		if (best == NULL || is_better(&candidates[i], best)) {
			best = &candidates[i];
		}
	}
	return best;
}

/* ---------- Joining ---------- */

static void send_join_request(int64_t now)
{
	join_tries++;
	deadline = now + JOIN_TIMEOUT_MS;
	send_to_neighbor(&join_request, join_request.parent);
}

static void start_join(const struct candidate *chosen, int64_t now)
{
	LOG_INF("Chose parent " ADDR_FMT " (hops %u, rssi %d) out of %d candidate(s)",
		ADDR_PARTS(chosen->address), chosen->hops, chosen->rssi, candidate_count);

	join_request = (struct message){
		.type = MESSAGE_TYPE_JOIN_REQUEST,
		.source = UNASSIGNED_ADDRESS,
		.destination = ROOT_ADDRESS,
		.seq = next_seq(),
		.parent = chosen->address,
		.hops = chosen->hops + 1,
	};
	memcpy(join_request.device_id, my_device_id(), DEVICE_ID_SIZE);
	join_tries = 0;

	change_state(NODE_WAITING_FOR_JOIN_RESPONSE, now);
	send_join_request(now);
}

static void send_join_acknowledge(void)
{
	struct message ack = {
		.type = MESSAGE_TYPE_JOIN_ACKNOWLEDGE,
		.source = my_address(),
		.destination = ROOT_ADDRESS,
		.seq = next_seq(),
		.assigned = my_address(),
		.parent = my_parent(),
	};

	memcpy(ack.device_id, my_device_id(), DEVICE_ID_SIZE);
	send_to_parent(&ack);
}

static void on_join_response(const struct message *response)
{
	int64_t now = k_uptime_get();

	/* The root sent it again because our acknowledgement was lost. */
	if (state == NODE_REGISTERED && response->assigned == my_address()) {
		LOG_INF("Duplicate JOIN_RESPONSE: sending JOIN_ACKNOWLEDGE again");
		send_join_acknowledge();
		return;
	}

	if (state != NODE_WAITING_FOR_JOIN_RESPONSE || response->reply_to_seq != join_request.seq) {
		LOG_INF("Old JOIN_RESPONSE ignored");
		return;
	}

	if (responses_dropped < CONFIG_APP_TEST_DROP_JOIN_RESPONSES) {
		responses_dropped++;
		LOG_INF("TEST: dropping JOIN_RESPONSE (%d of %d)", responses_dropped,
			CONFIG_APP_TEST_DROP_JOIN_RESPONSES);
		return;
	}

	if (response->status != JOIN_OK) {
		LOG_WRN("Root refused the join (status %u)", response->status);
		start_over(now);
		return;
	}

	if (join_network(response->assigned, response->parent, response->hops) != 0) {
		LOG_ERR("Could not use address " ADDR_FMT, ADDR_PARTS(response->assigned));
		start_over(now);
		return;
	}

	LOG_INF("Joined as " ADDR_FMT " with parent " ADDR_FMT ", %u hop(s) from root",
		ADDR_PARTS(response->assigned), ADDR_PARTS(response->parent), response->hops);
	change_state(NODE_REGISTERED, now + DATA_INTERVAL_MS);
	send_join_acknowledge();
}

/* ---------- Registered ---------- */

static void send_data(void)
{
	data_seq++;

	struct message data = {
		.type = MESSAGE_TYPE_DATA,
		.source = my_address(),
		.destination = ROOT_ADDRESS,
		.seq = data_seq,
		.value = data_seq,    /* the "sensor reading" is a counter */
	};

	send_to_parent(&data);
}

/* Passes on a message that is meant for someone else. */
static void relay(const struct message *msg)
{
	if (!is_registered()) {
		return;
	}

	if (msg->type == MESSAGE_TYPE_JOIN_RESPONSE) {
		send_to_joining_node(msg);
	} else if (msg->destination == ROOT_ADDRESS) {
		send_to_parent(msg);
	}
}

/* ---------- Called from main.c ---------- */

void node_start(void)
{
	change_state(NODE_UNREGISTERED, k_uptime_get());
}

void node_handle(const struct message *msg, const struct frame *frame)
{
	switch (msg->type) {
	case MESSAGE_TYPE_HEARTBEAT:
		if (state == NODE_PROBING) {
			save_candidate(msg, frame->rssi);
		}
		break;

	case MESSAGE_TYPE_JOIN_RESPONSE:
		if (same_device(msg->device_id, my_device_id())) {
			on_join_response(msg);
		} else {
			relay(msg);
		}
		break;

	case MESSAGE_TYPE_JOIN_REQUEST:
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
	case MESSAGE_TYPE_DATA:
		relay(msg);
		break;

	default:
		LOG_WRN("%s is not handled by nodes", message_name(msg->type));
		break;
	}
}

void node_update(int64_t now)
{
	const struct candidate *chosen;

	switch (state) {
	case NODE_UNREGISTERED:
		if (now >= deadline) {
			change_state(NODE_PROBING, now);
			send_probe(now);
		}
		break;

	case NODE_PROBING:
		chosen = (now >= heartbeat_wait_end) ? choose_parent() : NULL;
		if (chosen != NULL) {
			start_join(chosen, now);
		} else if (now >= deadline) {
			send_probe(now);   /* no usable heartbeat yet */
		}
		break;

	case NODE_WAITING_FOR_JOIN_RESPONSE:
		if (now < deadline) {
			break;
		}
		if (join_tries < JOIN_MAX_TRIES) {
			LOG_INF("No JOIN_RESPONSE, sending JOIN_REQUEST seq=%u again", join_request.seq);
			send_join_request(now);
		} else {
			LOG_WRN("Join failed after %d tries, starting over", join_tries);
			start_over(now);
		}
		break;

	case NODE_REGISTERED:
		if (now >= deadline) {
			deadline = now + DATA_INTERVAL_MS;
			send_data();
		}
		break;
	}
}
