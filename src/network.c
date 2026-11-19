/*
 * This node's place in the tree, and how messages move through it.
 *
 * Going up: any message for the root is sent to our parent.
 * Going down: only JOIN_RESPONSE travels down. It is sent toward the
 * joining node's chosen parent, which then hands it to the joining node
 * using the node's device ID as the MAC address.
 *
 * To know which neighbour leads down to a node, we remember the
 * neighbour each upward message from that node arrived from.
 */

#include "app.h"

#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(network, LOG_LEVEL_INF);

struct route {
	uint16_t destination;
	uint16_t next_hop;
	bool used;
};

static uint8_t device_id[DEVICE_ID_SIZE];
static uint16_t address = UNASSIGNED_ADDRESS;
static uint16_t parent = UNASSIGNED_ADDRESS;
static uint8_t hops;
static bool registered;
static uint16_t seq;
static const char *state_name = "-";

static struct route routes[MAX_ROUTES];
static int oldest_route;   /* next slot to overwrite when the table is full */

/* ---------- Routes ---------- */

static void forget_routes(void)
{
	memset(routes, 0, sizeof(routes));
	oldest_route = 0;
}

static void remember_route(uint16_t destination, uint16_t next_hop)
{
	for (int i = 0; i < MAX_ROUTES; i++) {
		if (routes[i].used && routes[i].destination == destination) {
			routes[i].next_hop = next_hop;
			return;
		}
	}

	routes[oldest_route] = (struct route){ destination, next_hop, true };
	oldest_route = (oldest_route + 1) % MAX_ROUTES;
}

static bool find_route(uint16_t destination, uint16_t *next_hop)
{
	for (int i = 0; i < MAX_ROUTES; i++) {
		if (routes[i].used && routes[i].destination == destination) {
			*next_hop = routes[i].next_hop;
			return true;
		}
	}
	return false;
}

/* ---------- Sending ---------- */

static int send_message(const struct message *msg, const struct mac_address *to)
{
	uint8_t buffer[MAX_MESSAGE_SIZE];
	int length = pack_message(msg, buffer);
	bool mine = msg->source == address || same_device(msg->device_id, device_id);

	if (length < 0) {
		LOG_ERR("Cannot pack message type %u", msg->type);
		return -1;
	}

	/* "TX" for our own messages, "FWD" for ones we relay. */
	log_message(mine ? "TX " : "FWD", msg, NO_RSSI, state_name);
	return radio_send(to, buffer, length);
}

int send_to_neighbor(const struct message *msg, uint16_t neighbor)
{
	struct mac_address to = short_mac(neighbor);

	return send_message(msg, &to);
}

int send_broadcast(const struct message *msg)
{
	return send_to_neighbor(msg, BROADCAST_ADDRESS);
}

int send_to_parent(const struct message *msg)
{
	if (!registered || address == ROOT_ADDRESS) {
		return -1;
	}
	return send_to_neighbor(msg, parent);
}

int send_to_joining_node(const struct message *msg)
{
	uint16_t next_hop;

	/* We are the chosen parent: deliver straight to the joining node. */
	if (msg->parent == address) {
		struct mac_address to = long_mac(msg->device_id);

		return send_message(msg, &to);
	}

	if (!find_route(msg->parent, &next_hop)) {
		LOG_WRN("No route to " ADDR_FMT ", %s dropped", ADDR_PARTS(msg->parent),
			message_name(msg->type));
		return -1;
	}
	return send_to_neighbor(msg, next_hop);
}

/* ---------- Receiving ---------- */

void on_message_received(const struct message *msg, const struct frame *frame)
{
	bool going_up = msg->destination == ROOT_ADDRESS;
	bool from_registered = msg->source != UNASSIGNED_ADDRESS;

	log_message("RX ", msg, frame->rssi, state_name);

	if (registered && going_up && from_registered && frame->sender.length == 2) {
		remember_route(msg->source, sys_get_be16(frame->sender.bytes));
	}
}

void reply_to_probe(const struct message *probe, const struct frame *frame)
{
	struct message heartbeat = {
		.type = MESSAGE_TYPE_HEARTBEAT,
		.source = address,
		.destination = UNASSIGNED_ADDRESS,
		.seq = next_seq(),
		.reply_to_seq = probe->seq,
		.parent = parent,
		.hops = hops,
		.rssi = frame->rssi,
	};

	if (!registered) {
		return;
	}

	memcpy(heartbeat.device_id, probe->device_id, DEVICE_ID_SIZE);

	/* Reply only to the node that probed, so the MAC layer acknowledges it. */
	if (frame->sender.length == 8) {
		send_message(&heartbeat, &frame->sender);
	} else {
		send_broadcast(&heartbeat);
	}
}

/* ---------- This node ---------- */

int network_start(void)
{
	int error = radio_get_device_id(device_id);

	if (error) {
		LOG_ERR("Cannot read device ID: %d", error);
		return error;
	}

	if (IS_ROOT) {
		return join_network(ROOT_ADDRESS, ROOT_ADDRESS, 0);
	}
	return 0;
}

int join_network(uint16_t new_address, uint16_t new_parent, uint8_t new_hops)
{
	int error = radio_set_address(new_address);

	if (error) {
		return error;
	}

	address = new_address;
	parent = new_parent;
	hops = new_hops;
	registered = true;
	forget_routes();
	return 0;
}

void leave_network(void)
{
	if (registered) {
		radio_clear_address();
	}

	address = UNASSIGNED_ADDRESS;
	parent = UNASSIGNED_ADDRESS;
	hops = 0;
	registered = false;
	forget_routes();
}

const uint8_t *my_device_id(void)
{
	return device_id;
}

uint16_t my_address(void)
{
	return address;
}

uint16_t my_parent(void)
{
	return parent;
}

uint8_t my_hops(void)
{
	return hops;
}

bool is_registered(void)
{
	return registered;
}

void set_state_name(const char *name)
{
	state_name = name;
}

uint16_t next_seq(void)
{
	return ++seq;
}
