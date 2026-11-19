/*
 * OzturkLab nRF52840 - IEEE 802.15.4 data collection tree
 *
 * The root (address 1:254) gives addresses to nodes that join with
 *   PROBE -> HEARTBEAT -> JOIN_REQUEST -> JOIN_RESPONSE -> JOIN_ACKNOWLEDGE
 * and then collects a DATA message from every node each second.
 *
 * Received frames are queued by the radio. The main loop below takes
 * them one at a time and runs the timers, so all protocol work happens
 * in this one thread.
 */

#include "app.h"

#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

static void handle_frame(const struct frame *frame)
{
	struct message msg;
	const char *error;

	if (!unpack_message(frame->data, frame->length, &msg, &error)) {
		LOG_WRN("Invalid packet ignored: %s (%d bytes)", error, (int)frame->length);
		return;
	}

	on_message_received(&msg, frame);

	if (msg.type == MESSAGE_TYPE_PROBE) {
		reply_to_probe(&msg, frame);
	} else if (IS_ROOT) {
		root_handle(&msg);
	} else {
		node_handle(&msg, frame);
	}
}

/* Test option: every 5 s broadcast a packet with a bad signature or version. */
static void send_invalid_packet(void)
{
	static bool bad_version;
	struct message probe = { .type = MESSAGE_TYPE_PROBE };
	struct mac_address everyone = short_mac(BROADCAST_ADDRESS);
	uint8_t buffer[MAX_MESSAGE_SIZE];
	int length = pack_message(&probe, buffer);

	bad_version = !bad_version;
	if (bad_version) {
		buffer[2] = PROTOCOL_VERSION + 1;
	} else {
		buffer[0] = 'X';
	}

	LOG_INF("TEST: sending a packet with a bad %s", bad_version ? "version" : "signature");
	radio_send(&everyone, buffer, length);
}

int main(void)
{
	static struct frame frame;
	int64_t next_invalid_packet = 5000;

	LOG_INF("IEEE 802.15.4 data collection tree - %s", IS_ROOT ? "ROOT" : "NODE");

	if (radio_start() != 0 || network_start() != 0) {
		LOG_ERR("Startup failed");
		return -1;
	}

	if (IS_ROOT) {
		root_start();
	} else {
		node_start();
	}

	while (1) {
		if (radio_receive(&frame, LOOP_PERIOD_MS)) {
			handle_frame(&frame);
		}

		int64_t now = k_uptime_get();

		if (IS_ROOT) {
			root_update(now);
		} else {
			node_update(now);
		}

		if (IS_ENABLED(CONFIG_APP_TEST_SEND_INVALID_PACKETS) && now >= next_invalid_packet) {
			next_invalid_packet = now + 5000;
			send_invalid_packet();
		}
	}

	return 0;
}
