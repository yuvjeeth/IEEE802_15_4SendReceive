/*
 * Shared definitions for the IEEE 802.15.4 data collection tree.
 *
 * Each .c file handles one concern:
 *   main.c     startup and the main loop
 *   radio.c    IEEE 802.15.4 radio: setup, send, receive
 *   message.c  message format: packing, unpacking, printing
 *   network.c  this node's place in the tree, routing, heartbeats
 *   node.c     joining node state machine
 *   root.c     root: address assignment and data collection
 */

#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/* ---------- Radio settings ---------- */

#define CHANNEL         15
#define PAN_ID          0x1234
#define TX_POWER_DBM    0

/* Built as root with: west build -- -DEXTRA_CONF_FILE=root.conf */
#define IS_ROOT         IS_ENABLED(CONFIG_APP_ROOT_NODE)

/* ---------- Addresses (network:node) ---------- */

#define MAKE_ADDRESS(network, node) \
	((uint16_t)((((network) & 0xFF) << 8) | ((node) & 0xFF)))

#define NETWORK_ID          1
#define ROOT_ADDRESS        MAKE_ADDRESS(NETWORK_ID, 254)
#define BROADCAST_ADDRESS   0xFFFF
#define UNASSIGNED_ADDRESS  0xFFFE
#define FIRST_NODE          1
#define LAST_NODE           253

/* Prints an address as "network:node": LOG_INF("at " ADDR_FMT, ADDR_PARTS(a)) */
#define ADDR_FMT            "%u:%u"
#define ADDR_PARTS(address) ((address) >> 8), ((address) & 0xFF)

/* ---------- Timing and limits ---------- */

#define PROBE_INTERVAL_MS    1000   /* joining node re-sends PROBE */
#define HEARTBEAT_WAIT_MS    300    /* time to collect heartbeats after a probe */
#define JOIN_TIMEOUT_MS      1000   /* wait for JOIN_RESPONSE */
#define JOIN_MAX_TRIES       3
#define RETRY_DELAY_MS       2000   /* pause before probing again after a failed join */
#define DATA_INTERVAL_MS     1000
#define ACK_TIMEOUT_MS       1000   /* root waits for JOIN_ACKNOWLEDGE */
#define RESPONSE_MAX_TRIES   3
#define REPORT_INTERVAL_MS   10000  /* root prints its node table */
#define MAX_HOPS             8
#define MAX_CANDIDATES       8
#define MAX_ROUTES           16
#define POOL_SIZE            CONFIG_APP_ROOT_ADDRESS_POOL_SIZE
#define LOOP_PERIOD_MS       20

#define NO_RSSI              127    /* radio did not report a value */

/* ---------- Messages ---------- */

#define MESSAGE_TYPE_PROBE             1
#define MESSAGE_TYPE_HEARTBEAT         2
#define MESSAGE_TYPE_JOIN_REQUEST      3
#define MESSAGE_TYPE_JOIN_RESPONSE     4
#define MESSAGE_TYPE_JOIN_ACKNOWLEDGE  5
#define MESSAGE_TYPE_DATA              6
#define MESSAGE_TYPE_NETIDREQ          7
#define MESSAGE_TYPE_NETIDRESP         8

#define JOIN_OK         0
#define JOIN_POOL_FULL  1

#define PROTOCOL_VERSION  2
#define DEVICE_ID_SIZE    8    /* factory EUI-64, identifies a node before it has an address */
#define MAX_MESSAGE_SIZE  32

/* Byte layout of each message type is in docs/PROTOCOL.md. */
struct message {
	uint8_t type;
	uint16_t source;
	uint16_t destination;
	uint16_t seq;

	/* Used only by some message types */
	uint8_t device_id[DEVICE_ID_SIZE];  /* the joining node */
	uint16_t parent;
	uint16_t assigned;
	uint8_t hops;                       /* distance from the root */
	int8_t rssi;                        /* HEARTBEAT: signal of the probe answered */
	uint8_t status;                     /* JOIN_RESPONSE: JOIN_OK or JOIN_POOL_FULL */
	uint16_t reply_to_seq;              /* seq of the PROBE or JOIN_REQUEST answered */
	uint16_t value;                     /* DATA */
};

/* ---------- Radio frames ---------- */

/* MAC address: 2-byte short or 8-byte extended, stored big endian. */
struct mac_address {
	uint8_t length;
	uint8_t bytes[8];
};

struct frame {
	uint8_t data[127];
	size_t length;
	struct mac_address sender;
	int8_t rssi;
};

/* ---------- Node states ---------- */

enum node_state {
	NODE_UNREGISTERED,
	NODE_PROBING,
	NODE_WAITING_FOR_JOIN_RESPONSE,
	NODE_REGISTERED,
};

/* ---------- radio.c ---------- */

int radio_start(void);
int radio_get_device_id(uint8_t id[DEVICE_ID_SIZE]);
int radio_set_address(uint16_t address);
int radio_clear_address(void);
int radio_send(const struct mac_address *to, const uint8_t *data, size_t length);
bool radio_receive(struct frame *frame, int timeout_ms);
struct mac_address short_mac(uint16_t address);
struct mac_address long_mac(const uint8_t id[DEVICE_ID_SIZE]);

/* ---------- message.c ---------- */

int pack_message(const struct message *msg, uint8_t buffer[MAX_MESSAGE_SIZE]);
bool unpack_message(const uint8_t *buffer, size_t length, struct message *msg,
		    const char **error);
const char *message_name(uint8_t type);
void log_message(const char *direction, const struct message *msg, int8_t rssi,
		 const char *state);
bool same_device(const uint8_t a[DEVICE_ID_SIZE], const uint8_t b[DEVICE_ID_SIZE]);

/* ---------- network.c ---------- */

int network_start(void);
const uint8_t *my_device_id(void);
uint16_t my_address(void);
uint16_t my_parent(void);
uint8_t my_hops(void);
bool is_registered(void);
int join_network(uint16_t address, uint16_t parent, uint8_t hops);
void leave_network(void);
void set_state_name(const char *name);
uint16_t next_seq(void);

void on_message_received(const struct message *msg, const struct frame *frame);
void reply_to_probe(const struct message *probe, const struct frame *frame);
int send_to_neighbor(const struct message *msg, uint16_t neighbor);
int send_broadcast(const struct message *msg);
int send_to_parent(const struct message *msg);
int send_to_joining_node(const struct message *msg);

/* ---------- node.c ---------- */

void node_start(void);
void node_handle(const struct message *msg, const struct frame *frame);
void node_update(int64_t now);

/* ---------- root.c ---------- */

void root_start(void);
void root_handle(const struct message *msg);
void root_update(int64_t now);

#endif /* APP_H */
