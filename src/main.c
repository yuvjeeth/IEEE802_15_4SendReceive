/*
 * OzturkLab nRF52840
 *
 * IEEE 802.15.4 data-collection tree (multi-cluster)
 * COMPE 662 - dynamic address assignment and tree formation
 *
 * One source file, two images:
 *
 *      ROLE_ROOT   fixed address 1:254, cluster head of network 1,
 *                  hands out network IDs, collects data
 *      ROLE_NODE   starts unregistered, joins the tree, sends sensor data
 *
 * Join protocol:
 *
 *      PROBE -> HEARTBEAT -> JOIN_REQUEST -> JOIN_RESPONSE -> JOIN_ACKNOWLEDGE
 *
 * Clusters:
 *   - A cluster head (the root, or a node with address N:254) gives
 *     addresses N:1..N:253 to nodes that join it directly.
 *   - A plain member that receives a JOIN_REQUEST asks the root for a new
 *     network ID (NETIDREQ / NETIDRESP).  It then becomes a ROUTER and
 *     the joining node becomes CLUSTERHEAD of the new network (N:254).
 *
 * Channel : 14
 * PAN ID  : 0x1234
 *
 * Zephyr / NCS:
 *      nRF Connect SDK 3.4.0
 *      Zephyr 4.4.0
 *
 * Application uses AF_PACKET + SOCK_DGRAM for TX and a net_context
 * packet callback for RX (needed for per-frame RSSI).
 *
 * ---------------------------------------------------------------
 * ADDRESSING ASSUMPTION (documented as required by the assignment)
 * ---------------------------------------------------------------
 * The 16-bit network:node address lives in the application header.
 * Every frame is sent with MAC destination 0xFFFF (broadcast) and the
 * application header carries the real per-hop addressing
 * (link_source / link_destination).  Nodes drop frames that are not
 * addressed to them at the application layer.  This means the join
 * protocol does not depend on the radio's hardware address filter
 * (an unregistered node has no address to filter on).
 *
 * When APPLY_MAC_SHORT_ADDRESS is 1 the node additionally writes its
 * assigned address into the IEEE 802.15.4 short address after joining,
 * so the MAC source address of its frames equals the assigned
 * address.  If SET_SHORT_ADDR fails on your build the protocol still
 * works (a warning is printed).
 * ---------------------------------------------------------------
 *
 * Packet format (23 bytes, little endian multi-byte fields):
 *
 *   Off Size Field
 *    0   2   Signature "OZ"
 *    2   1   Protocol version
 *    3   1   Message type
 *    4   2   Source address       (originator of the message)
 *    6   2   Destination address  (final application destination)
 *    8   2   Link source          (node that transmitted this hop)
 *   10   2   Link destination     (next hop; 0xFFFE = joining node)
 *   12   2   Parent address       (selected / current parent)
 *   14   2   Assigned address     (address supplied by the cluster head,
 *                                  NETIDRESP: new cluster head N:254)
 *   16   1   Hop count            (distance from the root)
 *   17   2   Sequence number
 *   19   2   Node UID             (identifies a joining node)
 *   21   2   Value                (HEARTBEAT: RSSI of the message it
 *                                  answers, JOIN_RESPONSE: status,
 *                                  DATA: sensor value)
 *
 * HEARTBEAT has two uses:
 *   - reply to a PROBE   (link destination 0xFFFE, UID = prober's UID)
 *   - parent check       (link destination = parent or child).  Every
 *     5 s a child sends one to its parent and the parent answers.  A
 *     child whose last PARENT_LOSS_LIMIT checks went unanswered
 *     declares its parent lost and rejoins.
 *
 * JOIN_RESPONSE / NETIDRESP status values:
 *   0  OK               address (or network ID) assigned
 *   1  POOL_EXHAUSTED   join failure, no free address / network ID
 *   2  NOT_REGISTERED   sent by a cluster head in reply to DATA from an address
 *                       it does not hold for that UID (released after a
 *                       lost JOIN_ACKNOWLEDGE, or root rebooted).  The
 *                       node goes back to UNREGISTERED and rejoins.
 *                       destination = stale address, node_uid = its UID.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/ieee802154.h>
#include <zephyr/net/ieee802154_mgmt.h>

#include <zephyr/net/socket.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_context.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/ieee802154_pkt.h>

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/byteorder.h>

#include <errno.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/sys/printk.h>

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);


/* =========================================================
 * USER CONFIGURATION
 * ========================================================= */

#define ROLE_ROOT         1
#define ROLE_NODE         2

/* Change NODE_ROLE when compiling a different image. */
#define NODE_ROLE         ROLE_NODE

#define IS_ROOT           (NODE_ROLE == ROLE_ROOT)

/* Write the assigned address into the 802.15.4 short address after
 * joining (see ADDRESSING ASSUMPTION above). */
#define APPLY_MAC_SHORT_ADDRESS   1

/* ---- Test hooks (set to 1 for one image at a time) ---------------
 * TEST_DROP_FIRST_JOIN_RESPONSE  root : first JOIN_RESPONSE is not sent
 *                                (Test 4 lost response / Test 5 duplicate)
 * TEST_DROP_FIRST_JOIN_ACK       node : first JOIN_ACKNOWLEDGE not sent
 *                                (design question 6)
 * TEST_SEND_INVALID_PACKETS      node : after joining, send one frame with
 *                                a bad signature and one with a bad
 *                                version (Test 7)
 * TEST_IGNORE_ROOT_HEARTBEAT     node : ignore heartbeats from the root so
 *                                the node must pick another node as its
 *                                parent (Test 8 data forwarding)
 * TEST_CLUSTER_LIMIT             all  : 0 = normal (a cluster head takes
 *                                up to 253 members).  N = a cluster head
 *                                takes only N members, so the next node
 *                                forms a new cluster (Test 9; 1 shows it
 *                                with 3 nodes, the spec's value is 2)
 */
#define TEST_DROP_FIRST_JOIN_RESPONSE   0
#define TEST_DROP_FIRST_JOIN_ACK        0
#define TEST_SEND_INVALID_PACKETS       0
#define TEST_IGNORE_ROOT_HEARTBEAT      0
#define TEST_CLUSTER_LIMIT              1

/* Raw hex dump of every transmitted frame (original debug print). */
#define DUMP_RAW_FRAMES                 0


/* =========================================================
 * IEEE 802.15.4 configuration
 * ========================================================= */

#define IEEE802154_CHANNEL       14
#define IEEE802154_PAN_ID        0x1234
#define IEEE802154_TX_POWER_DBM  0

/* MAC-level constants */
#define MAC_BROADCAST            0xFFFF
#define MAC_NOT_ASSOCIATED       0xFFFF


/* =========================================================
 * Network addressing
 *
 * 16-bit value: network ID in the upper byte, node ID in the
 * lower byte.
 * ========================================================= */

#define MAKE_ADDRESS(network, node) \
	((((network) & 0xFF) << 8) | ((node) & 0xFF))

#define ROOT_ADDRESS             MAKE_ADDRESS(1, 254)   /* 1:254   */
#define BROADCAST_ADDRESS        0xFFFF                 /* 255:255 */
#define UNASSIGNED_ADDRESS       0xFFFE                 /* 255:254 */

#define FIRST_NODE_ID            1      /* members are N:1 .. N:253 */
#define LAST_NODE_ID             253
#define HEAD_NODE_ID             254    /* cluster head is N:254    */

/* Network IDs the root can give to new clusters (network 1 is the
 * root's own). */
#define FIRST_CHILD_NETWORK      2
#define MAX_NETWORKS             8

/* Members one cluster head accepts: every free node ID normally,
 * fewer when TEST_CLUSTER_LIMIT is set (Test 9). */
#if TEST_CLUSTER_LIMIT
#define CLUSTER_MEMBER_LIMIT     TEST_CLUSTER_LIMIT
#else
#define CLUSTER_MEMBER_LIMIT     (LAST_NODE_ID - FIRST_NODE_ID + 1)
#endif

#define ADDR_NET(a)              ((unsigned int)(((a) >> 8) & 0xFF))
#define NODE_ID(a)               ((unsigned int)((a) & 0xFF))
#define ADDR_FMT                 "%u:%u"
#define ADDR_ARG(a)              ADDR_NET(a), NODE_ID(a)


/* =========================================================
 * Application / control protocol
 * ========================================================= */

#define PROTOCOL_VERSION         1
#define OZ_PACKET_SIZE           23

#define MESSAGE_TYPE_PROBE             1
#define MESSAGE_TYPE_HEARTBEAT         2
#define MESSAGE_TYPE_JOIN_REQUEST      3
#define MESSAGE_TYPE_JOIN_RESPONSE     4
#define MESSAGE_TYPE_JOIN_ACKNOWLEDGE  5
#define MESSAGE_TYPE_DATA              6
#define MESSAGE_TYPE_NETIDREQ          7
#define MESSAGE_TYPE_NETIDRESP         8
#define MESSAGE_TYPE_MAX               8

/* JOIN_RESPONSE status (carried in the value field) */
#define JOIN_STATUS_OK                 0
#define JOIN_STATUS_POOL_EXHAUSTED     1
#define JOIN_STATUS_NOT_REGISTERED     2

/* Timing */
#define TX_PERIOD_MS                   1000  /* sensor period            */
#define RX_QUEUE_DEPTH                 8
#define MAIN_POLL_MS                   50
#define PROBE_WINDOW_MS                1500  /* wait for heartbeats      */
#define JOIN_RESPONSE_TIMEOUT_MS       2500
#define JOIN_MAX_ATTEMPTS              3     /* join request sends       */
#define JOIN_ACK_TIMEOUT_MS            3000  /* root waits for ACK       */
#define JOIN_RESPONSE_RETRIES          3     /* head resends JOIN_RESPONSE */
#define NETID_TIMEOUT_MS               2000  /* member waits NETIDRESP   */
#define NETID_MAX_ATTEMPTS             3     /* NETIDREQ sends           */
#define JOIN_FAIL_BACKOFF_MS           3000  /* after failed join        */
#define PARENT_CHECK_PERIOD_MS         5000 /* child checks its parent  */
#define PARENT_LOSS_LIMIT              3     /* unanswered checks before
					      * the parent is lost       */

/* Tree limits */
#define JOIN_HOP_LIMIT                 4     /* max depth of the tree    */
#define MAX_CANDIDATES                 8
#define MAX_ROUTES                     32
#define MAX_DATA_SOURCES               16    /* nodes the root tracks    */


/* =========================================================
 * Types
 * ========================================================= */

enum node_state { 
	NODE_UNREGISTERED,
	NODE_PROBING,
	NODE_WAITING_FOR_JOIN_RESPONSE,
	NODE_REGISTERED,
	NODE_CLUSTERHEAD,       /* hands out addresses in its network   */
	NODE_ROUTER             /* links its cluster to a new cluster   */
};

struct oz_packet {
	uint8_t  signature[2];
	uint8_t  version;
	uint8_t  message_type;
	uint16_t source_address;
	uint16_t destination_address;
	uint16_t link_source;
	uint16_t link_destination;
	uint16_t parent_address;
	uint16_t assigned_address;
	uint8_t  hop_count;
	uint16_t sequence;
	uint16_t node_uid;
	int16_t  value;
};

/* Cluster head address allocation table entry.  The first six fields
 * are the structure given in the assignment; the rest support timeouts
 * and duplicate detection. */
struct address_record {
	uint16_t address;
	uint16_t parent;
	uint8_t  hop_count;
	uint16_t request_sequence;
	bool     pending;
	bool     active;

	uint16_t node_uid;          /* identity of the joining node        */
	int64_t  deadline;          /* JOIN_ACK timeout                    */
	uint8_t  retries;           /* JOIN_RESPONSE retransmissions       */
};

/* Root only: one entry per network ID handed out. */
struct network_record {
	uint16_t router;            /* member that asked for it            */
	uint16_t head_uid;          /* node that becomes cluster head      */
	uint16_t request_sequence;
	bool     pending;           /* waiting for the head's JOIN_ACK     */
	bool     active;
};

/* Root only: sensor data statistics per sending node. */
struct data_record {
	uint16_t address;           /* 0 = unused                          */
	uint16_t node_uid;
	uint16_t last_data_seq;
	uint32_t received;
	uint32_t missing;
};

/* Member only: the new cluster it is creating (at most one). */
struct new_cluster {
	bool     busy;              /* NETIDREQ sent or cluster made       */
	uint16_t head_uid;          /* joining node, future cluster head   */
	uint16_t join_seq;          /* its JOIN_REQUEST sequence           */
	uint16_t netid_seq;         /* our NETIDREQ sequence               */
	uint8_t  network_id;        /* 0 until the NETIDRESP arrives       */
	uint8_t  attempts;
	int64_t  deadline;
};

struct candidate {
	uint16_t address;
	uint16_t parent;
	uint8_t  hop_count;
	int16_t  rssi;
};

struct node_context {
	enum node_state state;
	uint16_t address;
	uint16_t parent;
	uint8_t  hop_count;
	uint16_t uid;

	uint16_t ctrl_seq;          /* PROBE / JOIN_REQUEST sequence       */
	uint16_t join_seq;          /* sequence of the current join        */
	uint16_t data_seq;          /* sensor message sequence             */
	uint8_t  join_attempts;
	uint8_t  unanswered_checks; /* parent checks sent since the parent
				     * last answered                      */

	int64_t  deadline;         /* state timer                         */
	int64_t  next_data;         /* next sensor transmission            */
	int64_t  next_check;        /* next parent check                   */

	struct candidate candidates[MAX_CANDIDATES];
	uint8_t  candidate_count;
	struct candidate selected;  /* chosen parent                       */
};

struct route_entry {
	uint16_t dest;              /* 0 = unused                          */
	uint16_t next_hop;
};

struct received_frame {
	uint8_t  data[IEEE802154_MTU];
	size_t   length;
	uint16_t mac_source;
	int16_t  rssi_dbm;
};


/* =========================================================
 * Role-specific local MAC address
 * ========================================================= */

#if NODE_ROLE == ROLE_ROOT
#define LOCAL_SHORT_ADDR     ROOT_ADDRESS
#elif NODE_ROLE == ROLE_NODE
#define LOCAL_SHORT_ADDR     MAC_NOT_ASSOCIATED
#else
#error "Invalid NODE_ROLE"
#endif


/* =========================================================
 * Globals
 * ========================================================= */

static struct net_if *iface;
static int packet_socket = -1;
static struct net_context *receive_context;

K_MSGQ_DEFINE(receive_queue,
	      sizeof(struct received_frame),
	      RX_QUEUE_DEPTH,
	      4);

static struct node_context node;

/* Cluster heads only: indexed directly by node ID (1..253). */
static struct address_record records[LAST_NODE_ID + 1];

/* Root only: indexed by network ID (2..MAX_NETWORKS). */
static struct network_record networks[MAX_NETWORKS + 1];
static struct data_record data_records[MAX_DATA_SOURCES];

static struct new_cluster new_cluster;

/* Learned downward routes: dest -> next hop. */
static struct route_entry routes[MAX_ROUTES];
static uint8_t route_replace_index;

static uint32_t diag_invalid;     /* invalid packets seen */


/* =========================================================
 * Logging helpers
 *
 * Protocol events use printk so ordering is deterministic.
 * ========================================================= */

#define PLOG(fmt, ...) \
	printk("[%8u] " fmt "\n", (unsigned int)k_uptime_get_32(), \
	       ##__VA_ARGS__)

static const char *role_name(void)
{
#if NODE_ROLE == ROLE_ROOT
	return "ROOT";
#else
	return "NODE";
#endif
}

static const char *state_name(enum node_state state)
{
	switch (state) {
	case NODE_UNREGISTERED:
		return "UNREGISTERED";
	case NODE_PROBING:
		return "PROBING";
	case NODE_WAITING_FOR_JOIN_RESPONSE:
		return "WAITING_FOR_JOIN_RESPONSE";
	case NODE_REGISTERED:
		return "REGISTERED";
	case NODE_CLUSTERHEAD:
		return "CLUSTERHEAD";
	case NODE_ROUTER:
		return "ROUTER";
	default:
		return "?";
	}
}

static const char *type_name(uint8_t type)
{
	switch (type) {
	case MESSAGE_TYPE_PROBE:
		return "PROBE";
	case MESSAGE_TYPE_HEARTBEAT:
		return "HEARTBEAT";
	case MESSAGE_TYPE_JOIN_REQUEST:
		return "JOIN_REQUEST";
	case MESSAGE_TYPE_JOIN_RESPONSE:
		return "JOIN_RESPONSE";
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		return "JOIN_ACKNOWLEDGE";
	case MESSAGE_TYPE_DATA:
		return "DATA";
	case MESSAGE_TYPE_NETIDREQ:
		return "NETIDREQ";
	case MESSAGE_TYPE_NETIDRESP:
		return "NETIDRESP";
	default:
		return "UNKNOWN";
	}
}

static const char *rssi_str(char *buf, size_t len, int16_t rssi)
{
	if (rssi == IEEE802154_MAC_RSSI_DBM_UNDEFINED) {
		snprintk(buf, len, "NA");
	} else {
		snprintk(buf, len, "%d", (int)rssi);
	}
	return buf;
}

/* One line per message with every field the assignment asks for. */
static void trace_packet(const char *dir,
			 const struct oz_packet *p,
			 int16_t rssi)
{
	char rb[12];

	PLOG("%s %s src=" ADDR_FMT " dst=" ADDR_FMT
	     " link=" ADDR_FMT ">" ADDR_FMT
	     " assigned=" ADDR_FMT " parent=" ADDR_FMT
	     " hop=%u seq=%u uid=%04X val=%d state=%s rssi=%s",
	     dir, type_name(p->message_type),
	     ADDR_ARG(p->source_address),
	     ADDR_ARG(p->destination_address),
	     ADDR_ARG(p->link_source),
	     ADDR_ARG(p->link_destination),
	     ADDR_ARG(p->assigned_address),
	     ADDR_ARG(p->parent_address),
	     (unsigned int)p->hop_count,
	     (unsigned int)p->sequence,
	     (unsigned int)p->node_uid,
	     (int)p->value,
	     state_name(node.state),
	     rssi_str(rb, sizeof(rb), rssi));
}

/* Any real node address N:1 .. N:254 (not broadcast / unassigned). */
static bool is_valid_address(uint16_t address)
{
	return (ADDR_NET(address) >= 1) && (ADDR_NET(address) <= 254) &&
	       (NODE_ID(address) >= FIRST_NODE_ID) &&
	       (NODE_ID(address) <= HEAD_NODE_ID);
}

/* Has an address: member, cluster head or router. */
static bool is_joined(void)
{
	return (node.state == NODE_REGISTERED) ||
	       (node.state == NODE_CLUSTERHEAD) ||
	       (node.state == NODE_ROUTER);
}

static bool is_cluster_head(void)
{
	return node.state == NODE_CLUSTERHEAD;
}

static unsigned int my_network(void)
{
	return ADDR_NET(node.address);
}


/* =========================================================
 * Serialize / deserialize OZ application packet
 * ========================================================= */

static void serialize_packet(const struct oz_packet *p,
			     uint8_t b[OZ_PACKET_SIZE])
{
	b[0] = p->signature[0];
	b[1] = p->signature[1];
	b[2] = p->version;
	b[3] = p->message_type;

	sys_put_le16(p->source_address,      &b[4]);
	sys_put_le16(p->destination_address, &b[6]);
	sys_put_le16(p->link_source,         &b[8]);
	sys_put_le16(p->link_destination,    &b[10]);
	sys_put_le16(p->parent_address,      &b[12]);
	sys_put_le16(p->assigned_address,    &b[14]);

	b[16] = p->hop_count;

	sys_put_le16(p->sequence,            &b[17]);
	sys_put_le16(p->node_uid,            &b[19]);
	sys_put_le16((uint16_t)p->value,     &b[21]);
}

/* Returns 0 or a negative errno describing why the packet is invalid:
 *   -EMSGSIZE          wrong length
 *   -EBADMSG           bad signature
 *   -EPROTONOSUPPORT   incompatible protocol version
 *   -ENOTSUP           unknown message type
 */
static int deserialize_packet(const uint8_t *b,
			      size_t length,
			      struct oz_packet *p)
{
	if (length != OZ_PACKET_SIZE) {
		return -EMSGSIZE;
	}

	if ((b[0] != 'O') || (b[1] != 'Z')) {
		return -EBADMSG;
	}

	if (b[2] != PROTOCOL_VERSION) {
		return -EPROTONOSUPPORT;
	}

	if ((b[3] < MESSAGE_TYPE_PROBE) || (b[3] > MESSAGE_TYPE_MAX)) {
		return -ENOTSUP;
	}

	p->signature[0] = b[0];
	p->signature[1] = b[1];
	p->version      = b[2];
	p->message_type = b[3];

	p->source_address      = sys_get_le16(&b[4]);
	p->destination_address = sys_get_le16(&b[6]);
	p->link_source         = sys_get_le16(&b[8]);
	p->link_destination    = sys_get_le16(&b[10]);
	p->parent_address      = sys_get_le16(&b[12]);
	p->assigned_address    = sys_get_le16(&b[14]);

	p->hop_count = b[16];

	p->sequence  = sys_get_le16(&b[17]);
	p->node_uid  = sys_get_le16(&b[19]);
	p->value     = (int16_t)sys_get_le16(&b[21]);

	return 0;
}

static const char *invalid_reason(int err)
{
	switch (err) {
	case -EMSGSIZE:
		return "bad length";
	case -EBADMSG:
		return "bad signature";
	case -EPROTONOSUPPORT:
		return "bad protocol version";
	case -ENOTSUP:
		return "unknown message type";
	default:
		return "invalid";
	}
}


/* =========================================================
 * Configure IEEE 802.15.4 (unchanged from the starting code)
 * ========================================================= */

static int configure_ieee802154(void)
{
	uint16_t value;
	int16_t tx_power_dbm;
	int ret;

	iface = net_if_get_default();

	if (iface == NULL) {
		LOG_ERR("No default network interface");
		return -ENODEV;
	}

	LOG_INF("Network interface found");

	if (net_if_is_up(iface)) {
		ret = net_if_down(iface);

		if (ret) {
			LOG_ERR("net_if_down failed: %d", ret);
			return ret;
		}
	}

	/* Channel */
	value = IEEE802154_CHANNEL;

	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_CHANNEL,
		       iface, &value, sizeof(value));

	if (ret) {
		LOG_ERR("SET_CHANNEL failed: %d", ret);
		return ret;
	}

	LOG_INF("Channel     = %u", IEEE802154_CHANNEL);

	/* PAN ID */
	value = IEEE802154_PAN_ID;

	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_PAN_ID,
		       iface, &value, sizeof(value));

	if (ret) {
		LOG_ERR("SET_PAN_ID failed: %d", ret);
		return ret;
	}

	LOG_INF("PAN ID      = 0x%04X", IEEE802154_PAN_ID);

	/* Transmit power must be configured before the short address.
	 * Setting a short address associates the interface with the PAN,
	 * after which Zephyr rejects parameter changes with -EBUSY.
	 */
	tx_power_dbm = IEEE802154_TX_POWER_DBM;

	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_TX_POWER,
		       iface, &tx_power_dbm, sizeof(tx_power_dbm));

	if (ret) {
		LOG_ERR("SET_TX_POWER (%d dBm) failed: %d",
			IEEE802154_TX_POWER_DBM, ret);
		return ret;
	}

	LOG_INF("TX Power    = %d dBm", IEEE802154_TX_POWER_DBM);

	/* Short address: do this last because it establishes association. */
	value = LOCAL_SHORT_ADDR;

	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_SHORT_ADDR,
		       iface, &value, sizeof(value));

	if (ret) {
		LOG_ERR("SET_SHORT_ADDR failed: %d", ret);
		return ret;
	}

	LOG_INF("Short Addr  = 0x%04X", LOCAL_SHORT_ADDR);

	printk("Calling net_if_up()...\n");

	ret = net_if_up(iface);

	printk("net_if_up() returned: %d\n", ret);

	if (ret) {
		LOG_ERR("net_if_up failed: %d", ret);
		return ret;
	}

	LOG_INF("IEEE 802.15.4 interface UP");

	return 0;
}

/* Re-program the 802.15.4 short address after the join result changes
 * (see ADDRESSING ASSUMPTION).  Never fatal.
 *
 * Zephyr only allows the short address to change while the interface is
 * not associated, and setting it to 0xFFFF (leaving) also wipes the PAN
 * ID, which makes the radio drop every frame sent to PAN 0x1234.  So:
 *   1. leave       (short address 0xFFFF, always allowed)
 *   2. restore the PAN ID
 *   3. set the new short address, unless we are leaving */
static void apply_mac_short_address(uint16_t address)
{
#if APPLY_MAC_SHORT_ADDRESS
	uint16_t value;
	int ret;

	if (net_if_is_up(iface)) {
		ret = net_if_down(iface);
		if (ret) {
			PLOG("WARN: net_if_down failed (%d); MAC address "
			     "not changed", ret);
			return;
		}
	}

	value = MAC_NOT_ASSOCIATED;
	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_SHORT_ADDR,
		       iface, &value, sizeof(value));
	if (ret) {
		PLOG("WARN: leaving the PAN failed (%d)", ret);
	}

	value = IEEE802154_PAN_ID;
	ret = net_mgmt(NET_REQUEST_IEEE802154_SET_PAN_ID,
		       iface, &value, sizeof(value));
	if (ret) {
		PLOG("ERROR: restoring PAN ID 0x%04X failed (%d)",
		     IEEE802154_PAN_ID, ret);
	}

	if (address != MAC_NOT_ASSOCIATED) {
		value = address;
		ret = net_mgmt(NET_REQUEST_IEEE802154_SET_SHORT_ADDR,
			       iface, &value, sizeof(value));
		if (ret) {
			PLOG("WARN: SET_SHORT_ADDR 0x%04X failed (%d); "
			     "app-layer addressing still works", address, ret);
		}
	}

	if (ret == 0) {
		PLOG("MAC short address set to 0x%04X (PAN 0x%04X)",
		     address, IEEE802154_PAN_ID);
	}

	ret = net_if_up(iface);
	if (ret) {
		PLOG("ERROR: net_if_up failed (%d)", ret);
	}
#else
	ARG_UNUSED(address);
#endif
}


/* =========================================================
 * Create AF_PACKET / SOCK_DGRAM socket (unchanged)
 *
 * SOCK_DGRAM means the application supplies only the
 * application payload; Zephyr's IEEE 802.15.4 L2 generates
 * the MAC header.
 * ========================================================= */

static int create_packet_socket(void)
{
	struct sockaddr_ll local_addr;
	int ret;

	packet_socket = zsock_socket(AF_PACKET,
				     SOCK_DGRAM,
				     htons(ETH_P_IEEE802154));

	if (packet_socket < 0) {
		LOG_ERR("socket() failed, errno=%d", errno);
		return -errno;
	}

	LOG_INF("AF_PACKET SOCK_DGRAM created");

	memset(&local_addr, 0, sizeof(local_addr));

	local_addr.sll_family   = AF_PACKET;
	local_addr.sll_protocol = htons(ETH_P_IEEE802154);
	local_addr.sll_ifindex  = net_if_get_by_iface(iface);

	ret = zsock_bind(packet_socket,
			 (const struct sockaddr *)&local_addr,
			 sizeof(local_addr));

	if (ret < 0) {
		LOG_ERR("bind() failed, errno=%d", errno);
		zsock_close(packet_socket);
		packet_socket = -1;
		return -errno;
	}

	LOG_INF("Packet socket bound to interface %d",
		local_addr.sll_ifindex);

	return 0;
}


/* =========================================================
 * Raw frame transmit (MAC broadcast)
 * ========================================================= */

static int send_raw(const uint8_t *buffer, size_t length)
{
	struct sockaddr_ll destination;
	ssize_t sent;

	memset(&destination, 0, sizeof(destination));

	destination.sll_family   = AF_PACKET;
	destination.sll_protocol = htons(ETH_P_IEEE802154);
	destination.sll_ifindex  = net_if_get_by_iface(iface);
	destination.sll_halen    = IEEE802154_SHORT_ADDR_LENGTH;

	sys_put_be16(MAC_BROADCAST, destination.sll_addr);

#if DUMP_RAW_FRAMES
	printk("TX RAW: ");
	for (size_t i = 0; i < length; i++) {
		printk("%02X ", buffer[i]);
	}
	printk("\n");
#endif

	sent = zsock_sendto(packet_socket,
			    buffer,
			    length,
			    0,
			    (const struct sockaddr *)&destination,
			    sizeof(destination));

	if (sent < 0) {
		PLOG("ERROR: sendto() failed, errno=%d", errno);
		return -errno;
	}

	if ((size_t)sent != length) {
		PLOG("ERROR: short TX: %d bytes", (int)sent);
		return -EIO;
	}

	return 0;
}

/* Fill the common header.  link_source is always the local address
 * (UNASSIGNED while the node is not registered). */
static void init_packet(struct oz_packet *p,
			uint8_t type,
			uint16_t source,
			uint16_t destination,
			uint16_t link_destination,
			uint16_t sequence)
{
	memset(p, 0, sizeof(*p));

	p->signature[0] = 'O';
	p->signature[1] = 'Z';
	p->version      = PROTOCOL_VERSION;
	p->message_type = type;

	p->source_address      = source;
	p->destination_address = destination;
	p->link_source         = node.address;
	p->link_destination    = link_destination;
	p->parent_address      = UNASSIGNED_ADDRESS;
	p->assigned_address    = UNASSIGNED_ADDRESS;
	p->sequence            = sequence;
	p->node_uid            = node.uid;
}

static int send_packet(struct oz_packet *p)
{
	uint8_t buffer[OZ_PACKET_SIZE];

	p->link_source = node.address;

	trace_packet("TX", p, IEEE802154_MAC_RSSI_DBM_UNDEFINED);

	serialize_packet(p, buffer);

	return send_raw(buffer, sizeof(buffer));
}

/* Re-transmit a received packet one hop further (relay). */
static void forward_packet(const struct oz_packet *in, uint16_t next_hop)
{
	struct oz_packet out = *in;

	out.link_destination = next_hop;

	PLOG("FORWARD %s (src=" ADDR_FMT ") via " ADDR_FMT,
	     type_name(in->message_type),
	     ADDR_ARG(in->source_address),
	     ADDR_ARG(next_hop));

	send_packet(&out);
}


/* =========================================================
 * Routing table (learned from upstream traffic)
 *
 * Every relay remembers which neighbour a descendant's packets came
 * from, so a JOIN_RESPONSE can later be sent back down the tree.
 * ========================================================= */

static void route_learn(uint16_t dest, uint16_t next_hop)
{
	if (!is_valid_address(dest) || (dest == node.address) ||
	    (next_hop == UNASSIGNED_ADDRESS)) {
		return;
	}

	for (int i = 0; i < MAX_ROUTES; i++) {
		if (routes[i].dest == dest) {
			routes[i].next_hop = next_hop;
			return;
		}
	}

	for (int i = 0; i < MAX_ROUTES; i++) {
		if (routes[i].dest == 0) {
			routes[i].dest = dest;
			routes[i].next_hop = next_hop;
			return;
		}
	}

	routes[route_replace_index].dest = dest;
	routes[route_replace_index].next_hop = next_hop;
	route_replace_index = (route_replace_index + 1) % MAX_ROUTES;
}

static uint16_t route_lookup(uint16_t dest)
{
	for (int i = 0; i < MAX_ROUTES; i++) {
		if (routes[i].dest == dest) {
			return routes[i].next_hop;
		}
	}

	return UNASSIGNED_ADDRESS;
}

/* Send a packet one hop down the tree toward its destination. */
static void forward_down(const struct oz_packet *p)
{
	uint16_t next = route_lookup(p->destination_address);

	if (next == UNASSIGNED_ADDRESS) {
		PLOG("%s dropped: no route to " ADDR_FMT,
		     type_name(p->message_type),
		     ADDR_ARG(p->destination_address));
		return;
	}

	forward_packet(p, next);
}


/* =========================================================
 * Node state machine helpers
 * ========================================================= */

static void set_state(enum node_state state)
{
	if (node.state != state) {
		PLOG("STATE %s -> %s",
		     state_name(node.state), state_name(state));
		node.state = state;
	}
}

static uint16_t make_node_uid(void)
{
	uint8_t id[8];
	uint16_t h = 5381;
	ssize_t n;

	n = hwinfo_get_device_id(id, sizeof(id));

	if (n > 0) {
		for (ssize_t i = 0; i < n; i++) {
			h = (uint16_t)(((h << 5) + h) + id[i]);
		}
	} else {
		h = (uint16_t)(k_cycle_get_32() & 0xFFFF);
	}

	if (h == 0) {
		h = 1;
	}

	return h;
}

static void enter_unregistered(const char *reason, int32_t delay_ms)
{
	bool was_registered = is_joined();

	PLOG("UNREGISTERED: %s", reason);

	node.address = UNASSIGNED_ADDRESS;
	node.parent = UNASSIGNED_ADDRESS;
	node.hop_count = 0;
	node.candidate_count = 0;

	/* Forget any cluster we were running or creating. */
	memset(records, 0, sizeof(records));
	memset(&new_cluster, 0, sizeof(new_cluster));

	set_state(NODE_UNREGISTERED);

	if (was_registered) {
		apply_mac_short_address(MAC_NOT_ASSOCIATED);
	}

	node.deadline = k_uptime_get() + delay_ms;
}

static void start_probing(void)
{
	struct oz_packet p;

	node.ctrl_seq++;
	node.candidate_count = 0;

	set_state(NODE_PROBING);

	init_packet(&p, MESSAGE_TYPE_PROBE,
		    UNASSIGNED_ADDRESS, BROADCAST_ADDRESS,
		    BROADCAST_ADDRESS, node.ctrl_seq);

	send_packet(&p);

	node.deadline = k_uptime_get() + PROBE_WINDOW_MS;
}

static int16_t rssi_rank(int16_t rssi)
{
	return (rssi == IEEE802154_MAC_RSSI_DBM_UNDEFINED) ? INT16_MIN : rssi;
}

/* Parent selection policy:
 *   1. lowest hop count
 *   2. strongest RSSI (unavailable RSSI ranks last)
 *   3. lowest address
 */
static bool candidate_better(const struct candidate *a,
			     const struct candidate *b)
{
	if (a->hop_count != b->hop_count) {
		return a->hop_count < b->hop_count;
	}

	if (rssi_rank(a->rssi) != rssi_rank(b->rssi)) {
		return rssi_rank(a->rssi) > rssi_rank(b->rssi);
	}

	return a->address < b->address;
}

static void candidate_add(const struct oz_packet *p, int16_t local_rssi)
{
	struct candidate c;
	char rb[12];

	c.address   = p->source_address;
	c.parent    = p->parent_address;
	c.hop_count = p->hop_count;
	/* Prefer the RSSI the responder measured on our PROBE; fall back
	 * to the RSSI measured on the HEARTBEAT itself. */
	c.rssi = (p->value != IEEE802154_MAC_RSSI_DBM_UNDEFINED) ?
		 p->value : local_rssi;

	for (int i = 0; i < node.candidate_count; i++) {
		if (node.candidates[i].address == c.address) {
			node.candidates[i] = c;
			return;
		}
	}

	if (node.candidate_count < MAX_CANDIDATES) {
		node.candidates[node.candidate_count++] = c;
		PLOG("CANDIDATE " ADDR_FMT " hop=%u rssi=%s",
		     ADDR_ARG(c.address), (unsigned int)c.hop_count,
		     rssi_str(rb, sizeof(rb), c.rssi));
	}
}

static void send_join_request(bool retry)
{
	struct oz_packet p;

	if (!retry) {
		node.ctrl_seq++;
		node.join_seq = node.ctrl_seq;
		node.join_attempts = 0;
		set_state(NODE_WAITING_FOR_JOIN_RESPONSE);
	}

	node.join_attempts++;

	/* Sent to the selected parent, which either assigns the address
	 * (cluster head) or gets a new network ID from the root. */
	init_packet(&p, MESSAGE_TYPE_JOIN_REQUEST,
		    UNASSIGNED_ADDRESS, node.selected.address,
		    node.selected.address, node.join_seq);

	p.parent_address = node.selected.address;

	send_packet(&p);

	node.deadline = k_uptime_get() + JOIN_RESPONSE_TIMEOUT_MS;
}

static void send_join_ack(void)
{
	struct oz_packet p;

#if TEST_DROP_FIRST_JOIN_ACK
	static bool dropped;

	if (!dropped) {
		dropped = true;
		PLOG("TEST: JOIN_ACKNOWLEDGE deliberately NOT transmitted");
		return;
	}
#endif

	/* A member acknowledges to its cluster head (= its parent).  A new
	 * cluster head acknowledges to the root, through its router, so the
	 * root marks the network active. */
	init_packet(&p, MESSAGE_TYPE_JOIN_ACKNOWLEDGE,
		    node.address,
		    is_cluster_head() ? ROOT_ADDRESS : node.parent,
		    node.parent, node.join_seq);

	p.parent_address   = node.parent;
	p.assigned_address = node.address;
	p.hop_count        = node.hop_count;

	send_packet(&p);
}

static void send_sensor_data(void)
{
	struct oz_packet p;

	node.data_seq++;

	init_packet(&p, MESSAGE_TYPE_DATA,
		    node.address, ROOT_ADDRESS,
		    node.parent, node.data_seq);

	p.parent_address = node.parent;
	p.hop_count      = node.hop_count;
	p.value          = (int16_t)node.data_seq;   /* sequential number */

	send_packet(&p);
}

static void probe_window_expired(void)
{
	char rb[12];

	if (node.candidate_count == 0) {
		PLOG("No HEARTBEAT received, re-probing");
		start_probing();
		return;
	}

	node.selected = node.candidates[0];

	for (int i = 1; i < node.candidate_count; i++) {
		if (candidate_better(&node.candidates[i], &node.selected)) {
			node.selected = node.candidates[i];
		}
	}

	PLOG("PARENT SELECTED " ADDR_FMT " (hop=%u rssi=%s) from %u candidate(s)",
	     ADDR_ARG(node.selected.address),
	     (unsigned int)node.selected.hop_count,
	     rssi_str(rb, sizeof(rb), node.selected.rssi),
	     (unsigned int)node.candidate_count);

	send_join_request(false);
}

static void join_response_timeout(void)
{
	if (node.join_attempts < JOIN_MAX_ATTEMPTS) {
		PLOG("JOIN_RESPONSE timeout, retransmitting JOIN_REQUEST "
		     "(attempt %u/%u, same seq=%u)",
		     (unsigned int)(node.join_attempts + 1),
		     (unsigned int)JOIN_MAX_ATTEMPTS,
		     (unsigned int)node.join_seq);
		send_join_request(true);
		return;
	}

	enter_unregistered("JOIN_RESPONSE never arrived", 500);
}

static void accept_join_response(const struct oz_packet *p)
{
	if (p->value != JOIN_STATUS_OK) {
		PLOG("JOIN rejected by root (status=%d)", (int)p->value);
		enter_unregistered("join rejected", JOIN_FAIL_BACKOFF_MS);
		return;
	}

	if (!is_valid_address(p->assigned_address) ||
	    (p->assigned_address == ROOT_ADDRESS) || (p->hop_count == 0)) {
		diag_invalid++;
		PLOG("INVALID JOIN_RESPONSE ignored (assigned=" ADDR_FMT
		     " hop=%u)", ADDR_ARG(p->assigned_address),
		     (unsigned int)p->hop_count);
		return;
	}

	node.address   = p->assigned_address;
	node.parent    = p->parent_address;
	node.hop_count = p->hop_count;
	node.data_seq  = 0;
	node.unanswered_checks = 0;
	node.next_data  = k_uptime_get() + TX_PERIOD_MS;
	node.next_check = k_uptime_get() + PARENT_CHECK_PERIOD_MS;

	if (NODE_ID(node.address) == HEAD_NODE_ID) {
		/* Given N:254 by a router: we head the new network N. */
		set_state(NODE_CLUSTERHEAD);

		PLOG("CLUSTER HEAD of new network %u as " ADDR_FMT
		     " router(parent)=" ADDR_FMT " hop=%u",
		     my_network(), ADDR_ARG(node.address),
		     ADDR_ARG(node.parent), (unsigned int)node.hop_count);
	} else {
		set_state(NODE_REGISTERED);

		PLOG("REGISTERED as " ADDR_FMT " parent=" ADDR_FMT " hop=%u",
		     ADDR_ARG(node.address), ADDR_ARG(node.parent),
		     (unsigned int)node.hop_count);
	}

	apply_mac_short_address(node.address);

	send_join_ack();
}


/* =========================================================
 * Cluster head: address allocation
 *
 * The root is the cluster head of network 1.  A node that joins
 * through a router becomes the cluster head of a new network N with
 * address N:254.  Every cluster head hands out N:1 .. N:253 to the
 * nodes that join it directly, using the same table.
 * ========================================================= */

/* Table entry for an address in my own network, or NULL. */
static struct address_record *record_for(uint16_t address)
{
	if ((ADDR_NET(address) != my_network()) ||
	    (NODE_ID(address) < FIRST_NODE_ID) ||
	    (NODE_ID(address) > LAST_NODE_ID)) {
		return NULL;
	}

	return &records[NODE_ID(address)];
}

static void head_dump_table(void)
{
	PLOG("---- CLUSTER %u ADDRESS TABLE ----", my_network());

	for (int id = FIRST_NODE_ID; id <= LAST_NODE_ID; id++) {
		const struct address_record *r = &records[id];

		if (!r->pending && !r->active) {
			continue;
		}

		PLOG("  " ADDR_FMT " %s parent=" ADDR_FMT
		     " hop=%u uid=%04X req_seq=%u",
		     ADDR_ARG(r->address),
		     r->active ? "ACTIVE " : "PENDING",
		     ADDR_ARG(r->parent),
		     (unsigned int)r->hop_count,
		     (unsigned int)r->node_uid,
		     (unsigned int)r->request_sequence);
	}

	PLOG("----------------------------------");
}

static struct address_record *find_record_by_uid(uint16_t uid)
{
	for (int id = FIRST_NODE_ID; id <= LAST_NODE_ID; id++) {
		struct address_record *r = &records[id];

		if ((r->pending || r->active) && (r->node_uid == uid)) {
			return r;
		}
	}

	return NULL;
}

static unsigned int cluster_member_count(void)
{
	unsigned int count = 0;

	for (int id = FIRST_NODE_ID; id <= LAST_NODE_ID; id++) {
		if (records[id].pending || records[id].active) {
			count++;
		}
	}

	return count;
}

static bool cluster_is_full(void)
{
	return cluster_member_count() >= CLUSTER_MEMBER_LIMIT;
}

/* Sequential allocation starting at N:1.  The lowest free ID is used,
 * so released addresses are reused first.  An address stays reserved
 * while it is pending or active. */
static struct address_record *allocate_record(uint16_t uid,
					      uint16_t sequence)
{
	if (cluster_is_full()) {
		return NULL;
	}

	for (int id = FIRST_NODE_ID; id <= LAST_NODE_ID; id++) {
		struct address_record *r = &records[id];

		if (r->pending || r->active) {
			continue;
		}

		memset(r, 0, sizeof(*r));

		r->address          = MAKE_ADDRESS(my_network(), id);
		r->parent           = node.address;
		r->hop_count        = node.hop_count + 1;
		r->request_sequence = sequence;
		r->pending          = true;
		r->active           = false;
		r->node_uid         = uid;

		return r;
	}

	return NULL;
}

static void release_record(struct address_record *r, const char *why)
{
	PLOG("RELEASE address " ADDR_FMT " (%s)", ADDR_ARG(r->address), why);

	r->pending = false;
	r->active  = false;
}

/* JOIN_RESPONSE to a joining node one hop away.  Sent by a cluster
 * head (member address) or by a router (new cluster head address). */
static void send_join_response(uint16_t uid,
			       uint16_t sequence,
			       uint16_t assigned,
			       int16_t status)
{
	struct oz_packet p;

#if TEST_DROP_FIRST_JOIN_RESPONSE
	static bool dropped;

	if (!dropped && (status == JOIN_STATUS_OK)) {
		dropped = true;
		PLOG("TEST: JOIN_RESPONSE for " ADDR_FMT
		     " deliberately NOT transmitted", ADDR_ARG(assigned));
		return;
	}
#endif

	init_packet(&p, MESSAGE_TYPE_JOIN_RESPONSE,
		    node.address, UNASSIGNED_ADDRESS,
		    UNASSIGNED_ADDRESS, sequence);

	p.parent_address   = node.address;
	p.assigned_address = assigned;
	p.hop_count        = node.hop_count + 1;
	p.node_uid         = uid;
	p.value            = status;

	send_packet(&p);
}

static void head_handle_join_request(const struct oz_packet *p)
{
	struct address_record *r = find_record_by_uid(p->node_uid);

	if (r != NULL) {
		if (r->request_sequence == p->sequence) {
			/* Duplicate request (a retransmission has the same
			 * sequence): do NOT allocate again. */
			PLOG("DUPLICATE JOIN_REQUEST uid=%04X seq=%u -> "
			     "retransmit original response for " ADDR_FMT,
			     (unsigned int)p->node_uid,
			     (unsigned int)p->sequence,
			     ADDR_ARG(r->address));

			send_join_response(r->node_uid, r->request_sequence,
					   r->address, JOIN_STATUS_OK);
			return;
		}

		/* Known node asking again with a new sequence: it
		 * restarted.  Keep its address, restart the handshake. */
		PLOG("RE-JOIN uid=%04X keeps address " ADDR_FMT,
		     (unsigned int)p->node_uid, ADDR_ARG(r->address));

		r->request_sequence = p->sequence;
		r->pending          = true;
		r->active           = false;
	} else {
		r = allocate_record(p->node_uid, p->sequence);

		if (r == NULL) {
			PLOG("Cluster %u full (limit %u): JOIN FAILURE for "
			     "uid=%04X", my_network(),
			     (unsigned int)CLUSTER_MEMBER_LIMIT,
			     (unsigned int)p->node_uid);

			send_join_response(p->node_uid, p->sequence,
					   UNASSIGNED_ADDRESS,
					   JOIN_STATUS_POOL_EXHAUSTED);
			return;
		}

		PLOG("ALLOCATED " ADDR_FMT " (pending) for uid=%04X",
		     ADDR_ARG(r->address), (unsigned int)p->node_uid);
	}

	r->retries  = 0;
	r->deadline = k_uptime_get() + JOIN_ACK_TIMEOUT_MS;

	send_join_response(r->node_uid, r->request_sequence,
			   r->address, JOIN_STATUS_OK);
}

static void head_handle_join_ack(const struct oz_packet *p)
{
	struct address_record *r = record_for(p->assigned_address);

	if (r == NULL) {
		diag_invalid++;
		PLOG("INVALID JOIN_ACKNOWLEDGE ignored (bad address)");
		return;
	}

	if ((r->address != p->assigned_address) ||
	    (r->node_uid != p->node_uid) ||
	    (r->request_sequence != p->sequence) ||
	    (!r->pending && !r->active)) {
		PLOG("JOIN_ACKNOWLEDGE ignored: no matching transaction");
		return;
	}

	if (r->active) {
		PLOG("Duplicate JOIN_ACKNOWLEDGE for " ADDR_FMT " ignored",
		     ADDR_ARG(r->address));
		return;
	}

	r->pending = false;
	r->active  = true;

	PLOG("NODE ACTIVE " ADDR_FMT " (parent=" ADDR_FMT " hop=%u)",
	     ADDR_ARG(r->address), ADDR_ARG(r->parent),
	     (unsigned int)r->hop_count);

	head_dump_table();
}

/* Reply to DATA from an address this cluster head does not hold for
 * that node.  Sent back to the neighbour that delivered the DATA. */
static void send_not_registered(const struct oz_packet *data)
{
	struct oz_packet p;

	init_packet(&p, MESSAGE_TYPE_JOIN_RESPONSE,
		    node.address, data->source_address,
		    data->link_source, data->sequence);

	p.parent_address   = data->parent_address;
	p.assigned_address = data->source_address;
	p.hop_count        = data->hop_count;
	p.node_uid         = data->node_uid;
	p.value            = JOIN_STATUS_NOT_REGISTERED;

	send_packet(&p);
}

/* A cluster head checks DATA from its own members before passing it
 * on.  Returns false if the DATA must be dropped. */
static bool head_check_member_data(const struct oz_packet *p)
{
	struct address_record *r = record_for(p->source_address);

	if ((r == NULL) || (!r->pending && !r->active) ||
	    (r->node_uid != p->node_uid)) {
		/* The address is free or belongs to another node: this
		 * sender thinks it is registered but we disagree (e.g. its
		 * JOIN_ACKNOWLEDGEs were all lost and the address was
		 * released).  Tell it to rejoin so two nodes never end up
		 * using the same address. */
		PLOG("DATA from " ADDR_FMT " uid=%04X: address not held by "
		     "this node -> NOT_REGISTERED",
		     ADDR_ARG(p->source_address), (unsigned int)p->node_uid);
		send_not_registered(p);
		return false;
	}

	if (!r->active) {
		/* Still pending: the retransmitted JOIN_RESPONSE will make
		 * the node resend its JOIN_ACKNOWLEDGE. */
		PLOG("DATA from " ADDR_FMT " ignored: join not yet acknowledged",
		     ADDR_ARG(p->source_address));
		return false;
	}

	return true;
}

static void head_service_timers(int64_t now)
{
	for (int id = FIRST_NODE_ID; id <= LAST_NODE_ID; id++) {
		struct address_record *r = &records[id];

		if (!r->pending || (now < r->deadline)) {
			continue;
		}

		if (r->retries < JOIN_RESPONSE_RETRIES) {
			r->retries++;

			PLOG("JOIN_ACKNOWLEDGE timeout for " ADDR_FMT
			     ": retransmit JOIN_RESPONSE (%u/%u)",
			     ADDR_ARG(r->address),
			     (unsigned int)r->retries,
			     (unsigned int)JOIN_RESPONSE_RETRIES);

			send_join_response(r->node_uid, r->request_sequence,
					   r->address, JOIN_STATUS_OK);

			r->deadline = now + JOIN_ACK_TIMEOUT_MS;
		} else {
			release_record(r, "JOIN_ACKNOWLEDGE never arrived");
			head_dump_table();
		}
	}
}


/* =========================================================
 * Root: network IDs for new clusters
 * ========================================================= */

static void root_dump_networks(void)
{
	PLOG("---- ROOT NETWORK TABLE ----");
	PLOG("  network 1 ACTIVE  head=1:254 (root)");

	for (int id = FIRST_CHILD_NETWORK; id <= MAX_NETWORKS; id++) {
		const struct network_record *n = &networks[id];

		if (!n->pending && !n->active) {
			continue;
		}

		PLOG("  network %d %s head=%d:%u uid=%04X router=" ADDR_FMT,
		     id, n->active ? "ACTIVE " : "PENDING",
		     id, (unsigned int)HEAD_NODE_ID,
		     (unsigned int)n->head_uid, ADDR_ARG(n->router));
	}

	PLOG("----------------------------");
}

/* Network ID already given to this cluster head, or 0. */
static int find_network_by_uid(uint16_t uid)
{
	for (int id = FIRST_CHILD_NETWORK; id <= MAX_NETWORKS; id++) {
		if ((networks[id].pending || networks[id].active) &&
		    (networks[id].head_uid == uid)) {
			return id;
		}
	}

	return 0;
}

/* Lowest free network ID, or 0 if none is left. */
static int allocate_network(void)
{
	for (int id = FIRST_CHILD_NETWORK; id <= MAX_NETWORKS; id++) {
		if (!networks[id].pending && !networks[id].active) {
			return id;
		}
	}

	return 0;
}

static void root_send_netid_response(uint16_t router,
				     uint16_t uid,
				     uint16_t sequence,
				     int network_id,
				     int16_t status)
{
	struct oz_packet p;
	uint16_t next_hop = route_lookup(router);

	if (next_hop == UNASSIGNED_ADDRESS) {
		PLOG("No route to " ADDR_FMT ", NETIDRESP not sent",
		     ADDR_ARG(router));
		return;
	}

	init_packet(&p, MESSAGE_TYPE_NETIDRESP,
		    ROOT_ADDRESS, router, next_hop, sequence);

	p.parent_address   = router;
	p.assigned_address = (status == JOIN_STATUS_OK) ?
			     MAKE_ADDRESS(network_id, HEAD_NODE_ID) :
			     UNASSIGNED_ADDRESS;
	p.node_uid         = uid;
	p.value            = status;

	send_packet(&p);
}

static void root_handle_netid_request(const struct oz_packet *p)
{
	int id;

	PLOG("ROOT received NETIDREQ from " ADDR_FMT
	     " for joining uid=%04X", ADDR_ARG(p->source_address),
	     (unsigned int)p->node_uid);

	id = find_network_by_uid(p->node_uid);

	if (id != 0) {
		/* Retransmitted request, or the same head joining again:
		 * never hand out a second network ID. */
		PLOG("DUPLICATE NETIDREQ for uid=%04X -> resend network %d",
		     (unsigned int)p->node_uid, id);
	} else {
		id = allocate_network();

		if (id == 0) {
			PLOG("No free network ID: NETIDREQ FAILURE for uid=%04X",
			     (unsigned int)p->node_uid);
			root_send_netid_response(p->source_address, p->node_uid,
						 p->sequence, 0,
						 JOIN_STATUS_POOL_EXHAUSTED);
			return;
		}

		networks[id].pending  = true;
		networks[id].active   = false;
		networks[id].head_uid = p->node_uid;

		PLOG("NETWORK %d allocated (pending) for uid=%04X, router "
		     ADDR_FMT, id, (unsigned int)p->node_uid,
		     ADDR_ARG(p->source_address));
	}

	networks[id].router           = p->source_address;
	networks[id].request_sequence = p->sequence;

	root_send_netid_response(p->source_address, p->node_uid,
				 p->sequence, id, JOIN_STATUS_OK);
}

/* JOIN_ACKNOWLEDGE from a new cluster head (passed up by its router). */
static void root_handle_network_ack(const struct oz_packet *p)
{
	int id = ADDR_NET(p->assigned_address);
	struct network_record *n;

	if ((id < FIRST_CHILD_NETWORK) || (id > MAX_NETWORKS)) {
		diag_invalid++;
		PLOG("INVALID JOIN_ACKNOWLEDGE ignored (bad network)");
		return;
	}

	n = &networks[id];

	if ((!n->pending && !n->active) || (n->head_uid != p->node_uid)) {
		PLOG("JOIN_ACKNOWLEDGE ignored: no matching network");
		return;
	}

	if (n->active) {
		PLOG("Duplicate JOIN_ACKNOWLEDGE for network %d ignored", id);
		return;
	}

	n->pending = false;
	n->active  = true;

	PLOG("NETWORK %d ACTIVE: cluster head " ADDR_FMT " via router "
	     ADDR_FMT, id, ADDR_ARG(p->assigned_address),
	     ADDR_ARG(n->router));

	root_dump_networks();
}


/* =========================================================
 * Root: sensor data collection
 * ========================================================= */

static struct data_record *find_data_record(uint16_t address)
{
	for (int i = 0; i < MAX_DATA_SOURCES; i++) {
		if (data_records[i].address == address) {
			return &data_records[i];
		}
	}

	for (int i = 0; i < MAX_DATA_SOURCES; i++) {
		if (data_records[i].address == 0) {
			memset(&data_records[i], 0, sizeof(data_records[i]));
			data_records[i].address = address;
			return &data_records[i];
		}
	}

	return NULL;
}

static void root_record_data(const struct oz_packet *p)
{
	struct data_record *d;
	uint16_t delta;

	if (!is_valid_address(p->source_address)) {
		diag_invalid++;
		PLOG("DATA ignored: invalid source");
		return;
	}

	d = find_data_record(p->source_address);

	if (d == NULL) {
		PLOG("DATA from " ADDR_FMT " not counted: data table full",
		     ADDR_ARG(p->source_address));
		return;
	}

	if ((d->received == 0) || (d->node_uid != p->node_uid) ||
	    (p->sequence == 1)) {
		/* First DATA from this node, or it (re)joined and its
		 * sequence restarted at 1. */
		d->node_uid      = p->node_uid;
		d->last_data_seq = p->sequence;
		d->received      = 1;
		d->missing       = 0;
	} else {
		delta = (uint16_t)(p->sequence - d->last_data_seq);

		if (delta == 0) {
			PLOG("DUPLICATE DATA from " ADDR_FMT " seq=%u ignored",
			     ADDR_ARG(p->source_address),
			     (unsigned int)p->sequence);
			return;
		}

		if (delta >= 0x8000) {
			PLOG("OUT-OF-ORDER DATA from " ADDR_FMT " seq=%u ignored",
			     ADDR_ARG(p->source_address),
			     (unsigned int)p->sequence);
			return;
		}

		if (delta > 1) {
			d->missing += (uint32_t)(delta - 1);

			PLOG("MISSING DATA from " ADDR_FMT ": seq %u..%u (%u lost)",
			     ADDR_ARG(p->source_address),
			     (unsigned int)(uint16_t)(d->last_data_seq + 1),
			     (unsigned int)(uint16_t)(p->sequence - 1),
			     (unsigned int)(delta - 1));
		}

		d->last_data_seq = p->sequence;
		d->received++;
	}

	PLOG("DATA RX from " ADDR_FMT " value=%d seq=%u via " ADDR_FMT
	     " (received=%u missing=%u)",
	     ADDR_ARG(p->source_address), (int)p->value,
	     (unsigned int)p->sequence, ADDR_ARG(p->link_source),
	     (unsigned int)d->received,
	     (unsigned int)d->missing);
}


/* =========================================================
 * Member -> router: starting a new cluster
 *
 * A registered node that is not a cluster head cannot hand out
 * addresses.  When an unregistered node picks it as parent, it asks
 * the root for a new network ID (NETIDREQ).  On the NETIDRESP it
 * becomes a ROUTER and tells the joining node it is the cluster head
 * N:254 of the new network.
 * ========================================================= */

static void send_netid_request(void)
{
	struct oz_packet p;

	new_cluster.attempts++;

	init_packet(&p, MESSAGE_TYPE_NETIDREQ,
		    node.address, ROOT_ADDRESS,
		    node.parent, new_cluster.netid_seq);

	p.parent_address = node.parent;
	p.hop_count      = node.hop_count;
	p.node_uid       = new_cluster.head_uid;   /* the future head */

	send_packet(&p);

	new_cluster.deadline = k_uptime_get() + NETID_TIMEOUT_MS;
}

static void member_handle_join_request(const struct oz_packet *p)
{
	if (new_cluster.busy && (p->node_uid != new_cluster.head_uid)) {
		PLOG("JOIN_REQUEST from uid=%04X ignored: already serving "
		     "uid=%04X", (unsigned int)p->node_uid,
		     (unsigned int)new_cluster.head_uid);
		return;
	}

	new_cluster.join_seq = p->sequence;

	if (new_cluster.network_id != 0) {
		/* Already a router for this node: the response was lost. */
		PLOG("DUPLICATE JOIN_REQUEST uid=%04X -> resend JOIN_RESPONSE "
		     "for network %u", (unsigned int)p->node_uid,
		     (unsigned int)new_cluster.network_id);
		send_join_response(new_cluster.head_uid, new_cluster.join_seq,
				   MAKE_ADDRESS(new_cluster.network_id,
						HEAD_NODE_ID),
				   JOIN_STATUS_OK);
		return;
	}

	if (new_cluster.busy) {
		PLOG("JOIN_REQUEST uid=%04X: still waiting for NETIDRESP",
		     (unsigned int)p->node_uid);
		return;
	}

	new_cluster.busy     = true;
	new_cluster.head_uid = p->node_uid;
	new_cluster.attempts = 0;
	node.ctrl_seq++;
	new_cluster.netid_seq = node.ctrl_seq;

	PLOG("Not a cluster head: asking root for a new network ID "
	     "for uid=%04X", (unsigned int)p->node_uid);

	send_netid_request();
}

static void new_cluster_timer(int64_t now)
{
	if (!new_cluster.busy || (new_cluster.network_id != 0) ||
	    (now < new_cluster.deadline)) {
		return;
	}

	if (new_cluster.attempts < NETID_MAX_ATTEMPTS) {
		PLOG("NETIDRESP timeout, retransmitting NETIDREQ "
		     "(attempt %u/%u, same seq=%u)",
		     (unsigned int)(new_cluster.attempts + 1),
		     (unsigned int)NETID_MAX_ATTEMPTS,
		     (unsigned int)new_cluster.netid_seq);
		send_netid_request();
		return;
	}

	PLOG("NETIDRESP never arrived: new cluster abandoned");
	memset(&new_cluster, 0, sizeof(new_cluster));
}

static void router_handle_netid_response(const struct oz_packet *p)
{
	if (!new_cluster.busy ||
	    (p->node_uid != new_cluster.head_uid) ||
	    (p->sequence != new_cluster.netid_seq)) {
		PLOG("NETIDRESP ignored: stale or not for my request");
		return;
	}

	if (new_cluster.network_id != 0) {
		PLOG("Duplicate NETIDRESP ignored");
		return;
	}

	if (p->value != JOIN_STATUS_OK) {
		PLOG("Root has no free network ID: JOIN FAILURE for uid=%04X",
		     (unsigned int)new_cluster.head_uid);
		send_join_response(new_cluster.head_uid, new_cluster.join_seq,
				   UNASSIGNED_ADDRESS,
				   JOIN_STATUS_POOL_EXHAUSTED);
		memset(&new_cluster, 0, sizeof(new_cluster));
		return;
	}

	if (!is_valid_address(p->assigned_address) ||
	    (NODE_ID(p->assigned_address) != HEAD_NODE_ID)) {
		diag_invalid++;
		PLOG("INVALID NETIDRESP ignored (assigned=" ADDR_FMT ")",
		     ADDR_ARG(p->assigned_address));
		return;
	}

	new_cluster.network_id = ADDR_NET(p->assigned_address);

	set_state(NODE_ROUTER);

	PLOG("ROUTER between network %u and new network %u "
	     "(cluster head " ADDR_FMT " uid=%04X)",
	     my_network(), (unsigned int)new_cluster.network_id,
	     ADDR_ARG(p->assigned_address),
	     (unsigned int)new_cluster.head_uid);

	send_join_response(new_cluster.head_uid, new_cluster.join_seq,
			   p->assigned_address, JOIN_STATUS_OK);
}


/* =========================================================
 * Message handlers
 * ========================================================= */

static void handle_probe(const struct oz_packet *p, int16_t rssi)
{
	struct oz_packet hb;

	if (!is_joined()) {
		return;
	}

	if (p->source_address != UNASSIGNED_ADDRESS) {
		diag_invalid++;
		PLOG("PROBE ignored: source is not the unassigned address");
		return;
	}

	/* Only answer if we can take this node as a child. */
	if (node.hop_count >= JOIN_HOP_LIMIT) {
		PLOG("PROBE ignored: hop limit, cannot be a parent");
		return;
	}

	if (is_cluster_head() && cluster_is_full()) {
		PLOG("PROBE not answered: cluster %u is full (%u members)",
		     my_network(), (unsigned int)CLUSTER_MEMBER_LIMIT);
		return;
	}

	/* A router already serves one new cluster. */
	if ((node.state == NODE_ROUTER) || new_cluster.busy) {
		return;
	}

	/* Stagger answers a little so several parents do not collide. */
	if (!IS_ROOT) {
		k_sleep(K_MSEC((node.address & 0x07) * 4));
	}

	init_packet(&hb, MESSAGE_TYPE_HEARTBEAT,
		    node.address, UNASSIGNED_ADDRESS,
		    UNASSIGNED_ADDRESS, p->sequence);

	hb.parent_address = node.parent;
	hb.hop_count      = node.hop_count;
	hb.node_uid       = p->node_uid;          /* echo prober's UID */
	hb.value          = rssi;                 /* RSSI of the PROBE */

	send_packet(&hb);
}

/* Parent check: a HEARTBEAT sent straight to one neighbour.
 * The child sends one to its parent every PARENT_CHECK_PERIOD_MS, and
 * the parent answers with one back to the child. */
static void send_heartbeat_to(uint16_t neighbour, uint16_t sequence,
			      int16_t rssi)
{
	struct oz_packet hb;

	init_packet(&hb, MESSAGE_TYPE_HEARTBEAT,
		    node.address, neighbour,
		    neighbour, sequence);

	hb.parent_address = node.parent;
	hb.hop_count      = node.hop_count;
	hb.value          = rssi;

	send_packet(&hb);
}

static void handle_heartbeat(const struct oz_packet *p, int16_t rssi)
{
	if (is_joined()) {
		/* Only parent checks are addressed to a joined node. */
		if (p->destination_address != node.address) {
			return;
		}

		/* From my parent: the answer to my check, it is alive. */
		if (!IS_ROOT && (p->source_address == node.parent)) {
			node.unanswered_checks = 0;
			return;
		}

		/* From a child: it is checking on me, so answer. */
		if (is_valid_address(p->source_address)) {
			send_heartbeat_to(p->source_address, p->sequence, rssi);
		}
		return;
	}

	if (node.state != NODE_PROBING) {
		return;
	}

	if ((p->node_uid != node.uid) || (p->sequence != node.ctrl_seq)) {
		PLOG("HEARTBEAT ignored: stale or for another probe");
		return;
	}

	if (!is_valid_address(p->source_address)) {
		diag_invalid++;
		PLOG("HEARTBEAT ignored: invalid source");
		return;
	}

#if TEST_IGNORE_ROOT_HEARTBEAT
	if (p->source_address == ROOT_ADDRESS) {
		PLOG("TEST: root HEARTBEAT ignored");
		return;
	}
#endif

	if (p->hop_count >= JOIN_HOP_LIMIT) {
		PLOG("HEARTBEAT ignored: sender is not an eligible parent");
		return;
	}

	candidate_add(p, rssi);
}

/* The selected parent handles the request itself:
 *   cluster head (or root) -> gives out an address in its network
 *   plain member           -> asks the root for a new network ID */
static void handle_join_request(const struct oz_packet *p)
{
	if (!is_joined()) {
		return;
	}

	if ((p->source_address != UNASSIGNED_ADDRESS) ||
	    (p->node_uid == 0) ||
	    (p->parent_address != node.address)) {
		diag_invalid++;
		PLOG("INVALID JOIN_REQUEST ignored");
		return;
	}

	if (is_cluster_head()) {
		head_handle_join_request(p);
	} else {
		member_handle_join_request(p);
	}
}

/* JOIN_RESPONSE with status NOT_REGISTERED: routed by destination
 * address toward a registered node its cluster head does not know. */
static void handle_not_registered(const struct oz_packet *p)
{
	if (!is_joined() || IS_ROOT ||
	    (p->link_destination != node.address)) {
		return;
	}

	if (p->destination_address == node.address) {
		if (p->node_uid == node.uid) {
			enter_unregistered("cluster head does not hold this "
					   "address for us (NOT_REGISTERED)",
					   500);
		}
		/* Another node with the same (stale) address: not for us. */
		return;
	}

	forward_down(p);
}

static void handle_join_response(const struct oz_packet *p)
{
	if (p->value == JOIN_STATUS_NOT_REGISTERED) {
		handle_not_registered(p);
		return;
	}

	/* Always sent one hop, to a joining node identified by UID. */
	if ((p->link_destination != UNASSIGNED_ADDRESS) ||
	    (p->node_uid != node.uid)) {
		return;
	}

	if (node.state == NODE_WAITING_FOR_JOIN_RESPONSE) {
		if ((p->sequence != node.join_seq) ||
		    (p->parent_address != node.selected.address)) {
			PLOG("JOIN_RESPONSE ignored: stale sequence "
			     "or wrong parent");
			return;
		}

		accept_join_response(p);

	} else if (is_joined() && !IS_ROOT &&
		   (p->sequence == node.join_seq) &&
		   (p->assigned_address == node.address)) {
		PLOG("DUPLICATE JOIN_RESPONSE -> resend JOIN_ACKNOWLEDGE");
		send_join_ack();
	}
}

static void handle_join_ack(const struct oz_packet *p)
{
	if (!is_joined()) {
		return;
	}

	route_learn(p->source_address, p->link_source);

	/* Not for me: a router passing a new cluster head's ACK up to
	 * the root. */
	if (!IS_ROOT && (p->destination_address != node.address)) {
		forward_packet(p, node.parent);
		return;
	}

	if (IS_ROOT && (NODE_ID(p->assigned_address) == HEAD_NODE_ID)) {
		root_handle_network_ack(p);
	} else if (is_cluster_head()) {
		head_handle_join_ack(p);
	}
}

static void handle_data(const struct oz_packet *p)
{
	if (!is_joined()) {
		return;
	}

	route_learn(p->source_address, p->link_source);

	/* The cluster head of the sender's network checks it is a
	 * known member. */
	if (is_cluster_head() &&
	    (ADDR_NET(p->source_address) == my_network()) &&
	    !head_check_member_data(p)) {
		return;
	}

	if (IS_ROOT) {
		root_record_data(p);
	} else {
		forward_packet(p, node.parent);
	}
}

/* NETIDREQ travels up to the root; every hop learns the way back. */
static void handle_netid_request(const struct oz_packet *p)
{
	if (!is_joined()) {
		return;
	}

	route_learn(p->source_address, p->link_source);

	if (IS_ROOT) {
		root_handle_netid_request(p);
	} else {
		forward_packet(p, node.parent);
	}
}

/* NETIDRESP travels down to the requesting member (future router). */
static void handle_netid_response(const struct oz_packet *p)
{
	if (!is_joined() || IS_ROOT) {
		return;
	}

	if (p->destination_address == node.address) {
		router_handle_netid_response(p);
		return;
	}

	forward_down(p);
}


/* =========================================================
 * Packet-aware receiver (RSSI from the original net_pkt)
 *
 * The frame is copied into a message queue so all protocol
 * processing happens in the application thread.
 * ========================================================= */

static void packet_receive_callback(
	struct net_context *context,
	struct net_pkt *pkt,
	union net_ip_header *ip_hdr,
	union net_proto_header *proto_hdr,
	int status,
	void *user_data)
{
	struct received_frame frame;
	struct net_linkaddr *source;
	size_t length;

	ARG_UNUSED(context);
	ARG_UNUSED(ip_hdr);
	ARG_UNUSED(proto_hdr);
	ARG_UNUSED(user_data);

	if ((status != 0) || (pkt == NULL)) {
		if (pkt != NULL) {
			net_pkt_unref(pkt);
		}
		return;
	}

	memset(&frame, 0, sizeof(frame));
	frame.rssi_dbm = net_pkt_ieee802154_rssi_dbm(pkt);
	frame.mac_source = 0xffff;

	source = net_pkt_lladdr_src(pkt);
	if ((source != NULL) &&
	    (source->len == IEEE802154_SHORT_ADDR_LENGTH)) {
		frame.mac_source = sys_get_be16(source->addr);
	}

	length = net_pkt_get_len(pkt);
	if (length > sizeof(frame.data)) {
		length = sizeof(frame.data);
	}

	net_pkt_cursor_init(pkt);
	if (net_pkt_read(pkt, frame.data, length) == 0) {
		frame.length = length;

		if (k_msgq_put(&receive_queue, &frame, K_NO_WAIT) != 0) {
			LOG_WRN("RX queue full; packet dropped");
		}
	}

	net_pkt_unref(pkt);
}

static int create_receive_context(void)
{
	struct sockaddr_ll local_addr;
	int ret;

	printk("Calling net_context_get()...\n");
	ret = net_context_get(AF_PACKET,
			      SOCK_DGRAM,
			      ETH_P_IEEE802154,
			      &receive_context);

	if (ret != 0) {
		LOG_ERR("net_context_get() failed: %d", ret);
		return ret;
	}
	printk("net_context_get() returned: %d\n", ret);

	/* Match Zephyr's packet-socket setup: register once when
	 * the context is created and again after it is bound.
	 */
	ret = net_context_recv(receive_context,
			       packet_receive_callback,
			       K_NO_WAIT,
			       NULL);

	if (ret != 0) {
		LOG_ERR("Initial net_context_recv() failed: %d", ret);
		net_context_put(receive_context);
		receive_context = NULL;
		return ret;
	}

	memset(&local_addr, 0, sizeof(local_addr));
	local_addr.sll_family = AF_PACKET;
	local_addr.sll_protocol = htons(ETH_P_IEEE802154);
	local_addr.sll_ifindex = net_if_get_by_iface(iface);

	printk("Calling net_context_bind()...\n");
	ret = net_context_bind(receive_context,
			       (const struct sockaddr *)&local_addr,
			       sizeof(local_addr));

	if (ret != 0) {
		LOG_ERR("net_context_bind() failed: %d", ret);
		net_context_put(receive_context);
		receive_context = NULL;
		return ret;
	}
	printk("net_context_bind() returned: %d\n", ret);

	printk("Calling net_context_recv()...\n");
	ret = net_context_recv(receive_context,
			       packet_receive_callback,
			       K_NO_WAIT,
			       NULL);

	if (ret != 0) {
		LOG_ERR("net_context_recv() failed: %d", ret);
		net_context_put(receive_context);
		receive_context = NULL;
		return ret;
	}
	printk("net_context_recv() returned: %d\n", ret);

	LOG_INF("Packet-aware receiver context created");
	return 0;
}


/* =========================================================
 * Frame dispatcher
 * ========================================================= */

/* Frames are MAC-broadcast, so a node sees many frames meant for
 * others.  Only frames addressed to this node (at the application
 * layer) are traced and processed. */
static bool frame_is_relevant(const struct oz_packet *p)
{
	bool registered = is_joined();

	if (p->link_destination == BROADCAST_ADDRESS) {
		return registered;                  /* PROBE */
	}

	if (p->link_destination == UNASSIGNED_ADDRESS) {
		return p->node_uid == node.uid;     /* HEARTBEAT / RESPONSE */
	}

	return registered && (p->link_destination == node.address);
}

static void process_frame(const struct received_frame *frame)
{
	struct oz_packet p;
	int ret;

	ret = deserialize_packet(frame->data, frame->length, &p);

	if (ret != 0) {
		diag_invalid++;
		PLOG("INVALID packet ignored: %s (len=%u, mac_src=0x%04X, "
		     "invalid_total=%u)",
		     invalid_reason(ret), (unsigned int)frame->length,
		     (unsigned int)frame->mac_source,
		     (unsigned int)diag_invalid);
		return;
	}

	if (!frame_is_relevant(&p)) {
		return;
	}

	trace_packet("RX", &p, frame->rssi_dbm);

	switch (p.message_type) {
	case MESSAGE_TYPE_PROBE:
		handle_probe(&p, frame->rssi_dbm);
		break;

	case MESSAGE_TYPE_HEARTBEAT:
		handle_heartbeat(&p, frame->rssi_dbm);
		break;

	case MESSAGE_TYPE_JOIN_REQUEST:
		handle_join_request(&p);
		break;

	case MESSAGE_TYPE_JOIN_RESPONSE:
		handle_join_response(&p);
		break;

	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		handle_join_ack(&p);
		break;

	case MESSAGE_TYPE_DATA:
		handle_data(&p);
		break;

	case MESSAGE_TYPE_NETIDREQ:
		handle_netid_request(&p);
		break;

	case MESSAGE_TYPE_NETIDRESP:
		handle_netid_response(&p);
		break;

	default:
		break;
	}
}


/* =========================================================
 * Timers
 * ========================================================= */

#if TEST_SEND_INVALID_PACKETS
static void send_invalid_test_packets(void)
{
	struct oz_packet p;
	uint8_t buffer[OZ_PACKET_SIZE];

	init_packet(&p, MESSAGE_TYPE_DATA,
		    node.address, ROOT_ADDRESS, node.parent, 0xFFF0);
	serialize_packet(&p, buffer);

	buffer[0] = 'X';                       /* bad signature */
	PLOG("TEST: sending frame with bad signature");
	send_raw(buffer, sizeof(buffer));

	k_sleep(K_MSEC(200));

	serialize_packet(&p, buffer);
	buffer[2] = PROTOCOL_VERSION + 1;      /* bad version   */
	PLOG("TEST: sending frame with bad protocol version");
	send_raw(buffer, sizeof(buffer));
}
#endif

/* Parent check and sensor data: every joined node except the root. */
static void joined_node_timers(int64_t now)
{
	if (now >= node.next_check) {
		if (node.unanswered_checks >= PARENT_LOSS_LIMIT) {
			PLOG("PARENT LOST: " ADDR_FMT " did not answer "
			     "the last %u checks",
			     ADDR_ARG(node.parent),
			     (unsigned int)PARENT_LOSS_LIMIT);
			enter_unregistered("parent lost, rejoining", 0);
			return;
		}

		node.next_check = now + PARENT_CHECK_PERIOD_MS;
		node.ctrl_seq++;
		send_heartbeat_to(node.parent, node.ctrl_seq,
				  IEEE802154_MAC_RSSI_DBM_UNDEFINED);
		node.unanswered_checks++;
	}

	if (now >= node.next_data) {
		node.next_data = now + TX_PERIOD_MS;
		send_sensor_data();

#if TEST_SEND_INVALID_PACKETS
		static bool invalid_sent;

		if (!invalid_sent && (node.data_seq == 3)) {
			invalid_sent = true;
			send_invalid_test_packets();
		}
#endif
	}
}

static void service_timers(void)
{
	int64_t now = k_uptime_get();

	if (is_cluster_head()) {
		head_service_timers(now);
	}

	if (IS_ROOT) {
		return;
	}

	switch (node.state) {
	case NODE_UNREGISTERED:
		if (now >= node.deadline) {
			start_probing();
		}
		break;

	case NODE_PROBING:
		if (now >= node.deadline) {
			probe_window_expired();
		}
		break;

	case NODE_WAITING_FOR_JOIN_RESPONSE:
		if (now >= node.deadline) {
			join_response_timeout();
		}
		break;

	case NODE_REGISTERED:
		new_cluster_timer(now);
		joined_node_timers(now);
		break;

	case NODE_CLUSTERHEAD:
	case NODE_ROUTER:
		joined_node_timers(now);
		break;
	}
}


/* =========================================================
 * Node / root main loop
 * ========================================================= */

static void node_init(void)
{
	memset(&node, 0, sizeof(node));
	memset(records, 0, sizeof(records));
	memset(routes, 0, sizeof(routes));
	memset(networks, 0, sizeof(networks));
	memset(data_records, 0, sizeof(data_records));
	memset(&new_cluster, 0, sizeof(new_cluster));

	node.uid = make_node_uid();

#if NODE_ROLE == ROLE_ROOT
	/* The root is the cluster head of network 1. */
	node.address   = ROOT_ADDRESS;
	node.parent    = UNASSIGNED_ADDRESS;   /* the root has no parent */
	node.hop_count = 0;
	node.state     = NODE_CLUSTERHEAD;

	PLOG("Root starts with address " ADDR_FMT " (state=%s)",
	     ADDR_ARG(node.address), state_name(node.state));
#else
	node.address = UNASSIGNED_ADDRESS;
	node.parent  = UNASSIGNED_ADDRESS;
	node.state   = NODE_UNREGISTERED;

	/* Random starting sequence so a rebooted node does not repeat the
	 * JOIN_REQUEST sequence the root still has on record (which would
	 * look like a duplicate request). */
	node.ctrl_seq = (uint16_t)sys_rand32_get();

	PLOG("Node UID=%04X, address " ADDR_FMT " (unassigned), seq start=%u",
	     (unsigned int)node.uid, ADDR_ARG(node.address),
	     (unsigned int)node.ctrl_seq);

	/* Spread the first probe of simultaneously powered nodes. */
	enter_unregistered("boot", 200 + (node.uid % 8) * 100);
#endif
}

/* The TX socket is bound to the interface, so Zephyr also queues a copy
 * of every received frame on it.  Frames are read through the
 * net_context callback instead, so discard those copies; left unread
 * they hold RX buffers until the pool runs out and reception stops. */
static void drain_packet_socket(void)
{
	uint8_t scratch[IEEE802154_MTU];

	while (zsock_recv(packet_socket, scratch, sizeof(scratch),
			  ZSOCK_MSG_DONTWAIT) > 0) {
	}
}

static void run_protocol(void)
{
	struct received_frame frame;

	LOG_INF("Protocol started (%s)", role_name());

	while (1) {
		int ret = k_msgq_get(&receive_queue, &frame,
				     K_MSEC(MAIN_POLL_MS));

		if (ret == 0) {
			process_frame(&frame);
		}

		drain_packet_socket();

		service_timers();
	}
}


/* =========================================================
 * Main
 * ========================================================= */

int main(void)
{
	int ret;

	LOG_INF("");
	LOG_INF("========================================");
	LOG_INF("OzturkLab IEEE 802.15.4 data-collection tree");
	LOG_INF("Role       : %s", role_name());
	LOG_INF("Channel    : %u", IEEE802154_CHANNEL);
	LOG_INF("PAN ID     : 0x%04X", IEEE802154_PAN_ID);
	LOG_INF("TX Power   : %d dBm", IEEE802154_TX_POWER_DBM);
	LOG_INF("MAC Addr   : 0x%04X", LOCAL_SHORT_ADDR);
	LOG_INF("OZ Payload : %u bytes", OZ_PACKET_SIZE);
	LOG_INF("========================================");

	/* Configure IEEE 802.15.4 radio / MAC */
	ret = configure_ieee802154();
	if (ret) {
		LOG_ERR("IEEE 802.15.4 setup failed: %d", ret);
		return ret;
	}

	/* Every node both transmits and receives. */
	ret = create_packet_socket();
	if (ret) {
		LOG_ERR("Packet socket setup failed: %d", ret);
		return 0;
	}

	ret = create_receive_context();
	if (ret) {
		LOG_ERR("Receiver context setup failed: %d", ret);
		return 0;
	}

	node_init();

	run_protocol();

	return 0;
}
