/*
 * OzturkLab nRF52840
 *
 * IEEE 802.15.4 fixed-channel point-to-point experiment
 *
 * One source file supports:
 *
 *      ROLE_SENDER
 *      ROLE_RECEIVER
 *
 * Topology:
 *
 *      Sender                         Receiver
 *      0x0002   ------------------->  0x0003
 *
 * Channel : 15
 * PAN ID  : 0x1234
 *
 * Zephyr / NCS:
 *      nRF Connect SDK 3.4.0
 *      Zephyr 4.4.0
 *
 * Application uses AF_PACKET + SOCK_DGRAM.
 *
 * The IEEE 802.15.4 L2 constructs/parses the MAC header.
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

#define ROLE_SENDER       1
#define ROLE_RECEIVER     2


/*
 * Change ONLY this line for each board:
 *
 * ROLE_SENDER
 * ROLE_RECEIVER
 */

#define NODE_ROLE         ROLE_SENDER


/* =========================================================
 * IEEE 802.15.4 configuration
 * ========================================================= */

#define IEEE802154_CHANNEL       15
#define IEEE802154_PAN_ID        0x1234

/* Select the requested radio transmit power in dBm.
 * Common nRF52840 settings are:
 *  8, 7, 6, 5, 4, 3, 2, 0,
 * -4, -8, -12, -16, -20, -40
 */
#define IEEE802154_TX_POWER_DBM   0


/* =========================================================
 * Short addresses
 * ========================================================= */

#define SENDER_ADDR              0x0002
#define RECEIVER_ADDR            0x0003


/* =========================================================
 * Application protocol
 * ========================================================= */

#define PROTOCOL_VERSION         1
#define MESSAGE_TYPE_DATA        1
#define MESSAGE_TYPE_BATCH_END   2
#define PACKETS_PER_BATCH        100
#define BATCH_END_RETRIES        3
#define BATCH_END_RETRY_MS       100

#define TX_PERIOD_MS             1000

#define RX_QUEUE_DEPTH           4
#define RX_WAIT_TIMEOUT_SECONDS  110

/* =========================================================
 * Application payload
 *
 * 12 bytes total
 *
 * Byte  0-1   Signature "OZ"
 * Byte  2     Version
 * Byte  3     Message type
 * Byte  4-5   Original source
 * Byte  6-7   Final destination
 * Byte  8-9   User/sensor value
 * Byte  10-11 Sequence
 *
 * Multi-byte application fields are serialized explicitly
 * as little endian.
 * ========================================================= */

#define OZ_PACKET_SIZE   12


struct oz_packet {

	uint8_t signature[2];

	uint8_t version;
	uint8_t message_type;

	uint16_t source_id;
	uint16_t destination_id;

	int16_t value;

	uint16_t sequence;
};


/* =========================================================
 * Role-specific local address
 * ========================================================= */

#if NODE_ROLE == ROLE_SENDER

#define LOCAL_SHORT_ADDR     SENDER_ADDR

#elif NODE_ROLE == ROLE_RECEIVER

#define LOCAL_SHORT_ADDR     RECEIVER_ADDR

#else

#error "Invalid NODE_ROLE"

#endif


/* =========================================================
 * Globals
 * ========================================================= */

static struct net_if *iface;

static int packet_socket = -1;

#if NODE_ROLE == ROLE_RECEIVER
static struct net_context *receive_context;

struct received_frame {
	uint8_t data[IEEE802154_MTU];
	size_t length;
	uint16_t mac_source;
	int16_t rssi_dbm;
};

K_MSGQ_DEFINE(receive_queue,
	      sizeof(struct received_frame),
	      RX_QUEUE_DEPTH,
	      4);
#endif


/*
 * Used by sender only.
 */
static uint16_t tx_sequence = 1;


/* =========================================================
 * Role name
 * ========================================================= */

static const char *role_name(void)
{
#if NODE_ROLE == ROLE_SENDER

	return "SENDER";

#elif NODE_ROLE == ROLE_RECEIVER

	return "RECEIVER";

#else

	return "UNKNOWN";

#endif
}


/* =========================================================
 * Print application packet
 * ========================================================= */

static void print_packet(
	const char *title,
	const struct oz_packet *packet)
{
	unsigned int source =
		packet->source_id;

	unsigned int destination =
		packet->destination_id;

	unsigned int sequence =
		packet->sequence;

	unsigned int version =
		packet->version;

	unsigned int type =
		packet->message_type;

	int value =
		packet->value;


	LOG_INF("--------------------------------");

	LOG_INF("%s", title);

	LOG_INF(
		"Version       = %u",
		version
	);

	LOG_INF(
		"Message Type  = %u",
		type
	);

	LOG_INF(
		"Source        = 0x%04X",
		source
	);

	LOG_INF(
		"Destination   = 0x%04X",
		destination
	);

	LOG_INF(
		"Value         = %d",
		value
	);

	LOG_INF(
		"Sequence      = %u",
		sequence
	);

	LOG_INF("--------------------------------");
}


/* =========================================================
 * Serialize OZ application packet
 * ========================================================= */

static void serialize_packet(
	const struct oz_packet *packet,
	uint8_t buffer[OZ_PACKET_SIZE])
{
	buffer[0] =
		packet->signature[0];

	buffer[1] =
		packet->signature[1];

	buffer[2] =
		packet->version;

	buffer[3] =
		packet->message_type;


	sys_put_le16(
		packet->source_id,
		&buffer[4]
	);


	sys_put_le16(
		packet->destination_id,
		&buffer[6]
	);


	sys_put_le16(
		(uint16_t)packet->value,
		&buffer[8]
	);


	sys_put_le16(
		packet->sequence,
		&buffer[10]
	);
}


/* =========================================================
 * Deserialize OZ application packet
 * ========================================================= */

static bool deserialize_packet(
	const uint8_t *buffer,
	size_t length,
	struct oz_packet *packet)
{
	/* -----------------------------------------------------
	 * Exact application payload length required
	 * ----------------------------------------------------- */

	if (length != OZ_PACKET_SIZE) {

		return false;
	}


	/* -----------------------------------------------------
	 * Signature
	 * ----------------------------------------------------- */

	if ((buffer[0] != 'O') ||
	    (buffer[1] != 'Z')) {

		return false;
	}


	packet->signature[0] =
		buffer[0];

	packet->signature[1] =
		buffer[1];


	packet->version =
		buffer[2];

	packet->message_type =
		buffer[3];


	packet->source_id =
		sys_get_le16(
			&buffer[4]
		);


	packet->destination_id =
		sys_get_le16(
			&buffer[6]
		);


	packet->value =
		(int16_t)sys_get_le16(
			&buffer[8]
		);


	packet->sequence =
		sys_get_le16(
			&buffer[10]
		);


	/* -----------------------------------------------------
	 * Version validation
	 * ----------------------------------------------------- */

	if (packet->version !=
	    PROTOCOL_VERSION) {

		return false;
	}


	return true;
}


/* =========================================================
 * Configure IEEE 802.15.4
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

    ret = net_mgmt(
        NET_REQUEST_IEEE802154_SET_CHANNEL,
        iface,
        &value,
        sizeof(value)
    );

    if (ret) {
        LOG_ERR("SET_CHANNEL failed: %d", ret);
        return ret;
    }

    LOG_INF("Channel     = %u", IEEE802154_CHANNEL);

    /* PAN ID */
    value = IEEE802154_PAN_ID;

    ret = net_mgmt(
        NET_REQUEST_IEEE802154_SET_PAN_ID,
        iface,
        &value,
        sizeof(value)
    );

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

    ret = net_mgmt(
        NET_REQUEST_IEEE802154_SET_TX_POWER,
        iface,
        &tx_power_dbm,
        sizeof(tx_power_dbm)
    );

    if (ret) {
        LOG_ERR(
            "SET_TX_POWER (%d dBm) failed: %d",
            IEEE802154_TX_POWER_DBM,
            ret
        );
        return ret;
    }

    LOG_INF("TX Power    = %d dBm", IEEE802154_TX_POWER_DBM);

    /* Short address: do this last because it establishes association. */
    value = LOCAL_SHORT_ADDR;

    ret = net_mgmt(
        NET_REQUEST_IEEE802154_SET_SHORT_ADDR,
        iface,
        &value,
        sizeof(value)
    );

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

/* =========================================================
 * Create AF_PACKET / SOCK_DGRAM socket
 *
 * Important:
 *
 * SOCK_DGRAM means the application supplies only the
 * application payload.
 *
 * Zephyr's IEEE 802.15.4 L2 generates the MAC header.
 * ========================================================= */

static int create_packet_socket(void)
{
	struct sockaddr_ll local_addr;

	int ret;


	/* -----------------------------------------------------
	 * Create IEEE 802.15.4 packet socket
	 * ----------------------------------------------------- */

	packet_socket =
		zsock_socket(
			AF_PACKET,
			SOCK_DGRAM,
			htons(ETH_P_IEEE802154)
		);


	if (packet_socket < 0) {

		LOG_ERR(
			"socket() failed, errno=%d",
			errno
		);

		return -errno;
	}


	LOG_INF(
		"AF_PACKET SOCK_DGRAM created"
	);


	/* -----------------------------------------------------
	 * Bind socket to our IEEE 802.15.4 interface
	 * ----------------------------------------------------- */

	memset(
		&local_addr,
		0,
		sizeof(local_addr)
	);


	local_addr.sll_family =
		AF_PACKET;


	local_addr.sll_protocol =
		htons(ETH_P_IEEE802154);


	local_addr.sll_ifindex =
		net_if_get_by_iface(iface);


	ret =
		zsock_bind(
			packet_socket,
			(const struct sockaddr *)&local_addr,
			sizeof(local_addr)
		);


	if (ret < 0) {

		LOG_ERR(
			"bind() failed, errno=%d",
			errno
		);

		zsock_close(
			packet_socket
		);

		packet_socket = -1;

		return -errno;
	}


	LOG_INF(
		"Packet socket bound to interface %d",
		local_addr.sll_ifindex
	);


	return 0;
}


/* =========================================================
 * Send application packet
 *
 * mac_destination is the IEEE 802.15.4 MAC destination.
 * ========================================================= */

static int send_oz_packet(
	const struct oz_packet *packet,
	uint16_t mac_destination)
{
	struct sockaddr_ll destination;

	uint8_t buffer[OZ_PACKET_SIZE];

	ssize_t sent;


	/* -----------------------------------------------------
	 * Serialize application payload
	 * ----------------------------------------------------- */

	serialize_packet(
		packet,
		buffer
	);


	/* -----------------------------------------------------
	 * Build destination link-layer address
	 *
	 * Zephyr packet/L2 addresses are represented in
	 * network/big-endian order at this interface.
	 * ----------------------------------------------------- */

	memset(
		&destination,
		0,
		sizeof(destination)
	);


	destination.sll_family =
		AF_PACKET;


	destination.sll_protocol =
		htons(ETH_P_IEEE802154);


	destination.sll_ifindex =
		net_if_get_by_iface(iface);


	destination.sll_halen =
		IEEE802154_SHORT_ADDR_LENGTH;


	sys_put_be16(
		mac_destination,
		destination.sll_addr
	);


	/* -----------------------------------------------------
	 * Send application payload.
	 *
	 * IEEE 802.15.4 L2 creates the MAC frame.
	 * ----------------------------------------------------- */

	printk("TX RAW: ");

	for (int i = 0; i < OZ_PACKET_SIZE; i++) {
		printk("%02X ", buffer[i]);
	}
	printk("\n");

	sent =
		zsock_sendto(
			packet_socket,
			buffer,
			sizeof(buffer),
			0,
			(const struct sockaddr *)&destination,
			sizeof(destination)
		);


	LOG_INF(
		"sendto() returned %d",(int)sent
	);


	if (sent < 0) {

		LOG_ERR(
			"sendto() failed, errno=%d",
			errno
		);

		return -errno;
	}


	if (sent != OZ_PACKET_SIZE) {

		LOG_ERR(
			"Short TX: %d bytes",
			(int)sent
		);

		return -EIO;
	}


	LOG_INF(
		"MAC TX -> 0x%04X, payload=%d bytes",
		mac_destination,
		(int)sent
	);


	return 0;
}


/* =========================================================
 * Receive one application packet
 *
 * SOCK_DGRAM strips the IEEE 802.15.4 MAC header, so the
 * receive buffer contains the application payload.
 * ========================================================= */

static int receive_oz_packet(
    struct oz_packet *packet,
    uint16_t *mac_source,
    int8_t *rssi_dbm)
{
    struct sockaddr_ll source;
    socklen_t source_len = sizeof(source);

    uint8_t buffer[IEEE802154_MTU];

    ssize_t received;

    memset(
        &source,
        0,
        sizeof(source)
    );

    LOG_INF("Before calling packet receive");

	received = zsock_recvfrom(
    	packet_socket,
    	buffer,
    	sizeof(buffer),
    	0,
    	(const struct sockaddr *)&source,
    	&source_len
	);

if (received < 0) {
    LOG_ERR(
        "recvfrom() failed, errno=%d",
        errno
    );

    return -errno;
}

/* AF_PACKET recvfrom() does not expose packet RSSI metadata. */
if (rssi_dbm != NULL) {
    *rssi_dbm = INT8_MAX;
}

LOG_INF(
    "Packet received with size %d",
    (int)received
);

printk("RX: ");

int dump_len = received;

if (dump_len > 20) {
    dump_len = 20;
}

for (int i = 0; i < dump_len; i++) {
    printk("%02X ", buffer[i]);
}

printk("\n");


    if (received < 0) {

        LOG_ERR(
            "recvfrom() failed, errno=%d",
            errno
        );

        return -errno;
    }

    /*
     * Ignore anything that is not our OZ packet.
     */
    if (received != OZ_PACKET_SIZE) {

        LOG_INF(
            "Ignoring packet length %d, expected %d",
            (int)received,
            OZ_PACKET_SIZE
        );

        return -EMSGSIZE;
    }

    if (!deserialize_packet(
            buffer,
            received,
            packet)) {

        LOG_INF(
            "Non-OZ packet ignored"
        );

        return -EINVAL;
    }

    /*
     * Recover MAC source short address when available.
     */
    if ((mac_source != NULL) &&
        (source.sll_halen ==
         IEEE802154_SHORT_ADDR_LENGTH)) {

        *mac_source =
            sys_get_be16(
                source.sll_addr
            );

    } else if (mac_source != NULL) {

        *mac_source = 0xffff;
    }

    return 0;
}


#if NODE_ROLE == ROLE_RECEIVER
/* =========================================================
 * Packet-aware receiver
 *
 * The callback receives Zephyr's original net_pkt, allowing
 * RSSI to be read from the metadata for that exact frame.
 * The frame is copied into a message queue so processing and
 * logging occur in the application thread.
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
	    (source->addr != NULL) &&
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
	ret = net_context_get(
		AF_PACKET,
		SOCK_DGRAM,
		ETH_P_IEEE802154,
		&receive_context
	);

	if (ret != 0) {
		LOG_ERR("net_context_get() failed: %d", ret);
		return ret;
	}
	printk("net_context_get() returned: %d\n", ret);

	/* Match Zephyr's packet-socket setup: register once when
	 * the context is created and again after it is bound.
	 */
	ret = net_context_recv(
		receive_context,
		packet_receive_callback,
		K_NO_WAIT,
		NULL
	);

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
	ret = net_context_bind(
		receive_context,
		(const struct sockaddr *)&local_addr,
		sizeof(local_addr)
	);

	if (ret != 0) {
		LOG_ERR("net_context_bind() failed: %d", ret);
		net_context_put(receive_context);
		receive_context = NULL;
		return ret;
	}
	printk("net_context_bind() returned: %d\n", ret);

	printk("Calling net_context_recv()...\n");
	ret = net_context_recv(
		receive_context,
		packet_receive_callback,
		K_NO_WAIT,
		NULL
	);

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
#endif


/* =========================================================
 * Sender role
 * ========================================================= */

#if NODE_ROLE == ROLE_SENDER

static void run_sender(void)
{
	struct oz_packet packet;

	int16_t value =
		100;

	int ret;


	LOG_INF(
		"Sender started"
	);


	LOG_INF(
		"Destination = 0x%04X",
		RECEIVER_ADDR
	);


	for (uint16_t packet_index = 0;
	     packet_index < PACKETS_PER_BATCH;
	     packet_index++) {


		/* -------------------------------------------------
		 * Build source packet
		 * ------------------------------------------------- */

		memset(
			&packet,
			0,
			sizeof(packet)
		);


		packet.signature[0] =
			'O';

		packet.signature[1] =
			'Z';


		packet.version =
			PROTOCOL_VERSION;


		packet.message_type =
			MESSAGE_TYPE_DATA;


		packet.source_id =
			SENDER_ADDR;


		packet.destination_id =
			RECEIVER_ADDR;


		packet.value =
			value;


		packet.sequence =
			tx_sequence++;


		print_packet(
			"SENDER TX",
			&packet
		);


		/* -------------------------------------------------
		 * MAC destination = receiver
		 * ------------------------------------------------- */

		ret =
			send_oz_packet(
				&packet,
				RECEIVER_ADDR
			);


		if (ret) {

			LOG_ERR(
				"Sender transmission failed: %d",
				ret
			);
		}


		value++;


		if (packet_index + 1 < PACKETS_PER_BATCH) {
			k_sleep(K_MSEC(TX_PERIOD_MS));
		}
	}

	memset(&packet, 0, sizeof(packet));
	packet.signature[0] = 'O';
	packet.signature[1] = 'Z';
	packet.version = PROTOCOL_VERSION;
	packet.message_type = MESSAGE_TYPE_BATCH_END;
	packet.source_id = SENDER_ADDR;
	packet.destination_id = RECEIVER_ADDR;
	packet.sequence = PACKETS_PER_BATCH;

	for (int retry = 0; retry < BATCH_END_RETRIES; retry++) {
		ret = send_oz_packet(&packet, RECEIVER_ADDR);
		if (ret != 0) {
			LOG_ERR("Batch-end marker transmission failed: %d", ret);
		}
		if (retry + 1 < BATCH_END_RETRIES) {
			k_sleep(K_MSEC(BATCH_END_RETRY_MS));
		}
	}

	LOG_INF("Measurement batch complete: %u data packets", PACKETS_PER_BATCH);
}

#endif


/* =========================================================
 * Receiver role
 * ========================================================= */

#if NODE_ROLE == ROLE_RECEIVER

/* =========================================================
 * Message Processing
 * ========================================================= */

static void process_probe(const struct oz_packet *message)
{
    LOG_INF("probe processed");
}

static void process_message(const struct oz_packet *message)
{
    /* Byte 3 is the message type. 1 = Probe */
    if (message->message_type == 1) {
        process_probe(message);
    }
}

static uint32_t integer_sqrt(uint64_t value)
{
	uint64_t result = 0;
	uint64_t bit = (uint64_t)1 << 62;

	while (bit > value) {
		bit >>= 2;
	}

	while (bit != 0) {
		if (value >= result + bit) {
			value -= result + bit;
			result = (result >> 1) + bit;
		} else {
			result >>= 1;
		}
		bit >>= 2;
	}

	return (uint32_t)result;
}

static void print_dbm_hundredths(int32_t value)
{
	uint32_t absolute_value = (uint32_t)(value < 0 ? -value : value);

	printk("%s%u.%02u", value < 0 ? "-" : "",
	       absolute_value / 100, absolute_value % 100);
}

static void print_batch_summary(uint32_t received_count,
				int32_t rssi_sum_dbm,
				int64_t rssi_sum_squares,
				int16_t rssi_min_dbm,
				int16_t rssi_max_dbm,
				uint32_t rssi_sample_count)
{
	uint32_t lost_count = PACKETS_PER_BATCH - received_count;
	int32_t mean_hundredths;
	int64_t variance_numerator;
	uint64_t variance_hundredths_squared;
	uint32_t stddev_hundredths;

	printk("MEASUREMENT,%u,%u,%u,", PACKETS_PER_BATCH,
	       received_count, lost_count);

	if (rssi_sample_count == 0) {
		printk("NA,NA,NA,NA,0\n");
		return;
	}

	mean_hundredths = (rssi_sum_dbm * 100) / (int32_t)rssi_sample_count;
	variance_numerator =
		((int64_t)rssi_sample_count * rssi_sum_squares) -
		((int64_t)rssi_sum_dbm * rssi_sum_dbm);
	variance_hundredths_squared =
		((uint64_t)variance_numerator * 10000U) /
		((uint64_t)rssi_sample_count * rssi_sample_count);
	stddev_hundredths = integer_sqrt(variance_hundredths_squared);

	print_dbm_hundredths(mean_hundredths);
	printk(",%d,%d,", rssi_min_dbm, rssi_max_dbm);
	print_dbm_hundredths((int32_t)stddev_hundredths);
	printk(",%u\n", rssi_sample_count);
}


static void run_receiver(void)
{
	struct oz_packet packet;
	struct received_frame frame;
	int ret;
	uint8_t received_bitmap[(PACKETS_PER_BATCH + 7) / 8] = { 0 };
	uint32_t received_count = 0;
	int32_t rssi_sum_dbm = 0;
	int64_t rssi_sum_squares = 0;
	int16_t rssi_min_dbm = INT16_MAX;
	int16_t rssi_max_dbm = INT16_MIN;
	uint32_t rssi_sample_count = 0;
	bool batch_active = false;

	LOG_INF("Receiver started");
	LOG_INF("Waiting for packets...");
	printk("MEASUREMENT,sent,received,lost,mean_rssi_dbm,min_rssi_dbm,max_rssi_dbm,stddev_rssi_dbm,rssi_samples\n");

	while (1) {
		ret = k_msgq_get(&receive_queue, &frame,
				 K_SECONDS(RX_WAIT_TIMEOUT_SECONDS));

		if (ret == -EAGAIN) {
			if (batch_active) {
				print_batch_summary(received_count, rssi_sum_dbm,
						    rssi_sum_squares, rssi_min_dbm,
						    rssi_max_dbm, rssi_sample_count);
				return;
			}
			LOG_INF("Waiting for first measurement packet");
			continue;
		}

		if (ret != 0) {
			LOG_ERR("RX queue error: %d", ret);
			continue;
		}

		if (!deserialize_packet(frame.data, frame.length, &packet)) {
			LOG_INF("Non-OZ packet ignored (length=%d)",
				(int)frame.length);
			continue;
		}

		if (packet.destination_id != RECEIVER_ADDR &&
		    packet.destination_id != 0xFFFF) {
			LOG_INF("Packet ignored: destination=0x%04X",
				packet.destination_id);
			continue;
		}

		if (packet.source_id != SENDER_ADDR) {
			LOG_INF("Packet ignored: source=0x%04X", packet.source_id);
			continue;
		}

		if (packet.message_type == MESSAGE_TYPE_BATCH_END) {
			print_batch_summary(received_count, rssi_sum_dbm,
					    rssi_sum_squares, rssi_min_dbm,
					    rssi_max_dbm, rssi_sample_count);
			return;
		}

		if (packet.message_type != MESSAGE_TYPE_DATA ||
		    packet.sequence == 0 ||
		    packet.sequence > PACKETS_PER_BATCH) {
			LOG_INF("Ignoring non-data or out-of-range packet");
			continue;
		}

		uint16_t sequence_index = packet.sequence - 1;
		uint8_t sequence_mask = 1U << (sequence_index % 8);
		if ((received_bitmap[sequence_index / 8] & sequence_mask) != 0) {
			LOG_WRN("Duplicate sequence %u ignored", packet.sequence);
			continue;
		}

		received_bitmap[sequence_index / 8] |= sequence_mask;
		received_count++;
		batch_active = true;

		LOG_INF("RX seq=%u src=0x%04X dst=0x%04X value=%d",
			packet.sequence, packet.source_id,
			packet.destination_id, packet.value);
		LOG_INF("MAC source=0x%04X", frame.mac_source);

		if (frame.rssi_dbm == IEEE802154_MAC_RSSI_DBM_UNDEFINED) {
			LOG_WRN("RSSI unavailable in Zephyr packet metadata; "
				"use the sniffer RSSI field in Wireshark");
		} else {
			LOG_INF("RSSI=%d dBm", (int)frame.rssi_dbm);
			rssi_sum_dbm += frame.rssi_dbm;
			rssi_sum_squares +=
				(int64_t)frame.rssi_dbm * frame.rssi_dbm;
			rssi_sample_count++;
			if (frame.rssi_dbm < rssi_min_dbm) {
				rssi_min_dbm = frame.rssi_dbm;
			}
			if (frame.rssi_dbm > rssi_max_dbm) {
				rssi_max_dbm = frame.rssi_dbm;
			}
		}

		process_message(&packet);

		if (received_count == PACKETS_PER_BATCH) {
			print_batch_summary(received_count, rssi_sum_dbm,
					    rssi_sum_squares, rssi_min_dbm,
					    rssi_max_dbm, rssi_sample_count);
			return;
		}
	}
}

#endif


/* =========================================================
 * Main
 * ========================================================= */

int main(void)
{
	int ret;


	LOG_INF("");

	LOG_INF(
		"========================================"
	);

	LOG_INF(
		"OzturkLab IEEE 802.15.4"
	);

	LOG_INF(
		"Role       : %s",
		role_name()
	);

	LOG_INF(
		"Channel    : %u",
		IEEE802154_CHANNEL
	);

	LOG_INF(
		"PAN ID     : 0x%04X",
		IEEE802154_PAN_ID
	);

	LOG_INF(
		"TX Power   : %d dBm",
		IEEE802154_TX_POWER_DBM
	);

	LOG_INF(
		"Short Addr : 0x%04X",
		LOCAL_SHORT_ADDR
	);

	LOG_INF(
		"OZ Payload : %u bytes",
		OZ_PACKET_SIZE
	);

	LOG_INF(
		"========================================"
	);


	/* =====================================================
	 * Configure IEEE 802.15.4 radio / MAC
	 * ===================================================== */

	ret =
		configure_ieee802154();


	if (ret) {

		LOG_ERR(
			"IEEE 802.15.4 setup failed: %d",
			ret
		);

		return ret;
	}


	/* =====================================================
	 * Create the role-specific networking endpoint
	 * ===================================================== */

#if NODE_ROLE == ROLE_SENDER
	ret = create_packet_socket();
	if (ret) {
		LOG_ERR("Packet socket setup failed: %d", ret);
		return 0;
	}
#elif NODE_ROLE == ROLE_RECEIVER
	ret = create_receive_context();
	if (ret) {
		LOG_ERR("Receiver context setup failed: %d", ret);
		return 0;
	}
#endif



	/* =====================================================
	 * Run configured role
	 * ===================================================== */

#if NODE_ROLE == ROLE_SENDER

	run_sender();

#elif NODE_ROLE == ROLE_RECEIVER

LOG_INF(
	"Receiver will be started"
	);

	run_receiver();


#endif


	return 0;
}
