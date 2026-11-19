/*
 * IEEE 802.15.4 radio.
 *
 * One AF_PACKET / SOCK_DGRAM net_context is used to both send and
 * receive. Zephyr's 802.15.4 layer builds and strips the MAC header.
 * Only one packet endpoint is opened: Zephyr copies every received frame
 * to each endpoint, and an endpoint that is never read runs the board
 * out of receive buffers.
 */

#include "app.h"

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/ieee802154.h>
#include <zephyr/net/ieee802154_mgmt.h>
#include <zephyr/net/ieee802154_pkt.h>
#include <zephyr/net/net_context.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(radio, LOG_LEVEL_INF);

static struct net_if *iface;
static struct net_context *context;

/* Frames wait here until the main loop reads them. */
K_MSGQ_DEFINE(received_frames, sizeof(struct frame), 8, 4);

/* net_mgmt() needs the request name at compile time, so this is a macro. */
#define SET_RADIO(request, value)                                            \
	do {                                                                 \
		int error = net_mgmt(NET_REQUEST_IEEE802154_##request, iface,\
				     &(value), sizeof(value));               \
		if (error) {                                                 \
			LOG_ERR(#request " failed: %d", error);              \
			return error;                                        \
		}                                                            \
	} while (0)

struct mac_address short_mac(uint16_t address)
{
	struct mac_address mac = { .length = 2 };

	sys_put_be16(address, mac.bytes);
	return mac;
}

struct mac_address long_mac(const uint8_t id[DEVICE_ID_SIZE])
{
	struct mac_address mac = { .length = 8 };

	memcpy(mac.bytes, id, 8);
	return mac;
}

static void fill_socket_address(struct sockaddr_ll *address)
{
	memset(address, 0, sizeof(*address));
	address->sll_family = AF_PACKET;
	address->sll_protocol = htons(ETH_P_IEEE802154);
	address->sll_ifindex = net_if_get_by_iface(iface);
}

/* Called by Zephyr's network thread for every received frame. */
static void on_frame(struct net_context *ctx, struct net_pkt *pkt,
		     union net_ip_header *ip_hdr, union net_proto_header *proto_hdr,
		     int status, void *user_data)
{
	struct frame frame = { 0 };
	struct net_linkaddr *sender;
	int16_t rssi;

	if (pkt == NULL) {
		return;
	}

	if (status == 0) {
		rssi = net_pkt_ieee802154_rssi_dbm(pkt);
		if (rssi == IEEE802154_MAC_RSSI_DBM_UNDEFINED) {
			frame.rssi = NO_RSSI;
		} else {
			frame.rssi = CLAMP(rssi, -128, NO_RSSI - 1);
		}

		sender = net_pkt_lladdr_src(pkt);
		if (sender != NULL && sender->len <= sizeof(frame.sender.bytes)) {
			frame.sender.length = sender->len;
			memcpy(frame.sender.bytes, sender->addr, sender->len);
		}

		frame.length = MIN(net_pkt_get_len(pkt), sizeof(frame.data));
		net_pkt_cursor_init(pkt);
		if (net_pkt_read(pkt, frame.data, frame.length) == 0 &&
		    k_msgq_put(&received_frames, &frame, K_NO_WAIT) != 0) {
			LOG_WRN("Receive queue full, frame dropped");
		}
	}

	net_pkt_unref(pkt);
}

static int setup_interface(void)
{
	uint16_t channel = CHANNEL;
	uint16_t pan_id = PAN_ID;
	int16_t tx_power = TX_POWER_DBM;
	int error;

	iface = net_if_get_default();
	if (iface == NULL) {
		LOG_ERR("No network interface");
		return -ENODEV;
	}

	if (net_if_is_up(iface)) {
		net_if_down(iface);
	}

	SET_RADIO(SET_CHANNEL, channel);
	SET_RADIO(SET_PAN_ID, pan_id);
	SET_RADIO(SET_TX_POWER, tx_power);

	/* Ask for MAC acknowledgements on unicast frames (broadcasts never get one). */
	error = net_mgmt(NET_REQUEST_IEEE802154_SET_ACK, iface, NULL, 0);
	if (error) {
		LOG_ERR("SET_ACK failed: %d", error);
		return error;
	}

	error = net_if_up(iface);
	if (error) {
		LOG_ERR("net_if_up failed: %d", error);
		return error;
	}

	LOG_INF("Radio up: channel %u, PAN 0x%04X, %d dBm", CHANNEL, PAN_ID, TX_POWER_DBM);
	return 0;
}

static int open_context(void)
{
	struct sockaddr_ll local;
	int error;

	error = net_context_get(AF_PACKET, SOCK_DGRAM, ETH_P_IEEE802154, &context);
	if (error) {
		LOG_ERR("net_context_get failed: %d", error);
		return error;
	}

	/* Same order as Zephyr's packet sockets: register, bind, register again. */
	fill_socket_address(&local);
	error = net_context_recv(context, on_frame, K_NO_WAIT, NULL);
	if (!error) {
		error = net_context_bind(context, (const struct sockaddr *)&local, sizeof(local));
	}
	if (!error) {
		error = net_context_recv(context, on_frame, K_NO_WAIT, NULL);
	}

	if (error) {
		LOG_ERR("Receive setup failed: %d", error);
		net_context_put(context);
	}
	return error;
}

int radio_start(void)
{
	int error = setup_interface();

	return error ? error : open_context();
}

int radio_get_device_id(uint8_t id[DEVICE_ID_SIZE])
{
	return net_mgmt(NET_REQUEST_IEEE802154_GET_EXT_ADDR, iface, id, DEVICE_ID_SIZE);
}

int radio_set_address(uint16_t address)
{
	SET_RADIO(SET_SHORT_ADDR, address);
	return 0;
}

int radio_clear_address(void)
{
	uint16_t none = IEEE802154_SHORT_ADDRESS_NOT_ASSOCIATED;

	SET_RADIO(SET_SHORT_ADDR, none);
	return 0;
}

int radio_send(const struct mac_address *to, const uint8_t *data, size_t length)
{
	struct sockaddr_ll address;
	int result;

	fill_socket_address(&address);
	address.sll_halen = to->length;
	memcpy(address.sll_addr, to->bytes, to->length);

	result = net_context_sendto(context, data, length,
				    (const struct sockaddr *)&address, sizeof(address),
				    NULL, K_SECONDS(1), NULL);
	if (result < 0) {
		LOG_ERR("Send failed: %d", result);
		return result;
	}
	return 0;
}

bool radio_receive(struct frame *frame, int timeout_ms)
{
	return k_msgq_get(&received_frames, frame, K_MSEC(timeout_ms)) == 0;
}
