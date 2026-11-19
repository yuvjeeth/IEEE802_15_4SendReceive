/*
 * Message format.
 *
 * Every message starts with a 10-byte header:
 *   "OZ" signature (2), version (1), type (1), source (2), destination (2), seq (2)
 * followed by a body that depends on the type (see docs/PROTOCOL.md).
 * Multi-byte numbers are little endian.
 */

#include "app.h"

#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(message, LOG_LEVEL_INF);

#define HEADER_SIZE 10

/* Body size for each message type, or -1 for an unknown type. */
static int body_size(uint8_t type)
{
	switch (type) {
	case MESSAGE_TYPE_PROBE:            return 8;   /* device id */
	case MESSAGE_TYPE_HEARTBEAT:        return 14;  /* device id, reply_to_seq, parent, hops, rssi */
	case MESSAGE_TYPE_JOIN_REQUEST:     return 11;  /* device id, parent, hops */
	case MESSAGE_TYPE_JOIN_RESPONSE:    return 16;  /* device id, reply_to_seq, assigned, parent, hops, status */
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE: return 12;  /* device id, assigned, parent */
	case MESSAGE_TYPE_DATA:             return 2;   /* value */
	case MESSAGE_TYPE_NETIDREQ:
	case MESSAGE_TYPE_NETIDRESP:        return 0;
	default:                            return -1;
	}
}

/* Small helpers that write or read a field and move the position forward. */

static void write_byte(uint8_t **p, uint8_t value)
{
	*(*p)++ = value;
}

static void write_u16(uint8_t **p, uint16_t value)
{
	sys_put_le16(value, *p);
	*p += 2;
}

static void write_id(uint8_t **p, const uint8_t id[DEVICE_ID_SIZE])
{
	memcpy(*p, id, DEVICE_ID_SIZE);
	*p += DEVICE_ID_SIZE;
}

static uint8_t read_byte(const uint8_t **p)
{
	return *(*p)++;
}

static uint16_t read_u16(const uint8_t **p)
{
	uint16_t value = sys_get_le16(*p);

	*p += 2;
	return value;
}

static void read_id(const uint8_t **p, uint8_t id[DEVICE_ID_SIZE])
{
	memcpy(id, *p, DEVICE_ID_SIZE);
	*p += DEVICE_ID_SIZE;
}

/* Returns the packed length, or -1 for an unknown message type. */
int pack_message(const struct message *msg, uint8_t buffer[MAX_MESSAGE_SIZE])
{
	uint8_t *p = buffer;

	if (body_size(msg->type) < 0) {
		return -1;
	}

	write_byte(&p, 'O');
	write_byte(&p, 'Z');
	write_byte(&p, PROTOCOL_VERSION);
	write_byte(&p, msg->type);
	write_u16(&p, msg->source);
	write_u16(&p, msg->destination);
	write_u16(&p, msg->seq);

	switch (msg->type) {
	case MESSAGE_TYPE_PROBE:
		write_id(&p, msg->device_id);
		break;
	case MESSAGE_TYPE_HEARTBEAT:
		write_id(&p, msg->device_id);
		write_u16(&p, msg->reply_to_seq);
		write_u16(&p, msg->parent);
		write_byte(&p, msg->hops);
		write_byte(&p, (uint8_t)msg->rssi);
		break;
	case MESSAGE_TYPE_JOIN_REQUEST:
		write_id(&p, msg->device_id);
		write_u16(&p, msg->parent);
		write_byte(&p, msg->hops);
		break;
	case MESSAGE_TYPE_JOIN_RESPONSE:
		write_id(&p, msg->device_id);
		write_u16(&p, msg->reply_to_seq);
		write_u16(&p, msg->assigned);
		write_u16(&p, msg->parent);
		write_byte(&p, msg->hops);
		write_byte(&p, msg->status);
		break;
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		write_id(&p, msg->device_id);
		write_u16(&p, msg->assigned);
		write_u16(&p, msg->parent);
		break;
	case MESSAGE_TYPE_DATA:
		write_u16(&p, msg->value);
		break;
	}

	return p - buffer;
}

/* Returns false, with a reason in *error, if the bytes are not a valid message. */
bool unpack_message(const uint8_t *buffer, size_t length, struct message *msg,
		    const char **error)
{
	const uint8_t *p = buffer;

	if (length < HEADER_SIZE) {
		*error = "too short";
		return false;
	}
	if (buffer[0] != 'O' || buffer[1] != 'Z') {
		*error = "bad signature";
		return false;
	}
	if (buffer[2] != PROTOCOL_VERSION) {
		*error = "wrong version";
		return false;
	}
	if (body_size(buffer[3]) < 0) {
		*error = "unknown message type";
		return false;
	}
	if (length != (size_t)(HEADER_SIZE + body_size(buffer[3]))) {
		*error = "wrong length for its type";
		return false;
	}

	memset(msg, 0, sizeof(*msg));
	p += 3;
	msg->type = read_byte(&p);
	msg->source = read_u16(&p);
	msg->destination = read_u16(&p);
	msg->seq = read_u16(&p);

	switch (msg->type) {
	case MESSAGE_TYPE_PROBE:
		read_id(&p, msg->device_id);
		break;
	case MESSAGE_TYPE_HEARTBEAT:
		read_id(&p, msg->device_id);
		msg->reply_to_seq = read_u16(&p);
		msg->parent = read_u16(&p);
		msg->hops = read_byte(&p);
		msg->rssi = (int8_t)read_byte(&p);
		break;
	case MESSAGE_TYPE_JOIN_REQUEST:
		read_id(&p, msg->device_id);
		msg->parent = read_u16(&p);
		msg->hops = read_byte(&p);
		break;
	case MESSAGE_TYPE_JOIN_RESPONSE:
		read_id(&p, msg->device_id);
		msg->reply_to_seq = read_u16(&p);
		msg->assigned = read_u16(&p);
		msg->parent = read_u16(&p);
		msg->hops = read_byte(&p);
		msg->status = read_byte(&p);
		break;
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		read_id(&p, msg->device_id);
		msg->assigned = read_u16(&p);
		msg->parent = read_u16(&p);
		break;
	case MESSAGE_TYPE_DATA:
		msg->value = read_u16(&p);
		break;
	}

	return true;
}

const char *message_name(uint8_t type)
{
	switch (type) {
	case MESSAGE_TYPE_PROBE:            return "PROBE";
	case MESSAGE_TYPE_HEARTBEAT:        return "HEARTBEAT";
	case MESSAGE_TYPE_JOIN_REQUEST:     return "JOIN_REQUEST";
	case MESSAGE_TYPE_JOIN_RESPONSE:    return "JOIN_RESPONSE";
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE: return "JOIN_ACKNOWLEDGE";
	case MESSAGE_TYPE_DATA:             return "DATA";
	case MESSAGE_TYPE_NETIDREQ:         return "NETIDREQ";
	case MESSAGE_TYPE_NETIDRESP:        return "NETIDRESP";
	default:                            return "UNKNOWN";
	}
}

bool same_device(const uint8_t a[DEVICE_ID_SIZE], const uint8_t b[DEVICE_ID_SIZE])
{
	return memcmp(a, b, DEVICE_ID_SIZE) == 0;
}

/*
 * Prints one line per message, for example:
 *   TX  JOIN_RESPONSE src=1:254 dst=255:254 seq=4 assigned=1:1 parent=1:254 hops=1 | state=ROOT
 */
void log_message(const char *direction, const struct message *msg, int8_t rssi,
		 const char *state)
{
	char details[100] = "";
	char id[2 * DEVICE_ID_SIZE + 1];

	for (int i = 0; i < DEVICE_ID_SIZE; i++) {
		snprintk(&id[2 * i], 3, "%02X", msg->device_id[i]);
	}

	switch (msg->type) {
	case MESSAGE_TYPE_PROBE:
		snprintk(details, sizeof(details), "id=%s", id);
		break;
	case MESSAGE_TYPE_HEARTBEAT:
		snprintk(details, sizeof(details), "parent=" ADDR_FMT " hops=%u probe_seq=%u probe_rssi=%d",
			 ADDR_PARTS(msg->parent), msg->hops, msg->reply_to_seq, msg->rssi);
		break;
	case MESSAGE_TYPE_JOIN_REQUEST:
		snprintk(details, sizeof(details), "id=%s parent=" ADDR_FMT " hops=%u",
			 id, ADDR_PARTS(msg->parent), msg->hops);
		break;
	case MESSAGE_TYPE_JOIN_RESPONSE:
		snprintk(details, sizeof(details), "assigned=" ADDR_FMT " parent=" ADDR_FMT
			 " hops=%u status=%u request_seq=%u", ADDR_PARTS(msg->assigned),
			 ADDR_PARTS(msg->parent), msg->hops, msg->status, msg->reply_to_seq);
		break;
	case MESSAGE_TYPE_JOIN_ACKNOWLEDGE:
		snprintk(details, sizeof(details), "assigned=" ADDR_FMT " parent=" ADDR_FMT,
			 ADDR_PARTS(msg->assigned), ADDR_PARTS(msg->parent));
		break;
	case MESSAGE_TYPE_DATA:
		snprintk(details, sizeof(details), "value=%u", msg->value);
		break;
	}

	if (rssi == NO_RSSI) {
		LOG_INF("%s %s src=" ADDR_FMT " dst=" ADDR_FMT " seq=%u %s | state=%s",
			direction, message_name(msg->type), ADDR_PARTS(msg->source),
			ADDR_PARTS(msg->destination), msg->seq, details, state);
	} else {
		LOG_INF("%s %s src=" ADDR_FMT " dst=" ADDR_FMT " seq=%u %s | rssi=%d state=%s",
			direction, message_name(msg->type), ADDR_PARTS(msg->source),
			ADDR_PARTS(msg->destination), msg->seq, details, rssi, state);
	}
}
