# IEEE 802.15.4 Data Collection Tree – Protocol Description

## Overview

One root (fixed address `1:254`) assigns addresses to nodes that join through:

```
PROBE -> HEARTBEAT -> JOIN_REQUEST -> JOIN_RESPONSE -> JOIN_ACKNOWLEDGE
```

Registered nodes send a `DATA` message (sequential value) to the root every
second. The root records each node's received and missing packets and prints a
report every 10 s.

## Building

| Board | Command |
|-------|---------|
| Root | `west build -b OzturkLab/nrf52840 -- -DEXTRA_CONF_FILE=root.conf` |
| Joining node | `west build -b OzturkLab/nrf52840` |

Every joining node runs the same firmware. Its identity is the factory
EUI-64 of the nRF52840, so no node address is hard-coded.

## Source layout

| File | Responsibility |
|------|----------------|
| `src/app.h` | Shared constants, message struct, and the functions each file provides |
| `src/main.c` | Startup and the main loop (receive + timers) |
| `src/radio.c` | IEEE 802.15.4 setup, MAC addressing, frame send/receive |
| `src/message.c` | Message format: packing, unpacking, validation, logging |
| `src/network.c` | Tree position, upward/downward routing, heartbeats |
| `src/node.c` | Joining node state machine, parent selection, DATA generation |
| `src/root.c` | Address table, join handling, retransmission, data-loss tracking |

## Addressing

| Address | Meaning |
|---------|---------|
| `1:254` (0x01FE) | Root |
| `1:1` – `1:253` | Assigned by the root |
| `255:255` (0xFFFF) | Broadcast |
| `255:254` (0xFFFE) | Unassigned node |
| `1:0` | Reserved |

**MAC layer.** An unregistered node has no IEEE 802.15.4 short address, so its
frames carry its 64-bit extended address (EUI-64). After `JOIN_RESPONSE` the
node sets its MAC short address to the assigned application address. The root
sets `0x01FE` at startup. MAC acknowledgements are enabled, so every unicast
frame is acknowledged and retried by the MAC; broadcasts are not.

## Message format

All multi-byte fields are little endian.

### Common header (10 bytes)

| Offset | Size | Field |
|--------|------|-------|
| 0 | 2 | Signature `"OZ"` |
| 2 | 1 | Protocol version (`2`) |
| 3 | 1 | Message type |
| 4 | 2 | Source address (originator) |
| 6 | 2 | Destination address (final) |
| 8 | 2 | Sequence number |

### Message bodies (from offset 10)

| Type | Value | Body fields (size in bytes) | Total |
|------|-------|-----------------------------|-------|
| PROBE | 1 | Device ID (8) | 18 |
| HEARTBEAT | 2 | Device ID of prober (8), probe seq (2), parent (2), hop count (1), probe RSSI dBm (1, signed, 127 = unknown) | 24 |
| JOIN_REQUEST | 3 | Device ID (8), selected parent (2), hop count (1) | 21 |
| JOIN_RESPONSE | 4 | Device ID (8), request seq (2), assigned address (2), parent (2), hop count (1), status (1) | 26 |
| JOIN_ACKNOWLEDGE | 5 | Device ID (8), assigned address (2), parent (2) | 22 |
| DATA | 6 | Sensor value (2) | 12 |
| NETIDREQ / NETIDRESP | 7 / 8 | none (defined, not used: the root network ID is fixed) | 10 |

A packet is rejected, and a diagnostic is logged, if:
- the signature or version is wrong,
- the type is unknown, or
- the length does not match the type.

**Device ID** is the joining node's factory EUI-64. Unregistered nodes all share the address
`255:254`, so the device ID is what tells them apart, for example when two nodes join
at the same time.

**JOIN_RESPONSE status:** `0` = success, `1` = address pool exhausted.

### Fields per message

| Message | Source | Destination | Sent over MAC to |
|---------|--------|-------------|------------------|
| PROBE | 255:254 | 255:255 | broadcast |
| HEARTBEAT | responder | 255:254 | prober's EUI-64 |
| JOIN_REQUEST | 255:254 | 1:254 | selected parent, then relayed up |
| JOIN_RESPONSE | 1:254 | 255:254 | routed to the parent, then the joiner's EUI-64 |
| JOIN_ACKNOWLEDGE | assigned | 1:254 | parent, then relayed up |
| DATA | assigned | 1:254 | parent, then relayed up |

## Node state machine

```
            boot / join failed (2 s back-off)
                      |
                      v
              +--------------+
              | UNREGISTERED |
              +--------------+
                      | back-off expired
                      v
              +--------------+  no eligible HEARTBEAT:
              |   PROBING    |<-+ re-send PROBE every 1 s
              +--------------+--+
                      | eligible parent found
                      | send JOIN_REQUEST
                      v
     +-------------------------------+  no response: re-send JOIN_REQUEST
     | WAITING_FOR_JOIN_RESPONSE     |<-+ (same sequence, up to 3 attempts)
     +-------------------------------+--+
          |                  |
          | JOIN_RESPONSE    | refused, or 3 attempts failed
          | status OK        +------------> UNREGISTERED
          v
     +--------------+
     |  REGISTERED  |  set MAC short address, send JOIN_ACKNOWLEDGE,
     +--------------+  DATA every 1 s, answer PROBEs, relay for children
```

| State | Behaviour |
|-------|-----------|
| UNREGISTERED | No address. Sends nothing. |
| PROBING | Broadcasts PROBE every 1 s and collects HEARTBEATs for 300 ms after each probe. |
| WAITING_FOR_JOIN_RESPONSE | Waits up to 1 s per attempt; up to 3 attempts. |
| REGISTERED | Sends DATA, answers PROBEs, relays JOIN_* and DATA for its subtree. |

## Discovery and parent selection

A registered node answers each PROBE with a HEARTBEAT that carries:
- its parent and hop count,
- the RSSI it measured on the probe,
- the probe's device ID and seq.

The prober accepts a HEARTBEAT only if the device ID and seq match its current
probe, so replies to other nodes' probes and late replies to old probes are
ignored.

Selection policy, applied to all HEARTBEATs collected:
1. Lowest hop count.
2. Strongest link quality. Link quality is the weaker of the probe RSSI
   (measured by the parent) and the heartbeat RSSI (measured locally), so a
   link that is strong in only one direction is not preferred.
3. Lowest address.

Nodes advertising a hop count of 8 or more are not eligible.

## Routing

- **Upward:** any message with destination `1:254` is sent to the node's parent.
- **Downward:** each relay learns that node X is reachable through neighbour N
  when upward traffic from X arrives from N.
- **JOIN_RESPONSE delivery:** the response is routed to the selected parent
  (`parent` field). That parent then sends it to the joining node's EUI-64.

## Root address allocation

The address table holds one record per node ID (`1:1` … `1:253`) with:
- address, parent, hop count,
- request sequence,
- `pending` and `active` flags,
- the node's device ID,
- the response sequence and retry state,
- data statistics.

**JOIN_REQUEST handling:**
1. Reject (log only) if the parent is neither the root nor an active node,
   since there would be no route back.
2. **Same device ID and same request seq** – a duplicate. Re-send the original
   JOIN_RESPONSE with the same address and sequence. No new allocation.
3. **Same device ID, new request seq** – the node is joining again. Keep its
   address and update parent, hop count and sequence.
4. **Unknown device ID** – reserve the lowest free address as `pending`. If none is
   free, reply with status `1` (pool exhausted).

**After sending JOIN_RESPONSE:**
- **JOIN_ACKNOWLEDGE arrives** – the record becomes `active`.
- **No acknowledgement within 1 s** – re-send the response, up to 3 attempts
  in total.
- **Still no acknowledgement** – the address is explicitly released and can be
  reused.
- **DATA arrives from a pending address** – also marks it `active`. A node
  only sends DATA after accepting a JOIN_RESPONSE, so this recovers from a
  lost acknowledgement.

**Simultaneous joins:** requests are processed one at a time by the event
loop, and each reservation is made before the next request is examined. Two
simultaneous requests therefore always receive different addresses, and the
device ID makes sure each response reaches the right node.

## Reliability summary

| Situation | Behaviour |
|-----------|-----------|
| No HEARTBEAT | PROBE retransmitted every 1 s, indefinitely (no root: node keeps probing) |
| No JOIN_RESPONSE | JOIN_REQUEST retransmitted with the same sequence; after 3 attempts back to UNREGISTERED |
| No JOIN_ACKNOWLEDGE | JOIN_RESPONSE retransmitted; after 3 attempts address released |
| Duplicate JOIN_REQUEST | Original response re-sent, no second allocation |
| Duplicate JOIN_RESPONSE at registered node | JOIN_ACKNOWLEDGE re-sent |
| Duplicate JOIN_ACKNOWLEDGE | Logged and ignored |
| Missing / duplicate DATA | Root logs the missing sequence range or the duplicate |
| Invalid packet | Ignored with a diagnostic stating the reason |

## Test aids (Kconfig)

| Option | Purpose | Test |
|--------|---------|------|
| `CONFIG_APP_TEST_DROP_JOIN_RESPONSES=N` | Joining node drops the first N JOIN_RESPONSEs | 4, 5 |
| `CONFIG_APP_TEST_IGNORE_ROOT_HEARTBEATS=y` | Node never picks the root as parent, forcing a 2-hop path | 8 |
| `CONFIG_APP_TEST_SEND_INVALID_PACKETS=y` | Broadcasts a bad-signature / bad-version packet every 5 s | 7 |
| `CONFIG_APP_ROOT_ADDRESS_POOL_SIZE=N` | Shrinks the root's pool to show the exhausted-pool failure | – |

Example: `west build -b OzturkLab/nrf52840 -- -DCONFIG_APP_TEST_DROP_JOIN_RESPONSES=2`

## Changes from the starting code

- **One endpoint for send and receive.** Sending now uses `net_context_sendto()`
  on the receive context instead of a separate packet socket. Zephyr copies
  every received frame to each AF_PACKET endpoint, and the socket's copies were
  never read, so they would eventually exhaust the RX buffers.
- **Short address set at join time.** The MAC short address is no longer fixed
  at compile time. It is set when the node joins.
- **MAC acknowledgements enabled** for unicast frames.
- **Protocol version 2.** The packet format changed, so the version was bumped.

## Known limitations

- **Failed parents are not detected.** A registered node does not notice when
  its parent fails, so it does not rejoin by itself.
- **No downward route expiry.** Routes are refreshed by DATA but never expire.
- **No security.** Any node can send JOIN_REQUESTs and exhaust the pool, or
  pretend to be the root.
