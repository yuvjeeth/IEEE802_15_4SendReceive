# IEEE 802.15.4 Data Collection Tree – Protocol Description

COMPE 662 · nRF52840 (OzturkLab board) · nRF Connect SDK 3.4 / Zephyr 4.4

## 1. Overview

One root node with the fixed address `1:254` assigns addresses to nodes that
join the network. Every other node starts unregistered and joins through:

```
PROBE -> HEARTBEAT -> JOIN_REQUEST -> JOIN_RESPONSE -> JOIN_ACKNOWLEDGE
```

Once registered, a node sends a `DATA` message every second. The value is a
sequential number. Data travels up the tree, so a node more than one hop away
is relayed by its ancestors. The root counts each node's received and missing
packets and logs every gap.

All code is in `src/main.c`. Root and node images are built from the same
source.

## 2. Building

| Image | Setting in `src/main.c` | Command |
|-------|-------------------------|---------|
| Root | `#define NODE_ROLE ROLE_ROOT` | `west build -b OzturkLab/nrf52840 -p -d build_root` |
| Node | `#define NODE_ROLE ROLE_NODE` | `west build -b OzturkLab/nrf52840 -p -d build_node` |

Every node runs the same image. No node address is compiled in. A node is
identified before it has an address by its **UID**, a 16-bit hash of the
nRF52840 factory device ID (`hwinfo_get_device_id`).

Radio settings, identical on all boards:

| Setting | Value |
|---------|-------|
| Channel | 15 |
| PAN ID | `0x1234` |
| TX power | 0 dBm |

## 3. Addressing

| Address | Hex | Meaning |
|---------|-----|---------|
| `1:254` | `0x01FE` | Root (fixed) |
| `1:1` – `1:253` | `0x0101` – `0x01FD` | Assigned by the root |
| `255:255` | `0xFFFF` | Broadcast |
| `255:254` | `0xFFFE` | Unassigned node |
| `1:0` | `0x0100` | Reserved, never assigned |

### Zephyr address configuration (assumption)

- **All frames are MAC broadcast** (destination `0xFFFF`). Per-hop
  addressing is carried in the application header (`link_source`,
  `link_destination`), and a node drops frames not addressed to it at the
  application layer.
  - An unregistered node has no address the radio could filter on, so the
    join protocol cannot rely on hardware address filtering.
  - The trade-off is that there are no MAC-level ACKs or retries. Reliability
    comes entirely from the application timers (section 8).
- **The root sets its short address to `0x01FE` at start-up.** A node starts
  with short address `0xFFFF` (not associated), so its frames carry its
  EUI-64 as the MAC source.
- **After joining, a node writes its assigned address into the MAC short
  address** (`APPLY_MAC_SHORT_ADDRESS`). Wireshark then shows the assigned
  address as the MAC source. If Zephyr refuses the change, a warning is
  printed and the protocol still works.

## 4. Message format

Every message is a fixed 23-byte payload. Multi-byte fields are little endian.

| Offset | Size | Field | Purpose |
|--------|------|-------|---------|
| 0 | 2 | Signature | `"OZ"`, identifies an application packet |
| 2 | 1 | Protocol version | `1`; other versions are rejected |
| 3 | 1 | Message type | 1–8, see below |
| 4 | 2 | Source address | Originator of the message |
| 6 | 2 | Destination address | Final application destination |
| 8 | 2 | Link source | Node that transmitted this hop |
| 10 | 2 | Link destination | Next hop; `255:254` = the joining node, `255:255` = everyone |
| 12 | 2 | Parent address | Selected or current parent |
| 14 | 2 | Assigned address | Address supplied by the root |
| 16 | 1 | Hop count | Distance from the root (root = 0) |
| 17 | 2 | Sequence number | Duplicate detection and tracking |
| 19 | 2 | Node UID | Identifies a node, in particular before it has an address |
| 21 | 2 | Value | Signed. HEARTBEAT: RSSI of the probe (dBm). JOIN_RESPONSE: status. DATA: sensor value |

### Message types

| Type | Value | Source | Destination | Link destination | Key fields |
|------|-------|--------|-------------|------------------|------------|
| PROBE | 1 | `255:254` | `255:255` | `255:255` | seq, UID |
| HEARTBEAT | 2 | responder | `255:254` | `255:254` | parent, hop, value = probe RSSI, UID and seq echoed from the probe |
| JOIN_REQUEST | 3 | `255:254` | `1:254` | selected parent, then each parent up the tree | parent = selected parent, seq, UID |
| JOIN_RESPONSE | 4 | `1:254` | `255:254` | down the tree to the selected parent, then `255:254` | assigned, parent, hop, status, seq echoed from the request, UID |
| JOIN_ACKNOWLEDGE | 5 | assigned address | `1:254` | parent, relayed up | assigned, parent, hop, seq = join seq |
| DATA | 6 | node | `1:254` | parent, relayed up | seq, value = seq |
| NETIDREQ / NETIDRESP | 7 / 8 | – | – | – | Defined but not used. Only the root network exists; received ones are logged and ignored |

**JOIN_RESPONSE status:**

| Value | Name | Meaning |
|-------|------|---------|
| 0 | OK | Address assigned |
| 1 | POOL_EXHAUSTED | Join failure: no free address |
| 2 | NOT_REGISTERED | The root received DATA from an address it does not hold for that UID. The node must return to UNREGISTERED and rejoin (section 7.2). Destination = the stale address. |

### Validation

`deserialize_packet()` rejects a frame and logs `INVALID packet ignored:
<reason>` with a running counter if any of these hold:
- the length is not 23 bytes,
- the signature is not `"OZ"`,
- the protocol version is not 1,
- the message type is not 1–8.

Handlers also reject well-formed but meaningless packets, and log each case.
For example: a PROBE whose source is not `255:254`, a JOIN_REQUEST whose UID
is 0, or a JOIN_RESPONSE that assigns an out-of-range address.

## 5. Node state machine

```
                 boot (200–900 ms stagger by UID)
                 join failed / rejected / NOT_REGISTERED
                              |
                              v
                     +----------------+
                     |  UNREGISTERED  |  no address, sends nothing
                     +----------------+
                              | back-off expired
                              v
                     +----------------+   no eligible HEARTBEAT within
            +------->|    PROBING     |---+ 1.5 s: send a new PROBE
            |        +----------------+<--+ (new seq)
            |                 | 1.5 s window over, >= 1 candidate:
            |                 | select parent, send JOIN_REQUEST
            |                 v
            |  +-------------------------------+   no response in 2.5 s:
            |  |  WAITING_FOR_JOIN_RESPONSE    |---+ resend JOIN_REQUEST
            |  +-------------------------------+<--+ (same seq, 3 sends total)
            |        |                    |
            |        | JOIN_RESPONSE OK   | 3 sends unanswered (0.5 s back-off)
            |        |                    | or status POOL_EXHAUSTED (3 s back-off)
            |        v                    +----------> UNREGISTERED
            |  +----------------+
            |  |   REGISTERED   |  set MAC short address, send JOIN_ACKNOWLEDGE,
            |  +----------------+  DATA every 1 s, answer PROBEs, relay for children
            |        |
            |        | NOT_REGISTERED from root (0.5 s back-off)
            +--------+---------------------------------> UNREGISTERED
```

| State | Behaviour |
|-------|-----------|
| UNREGISTERED | Address `255:254`. Sends nothing and waits for a back-off timer. |
| PROBING | Broadcasts a PROBE, then collects HEARTBEATs for 1.5 s. Probes again if none was eligible. |
| WAITING_FOR_JOIN_RESPONSE | Waits 2.5 s per attempt, up to 3 attempts with the same sequence number. |
| REGISTERED | Has an address, a parent and a hop count. Sends DATA every 1 s, answers PROBEs, relays JOIN_REQUEST / JOIN_RESPONSE / JOIN_ACKNOWLEDGE / DATA for its subtree. |

The root starts directly in REGISTERED with address `1:254` and hop count 0.

## 6. Discovery and parent selection

**Heartbeat.** A registered node that hears a PROBE replies with a HEARTBEAT
containing:
- its own address, parent and hop count,
- the RSSI it measured on the PROBE,
- the prober's UID and probe sequence number, echoed back.

A node does not answer if its hop count is already at the limit (4), because
it cannot accept children. A non-root responder waits `(address & 7) × 4` ms
before answering, so heartbeats from several neighbours are less likely to
collide.

**Acceptance.** The prober keeps a HEARTBEAT only if all of these hold:
- it is still PROBING,
- the UID and sequence number match its current probe (late replies to old
  probes and replies to other nodes' probes are ignored),
- the source is the root or a valid node address,
- the hop count is below 4.

Up to 8 candidates are kept.

**Selection policy** (`candidate_better()`):
1. Lowest hop count.
2. Strongest RSSI. This is the RSSI the parent measured on our probe; if that
   is unavailable, the RSSI we measured on the heartbeat. Unknown RSSI ranks
   last.
3. Lowest address.

## 7. Routing

- **Upward:** JOIN_REQUEST, JOIN_ACKNOWLEDGE and DATA are sent to the node's
  parent. Each relay forwards them to its own parent until they reach the
  root.
- **Downward:** when JOIN_ACKNOWLEDGE or DATA from node X arrives through
  neighbour N, every relay and the root record "X is reached via N" (32-entry
  table, oldest entry replaced).
- **JOIN_RESPONSE delivery:** the root sends the response toward the selected
  parent, using the learned route if the parent is not the root itself. The
  selected parent then rebroadcasts it with link destination `255:254`. The
  joining node accepts it only if the UID, the sequence number and the
  selected parent all match.

### 7.2 Recovering a node the root does not know

If DATA arrives from an address that is free, or held by a different UID,
the root replies with a JOIN_RESPONSE with status NOT_REGISTERED. The reply
goes back the way the DATA came, and relays forward it by destination
address. The node with that address *and* UID returns to UNREGISTERED and
rejoins.

This covers two cases:
- **Every JOIN_ACKNOWLEDGE was lost.** The node is REGISTERED, but the root
  released the address. Without this rule the root could give the same
  address to another node.
- **The root rebooted** and lost its table.

## 8. Root address allocation

The table holds one `address_record` per node ID `1:1`–`1:253`:

| Field | Use |
|-------|-----|
| `address`, `parent`, `hop_count`, `request_sequence`, `pending`, `active` | As required by the assignment |
| `node_uid` | Which node owns the record |
| `deadline`, `retries` | JOIN_ACKNOWLEDGE timer and JOIN_RESPONSE retransmissions |
| `data_seen`, `last_data_seq`, `data_received`, `data_missing` | Data-loss statistics |

**On JOIN_REQUEST:**
1. **Check the parent.** It must be the root or an *active* node with hop
   count below 4. Otherwise there is no route back, so the request is ignored.
2. **Same UID, same sequence and same parent** → a duplicate. The original
   JOIN_RESPONSE is retransmitted. No new allocation.
3. **Same UID, anything else** → the node is joining again (for example after
   a reboot). It keeps its address. Parent, hop count and sequence are
   updated, and the record returns to *pending*.
4. **Unknown UID** → the **lowest free** ID, starting at `1:1`, is reserved
   as *pending*. If none is free, the root replies with status
   POOL_EXHAUSTED.

To test pool exhaustion, lower `ADDRESS_POOL_LIMIT`.

**After a JOIN_RESPONSE:**

| Event | Result |
|-------|--------|
| JOIN_ACKNOWLEDGE received (address, UID and sequence match) | Record becomes *active*, and the table is printed |
| No acknowledgement for 3 s | JOIN_RESPONSE resent, up to 3 times |
| Still none | Address explicitly **released**, and can be reused by the next request |

**Simultaneous joins.**
- The radio callback only queues frames. The main thread handles them one at
  a time, so each address is reserved before the next request is looked at.
  Two requests arriving together therefore always get different addresses.
- The UID in each response makes sure each node only accepts its own
  response.
- Nodes powered on together also stagger their first probe by UID.

**Missing data.** For each active node the root tracks the last DATA
sequence number:
- A gap logs `MISSING DATA ... seq a..b (n lost)`.
- A repeated sequence number is logged as a duplicate.
- An older sequence number is logged as out of order.

## 9. Reliability summary

| Situation | Behaviour |
|-----------|-----------|
| No HEARTBEAT | New PROBE every 1.5 s, indefinitely. With no root, the node keeps probing and never registers. |
| JOIN_RESPONSE lost | JOIN_REQUEST resent with the same sequence after 2.5 s. After 3 sends, back to UNREGISTERED. |
| Duplicate JOIN_REQUEST | Original response resent. No second allocation. |
| JOIN_ACKNOWLEDGE lost | Root resends JOIN_RESPONSE. A registered node answering a duplicate response resends its ACK. After 3 retries the root releases the address. |
| ACK never got through, node still sending DATA | Root replies NOT_REGISTERED, and the node rejoins (section 7.2). |
| Duplicate JOIN_ACKNOWLEDGE | Logged and ignored. |
| Node reboots | Its sequence counter starts at a random value, so its new request is not mistaken for a duplicate. The root keeps its old address (same UID). |
| Missing or duplicate DATA | Root logs the gap or the duplicate. |
| Invalid packet | Ignored, with a diagnostic and a counter. |

Every control message carries a sequence number:
- PROBE and JOIN_REQUEST use the node's control counter.
- HEARTBEAT and JOIN_RESPONSE echo the sequence of the message they answer.
- JOIN_ACKNOWLEDGE carries the join sequence.

## 10. Test cases

Test switches are `#define`s near the top of `src/main.c`. Set one to 1 in the
image named.

| # | Test | Setup | Expected log evidence |
|---|------|-------|-----------------------|
| 1 | Single-node join | Root + 1 node | Node: `TX PROBE` → `RX HEARTBEAT` → `PARENT SELECTED 1:254` → `TX JOIN_REQUEST` → `RX JOIN_RESPONSE assigned=1:1` → `REGISTERED as 1:1` → `TX JOIN_ACKNOWLEDGE`. Root: `ALLOCATED 1:1 (pending)` → `NODE ACTIVE 1:1` |
| 2 | Multiple nodes | Root + 3 nodes | Root table lists `1:1`, `1:2`, `1:3`, all ACTIVE, with different UIDs |
| 3 | Simultaneous join | Reset two nodes at the same moment | Root logs two `ALLOCATED` lines with different addresses; both nodes register |
| 4 | Lost response | Root: `TEST_DROP_FIRST_JOIN_RESPONSE 1` | Root: `TEST: JOIN_RESPONSE ... NOT transmitted`. Node: `JOIN_RESPONSE timeout, retransmitting JOIN_REQUEST (attempt 2/3, same seq=N)` |
| 5 | Duplicate request | Same as test 4 | Root: `DUPLICATE JOIN_REQUEST uid=... seq=N -> retransmit original response for 1:1`. No second `ALLOCATED` |
| 6 | No root | Nodes only | Repeated `No HEARTBEAT received, re-probing`; state never leaves PROBING |
| 7 | Invalid packet | Node: `TEST_SEND_INVALID_PACKETS 1` | Root: `INVALID packet ignored: bad signature`, then `... bad protocol version` |
| 8 | Data forwarding | Node A joins normally; node B built with `TEST_IGNORE_ROOT_HEARTBEAT 1` | B: `PARENT SELECTED 1:1`. A: `FORWARD DATA (src=1:2) via 1:254`. Root: `DATA RX from 1:2 ... via 1:1` |

Other switches:
- `TEST_DROP_FIRST_JOIN_ACK` (node) shows a lost acknowledgement (design
  question 6).
- `ADDRESS_POOL_LIMIT 1` with two nodes shows the pool-exhausted failure.

**Packet captures.** Run `Host/nrf802154_serial_sniffer.py --channel 15` with
a sniffer dongle and open the capture in Wireshark. The 23-byte payloads
start with `4F 5A 01` ("OZ", version 1), and byte 3 is the message type.

## 11. Changes from the starting code

- **Fixed roles replaced** by the join protocol. Only the root's address is
  fixed.
- **Every node transmits and receives.**
  - TX still uses the AF_PACKET / SOCK_DGRAM socket.
  - RX still uses the `net_context` callback, which is needed for per-frame
    RSSI.
  - Zephyr also queues a copy of every received frame on the TX socket, so
    the main loop drains and discards those copies. Left unread, they would
    use up the RX buffer pool and reception would stop.
- **Short address set at join time**, instead of being fixed per role at
  compile time (section 3).
- **Application packet format extended** to the 23-byte format in section 4.

## 12. Design questions

**1. Why should an unregistered node use a special address?**
- Every message needs a source address. A reserved value (`255:254`) that can
  never be assigned means a joiner cannot collide with a real node.
- Receivers can see at a glance that the sender is not part of the tree yet.
  For example, they reject DATA from it, and relays know a response must be
  delivered by UID rather than by address.
- Because all joiners share the address, a second identifier (the UID) is
  needed to tell them apart.

**2. Why must the root prevent duplicate address allocation?**
- Addresses are how traffic is routed and attributed. With two nodes on one
  address, downward routes (JOIN_RESPONSE) could reach the wrong node.
- The root's data statistics would mix two streams into one, producing false
  "missing" and "duplicate" reports.
- A node could also accept another node's join messages.

**3. What happens if two nodes select the same parent?**
Nothing breaks. A parent can have any number of children:
- It relays both nodes' JOIN_REQUESTs.
- The root allocates them different addresses, one at a time.
- The parent forwards each response down. Each joiner accepts only the one
  carrying its own UID and sequence number.

The cost is that more traffic goes through that parent.

**4. How can RSSI improve parent selection?**
- Hop count alone can pick a parent at the edge of radio range, whose link
  loses many packets.
- Preferring the strongest RSSI among equal-hop candidates gives a more
  reliable link, so fewer retransmissions and less lost data.
- The parent measures RSSI on our PROBE, which reflects the direction our
  DATA will travel (us → parent).
- Better still would be the weaker of the two directions, or a link-quality
  average over time, because one RSSI sample is noisy.

**5. How should a node rejoin after losing contact with its parent?**
- It should drop its address and parent and return to UNREGISTERED. Then it
  probes again, picks a new parent and sends a new JOIN_REQUEST with a new
  sequence number.
- The root recognises its UID and lets it keep its address, with the new
  parent and hop count.
- Its children should be told to rejoin as well, because their route went
  through it.
- This implementation already rejoins when the root sends NOT_REGISTERED. It
  does not yet *detect* a lost parent (see question 9).

**6. What happens if the join acknowledgment is lost?**
- The root keeps the address *pending* and resends JOIN_RESPONSE every 3 s.
- The node, already REGISTERED, recognises the duplicate response (same
  sequence and address) and resends its acknowledgement.
- If all acknowledgements are lost, the root releases the address after 3
  retries. The node's next DATA then triggers NOT_REGISTERED, and the node
  rejoins. So the root never leaves a node using an address it has given
  back.

**7. Should registered nodes respond to probes, transmit periodic
heartbeats, or use both approaches?**
This implementation **responds to probes only**:
- No traffic is spent when nobody is joining.
- The reply can carry the RSSI of the probe.
- The joiner gets answers immediately instead of waiting for a heartbeat
  period.

Periodic heartbeats have their own benefit: children can use them to detect
a failed parent (question 9), and joiners can listen passively. A good
design uses both: probe-response for joining, plus a slow periodic heartbeat
(for example every 10 s) for liveness.

**8. How could the protocol support multiple network IDs?**
- A node that cannot reach a root, or a sub-root, sends NETIDREQ to obtain a
  network ID. A network-ID authority (for example the first root) replies
  with NETIDRESP carrying an unused ID.
- Each network's root then allocates `<net>:1`–`<net>:253` as now.
  HEARTBEATs carry the network ID, so joiners can prefer one network.
- Routing between networks would use the network byte, much like an IP
  prefix.

**9. How can the tree detect a failed parent?**
- A child could expect a periodic heartbeat, or an acknowledgement of its
  DATA, from its parent. After N missed intervals (for example 3) it declares
  the parent failed and rejoins (question 5).
- The root can also notice a node that has sent no DATA for N periods, mark
  it inactive and release its address.
- Without MAC-level ACKs (all frames are broadcast), that detection has to
  live at the application layer.

**10. What security problems exist in this joining protocol?**
- **No authentication.** Any device can:
  - pretend to be the root, or answer probes as a fake parent and attract
    traffic (a sinkhole);
  - flood JOIN_REQUESTs with made-up UIDs and use up the address pool (denial
    of service);
  - replay or forge JOIN_RESPONSE and NOT_REGISTERED messages to knock nodes
    off the network.
- **UIDs are only 16 bits and sent in clear**, so they can be copied.
- **Data is unencrypted** and can be read or changed by any relay.

Fixes include:
- a network key with message authentication (IEEE 802.15.4 security, or an
  application-layer MAC);
- per-device credentials checked by the root before it allocates;
- rate-limiting of join requests.

## 13. Known limitations

- **Failed parents are not detected** (design question 9). A node whose
  parent dies keeps sending DATA that never arrives.
- **Silent nodes are never removed.** The root does not release the address
  of an active node that stops sending.
- **Routes never expire.** They are only overwritten by newer traffic.
- **No MAC-level ACKs or retries**, because all frames are broadcast. Loss is
  handled only by the application timers.
- **16-bit UIDs could in theory collide** between two boards. The full
  64-bit device ID would remove this.
- **No security** (design question 10).
