# IEEE 802.15.4 Data Collection Tree – Protocol Description

COMPE 662 · nRF52840 (OzturkLab board) · nRF Connect SDK 3.4 / Zephyr 4.4

## 1. Overview

The root has the fixed address `1:254`. Every other node starts unregistered
and joins through:

```
PROBE -> HEARTBEAT -> JOIN_REQUEST -> JOIN_RESPONSE -> JOIN_ACKNOWLEDGE
```

A registered node sends `DATA` (a sequence number) to the root every second,
relayed up the tree. The root logs every missing packet.

The network is a **cluster tree**. The root is the cluster head of network 1.
When a plain member is chosen as parent, it asks the root for a new network ID
(`NETIDREQ` / `NETIDRESP`), becomes a **ROUTER**, and the joining node becomes
the **CLUSTERHEAD** `N:254` of the new network N.

All code is in `src/main.c`. Set `#define NODE_ROLE` to `ROLE_ROOT` or
`ROLE_NODE`, then build with `west build -b OzturkLab/nrf52840 -p`. All nodes
run the same image. Before it has an address, a node is identified by its
**UID**, a 16-bit hash of the chip's factory ID. Radio: channel 14, PAN
`0x1234`, 0 dBm.

## 2. Addressing

| Address | Meaning |
|---------|---------|
| `1:254` (`0x01FE`) | Root, cluster head of network 1 |
| `N:254` (N = 2–8) | Cluster head of network N (network ID from the root) |
| `N:1` – `N:253` | Members, assigned by the cluster head of network N |
| `255:255` (`0xFFFF`) | Broadcast |
| `255:254` (`0xFFFE`) | Unassigned (joining) node |

**Zephyr assumption:** all frames are MAC broadcast. The per-hop address is
in the application header (`link_source`, `link_destination`), and nodes drop
frames not meant for them. An unregistered node has no address the radio
could filter on, so this is needed for joining. The cost is no MAC ACKs, so
reliability comes from application timers. After joining, a node also sets
its MAC short address to its assigned address.

## 3. Message format

23 bytes, little endian.

| Offset | Size | Field | Purpose |
|--------|------|-------|---------|
| 0 | 2 | Signature | `"OZ"` |
| 2 | 1 | Version | `1` |
| 3 | 1 | Message type | 1–8 |
| 4 | 2 | Source | Originator |
| 6 | 2 | Destination | Final destination |
| 8 | 2 | Link source | Sender of this hop |
| 10 | 2 | Link destination | Next hop |
| 12 | 2 | Parent | Selected or current parent |
| 14 | 2 | Assigned address | Address being given out |
| 16 | 1 | Hop count | Distance from the root (root = 0) |
| 17 | 2 | Sequence | Duplicate detection |
| 19 | 2 | Node UID | Identifies a node before it has an address |
| 21 | 2 | Value | HEARTBEAT: RSSI. JOIN_RESPONSE / NETIDRESP: status. DATA: value |

| Type | # | From → To | Notes |
|------|---|-----------|-------|
| PROBE | 1 | joiner → broadcast | seq, UID |
| HEARTBEAT | 2 | responder → joiner, or child ↔ parent | probe reply: hop, parent, probe RSSI, echoed seq/UID. Also used for parent checks (§5.3) |
| JOIN_REQUEST | 3 | joiner → selected parent | one hop |
| JOIN_RESPONSE | 4 | cluster head / router → joiner | one hop; assigned address, status, echoed seq/UID |
| JOIN_ACKNOWLEDGE | 5 | new node → its cluster head | a new cluster head acks to the root, via its router |
| DATA | 6 | node → root | relayed up |
| NETIDREQ | 7 | member → root | UID = the joiner's UID |
| NETIDRESP | 8 | root → member | assigned = `N:254`, status |

**Status:** 0 = OK, 1 = POOL_EXHAUSTED (cluster or network IDs full),
2 = NOT_REGISTERED (the cluster head doesn't know this address/UID: rejoin).

**Validation:** frames with the wrong length, signature, version or type are
dropped and logged as `INVALID packet ignored: <reason>`. Handlers also drop
meaningless packets, such as a PROBE not from `255:254`.

## 4. Node state machine

```
            boot / join failed / NOT_REGISTERED / parent lost
                              |
                              v
                     +----------------+
                     |  UNREGISTERED  |  waits for a back-off
                     +----------------+
                              v
                     +----------------+   no HEARTBEAT in 1.5 s:
                     |    PROBING     |---+ probe again
                     +----------------+<--+
                              | pick best parent, send JOIN_REQUEST
                              v
               +-----------------------------+   no reply in 2.5 s: resend
               |  WAITING_FOR_JOIN_RESPONSE  |   (3 sends, then UNREGISTERED)
               +-----------------------------+
                 | got N:1..253      | got N:254
                 v                   v
          +------------+      +-------------+
          | REGISTERED |      | CLUSTERHEAD |  gives out N:1..253
          +------------+      +-------------+
                 | JOIN_REQUEST + NETIDRESP
                 v
          +------------+
          |   ROUTER   |  links the new cluster to its parent
          +------------+
```

| State | Behaviour |
|-------|-----------|
| UNREGISTERED | Address `255:254`. Sends nothing. |
| PROBING | Sends PROBE, collects HEARTBEATs for 1.5 s. |
| WAITING_FOR_JOIN_RESPONSE | 3 attempts of 2.5 s, same sequence number. |
| REGISTERED | Sends DATA every 1 s, checks its parent every 5 s, answers probes. |
| CLUSTERHEAD | Like REGISTERED, and allocates addresses in its network. The root starts here. |
| ROUTER | Like REGISTERED, relays for one new cluster, no longer answers probes. |

## 5. Protocol behaviour

### 5.1 Discovery and parent selection

A registered node answers a PROBE with a HEARTBEAT, unless it is at the hop
limit (4), is a full cluster head, or is a router. Replies are delayed by
`(address & 7) × 4` ms to reduce collisions.

The joiner keeps replies that match its current probe (UID and sequence), up
to 8, and picks the parent with:
1. the lowest hop count,
2. then the strongest RSSI (measured by the parent on our probe),
3. then the lowest address.

### 5.2 Routing

- **Join is one hop:** JOIN_REQUEST goes to the parent, and the JOIN_RESPONSE
  comes straight back.
- **Up:** DATA, NETIDREQ and a new head's JOIN_ACKNOWLEDGE go parent by
  parent to the root.
- **Down:** every relay records "X is reached via neighbour N" from upward
  traffic (32 entries). NETIDRESP and NOT_REGISTERED follow these routes.

### 5.3 Parent loss

Every 5 s a child sends a HEARTBEAT check to its parent, and the parent
answers. After 3 missed answers (about 15 s), the child logs `PARENT LOST`
and rejoins. Its cluster head recognises its UID and gives back the same
address.

### 5.4 New clusters

1. Node X probes. The full root stays silent, and member M answers.
2. X sends JOIN_REQUEST to M.
3. M sends NETIDREQ to the root.
4. The root reserves the lowest free network ID N (2–8) for X's UID and
   replies with NETIDRESP (`N:254`).
5. M becomes ROUTER and sends JOIN_RESPONSE `N:254` to X.
6. X becomes CLUSTERHEAD and acks to the root through M. The root marks
   network N active.
7. Later nodes that join X get `N:1`, `N:2`, ….

### 5.5 Address allocation (every cluster head)

On JOIN_REQUEST:
- **Same UID, same sequence:** a duplicate, so the original response is resent.
- **Same UID, new sequence:** a rejoin, so the node keeps its address.
- **New UID:** the lowest free ID is reserved as *pending*, or POOL_EXHAUSTED
  if the cluster is full.

The record becomes *active* on JOIN_ACKNOWLEDGE. Without one, JOIN_RESPONSE is
resent every 3 s, 3 times, and then the address is released. Requests are
handled one at a time, so simultaneous joins always get different addresses,
and each node only accepts the response with its own UID.

If DATA arrives from an address the cluster head doesn't hold for that UID
(lost ACK, or a rebooted head), it replies NOT_REGISTERED and the node rejoins.

The root tracks the last DATA sequence of every node and logs gaps
(`MISSING DATA`), duplicates and out-of-order packets.

### 5.6 Reliability summary

| Situation | Behaviour |
|-----------|-----------|
| No HEARTBEAT | Probe again every 1.5 s |
| JOIN_RESPONSE lost | JOIN_REQUEST resent (same seq), 3 times |
| Duplicate JOIN_REQUEST / NETIDREQ | Same response resent, no new allocation |
| NETIDRESP lost | NETIDREQ resent every 2 s, 3 times |
| JOIN_ACKNOWLEDGE lost | JOIN_RESPONSE resent; the node re-acks. Then released and NOT_REGISTERED |
| Node reboots | Random starting sequence; keeps its address (same UID) |
| Parent lost | Rejoin after 3 missed checks |
| Invalid packet | Dropped and logged |

## 6. Test cases

Test switches are `#define TEST_*` near the top of `src/main.c`.

| # | Test | Setup | Expected log |
|---|------|-------|--------------|
| 1 | Single join | Root + 1 node | Node: `TX PROBE` → `PARENT SELECTED 1:254` → `TX JOIN_REQUEST` → `REGISTERED as 1:1`. Root: `ALLOCATED 1:1 (pending)` → `NODE ACTIVE 1:1` |
| 2 | Multiple nodes | Root + 3 nodes | Root table: `1:1`, `1:2`, `1:3` ACTIVE, different UIDs |
| 3 | Simultaneous join | Reset two nodes together | Two `ALLOCATED` lines with different addresses |
| 4 | Lost response | Root: `TEST_DROP_FIRST_JOIN_RESPONSE 1` | Node: `JOIN_RESPONSE timeout, retransmitting JOIN_REQUEST (attempt 2/3, same seq=N)` |
| 5 | Duplicate request | Same as 4 | Root: `DUPLICATE JOIN_REQUEST ... retransmit original response`, no second `ALLOCATED` |
| 6 | No root | Nodes only | `No HEARTBEAT received, re-probing`, repeated |
| 7 | Invalid packet | Node: `TEST_SEND_INVALID_PACKETS 1` | Root: `INVALID packet ignored: bad signature`, then `bad protocol version` |
| 8 | Data forwarding | Same as 9 | Router: `FORWARD DATA (src=2:254)`. Root: `DATA RX from 2:254 ... via 1:1` |
| 9 | New cluster | `TEST_CLUSTER_LIMIT 1` on all images. Power on A, then B, then C | A = `1:1`. Root: `PROBE not answered: cluster 1 is full`. A: `TX NETIDREQ` → `STATE REGISTERED -> ROUTER`. Root: `NETWORK 2 allocated` → `NETWORK 2 ACTIVE`. B: `CLUSTER HEAD of new network 2 as 2:254`. C: `REGISTERED as 2:1`; root logs `DATA RX from 2:1` |

Other switches:
- `TEST_CLUSTER_LIMIT N` limits each cluster head to N members (0 = normal,
  253). The spec's Test 9 value is 2; 1 shows the same with three nodes.
- `TEST_DROP_FIRST_JOIN_ACK` (node): lost acknowledgement (question 6).
- `TEST_IGNORE_ROOT_HEARTBEAT` (node): forces a new cluster.
- **Parent loss:** in the test 9 setup, power off A. B logs `PARENT LOST`
  after about 15 s and probes again.

**Packet evidence.** No sniffer was available, so the serial log replaces
Wireshark. Each TX/RX frame prints one line with all header fields, the state
and the RSSI. `DUMP_RAW_FRAMES 1` also prints the raw bytes (starting
`4F 5A 01`).

**Changes from the starting code:** fixed roles were replaced by the join
protocol; every node both sends (AF_PACKET socket) and receives (`net_context`
callback, for RSSI); the short address is set at join time; the packet format
was extended to 23 bytes.

## 7. Design questions

**1. Why does an unregistered node use a special address?** Every message
needs a source. `255:254` can never be assigned, so a joiner can't clash with
a real node and receivers can tell it isn't in the tree yet. Since all
joiners share it, the UID tells them apart.

**2. Why must the root prevent duplicate addresses?** Addresses route and
identify traffic. Two nodes on one address would get each other's messages
and mix their DATA, causing false missing/duplicate reports.

**3. What if two nodes select the same parent?** A cluster head gives them
different addresses, one at a time. A plain member serves only the first
(it creates one cluster); the second times out and picks another parent.

**4. How can RSSI improve parent selection?** Hop count alone may pick a
parent at the edge of range. Among equal hops, the strongest RSSI means
fewer losses. A long-term link-quality average would be better than one
sample.

**5. How should a node rejoin after losing its parent?** Drop its address,
go back to UNREGISTERED, probe and join a new parent with a new sequence.
The cluster head recognises the UID and returns the same address.

**6. What if the join acknowledgment is lost?** The cluster head keeps the
address pending and resends JOIN_RESPONSE, and the node re-acks. If every
ACK is lost, the address is released, and the node's next DATA gets
NOT_REGISTERED, so it rejoins.

**7. Probe replies, periodic heartbeats, or both?** Both, for different jobs.
Nodes only answer probes for joining (no traffic when nobody joins, and
replies carry RSSI). Each child exchanges a heartbeat with its parent every
5 s for liveness.

**8. How could the protocol support multiple network IDs?** Implemented
(§5.4): the root hands out network IDs via NETIDREQ/NETIDRESP, and each new
cluster head allocates its own `N:1`–`N:253`.

**9. How can the tree detect a failed parent?** Parent checks every 5 s; 3
missed answers means failed (§5.3). Acknowledging every DATA would be faster
but doubles traffic.

**10. Security problems?** No authentication: anyone can pose as the root or a
parent, flood JOIN_REQUESTs to use up addresses, or forge NOT_REGISTERED to
kick nodes off. UIDs are short and in clear, and data is unencrypted. Fixes:
802.15.4 security or message authentication, per-device credentials, and
rate-limiting joins.

## 8. Known limitations

- Parent loss takes about 15 s to detect, and DATA in that time is lost.
- Silent nodes and unused network IDs are never released.
- Routes never expire, they are only overwritten.
- No MAC ACKs (all frames are broadcast).
- 16-bit UIDs could in theory collide.
- A router serves only one new cluster.
- A full cluster head ignores its own rejoining members, so they form a new
  cluster instead.
