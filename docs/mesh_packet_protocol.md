# Mesh Packet Protocol

## Design Goals
- Operate over low-power LoRa links with a 256-byte frame limit and minimal power draw.
- Support decentralized routing with a single master node (ID `0x0000`) reachable via multi-hop.
- Maintain consistent node location awareness through flooded sync messages stored on LittleFS.
- Provide fragmentation, reliability, and duplicate suppression without relying on transport layers.
- Keep the packet header length constant while leaving space for future extension.

## Frame Layout
Each packet starts with a fixed 16-byte header followed by payload bytes and the radio-provided CRC.

| Offset | Field | Size (bytes) | Description |
|--------|-------|--------------|-------------|
| 0 | `SIGNATURE` | 2 | ASCII `"GS"`; ensures alignment and quick rejection of foreign frames. |
| 2 | `PROTOCOL_VERSION` | 1 | Major protocol version; receivers drop packets whose version they do not understand. |
| 3 | `PKT_TYPE` | 1 | Enumerated type identifying payload semantics. |
| 4 | `PKT_ID` | 2 | Sender-scoped monotonically incrementing identifier; duplicates suppressed per `<SRC_NODE_ID, PKT_ID>`. |
| 6 | `FRAG_INFO` | 1 | Fragment metadata (see Fragmentation). |
| 7 | `SRC_NODE_ID` | 2 | Sender ID (16-bit). Master node is `0x0000`. |
| 9 | `DST_NODE_ID` | 2 | Intended recipient. `0xFFFF` denotes flooded broadcast. |
| 11 | `HOP_LIMIT` | 1 | Decremented by each forwarder; frames with zero are dropped to prevent loops. |
| 12 | `FLAGS` | 1 | Bitfield controlling reliability, flooding, security, etc. |
| 13 | `PAYLOAD_LEN` | 1 | Number of payload bytes immediately following the header. |
| 14 | `RESERVED` | 2 | Must be zero; available for future extensions (e.g., QoS class). |

Payload bytes start at offset 16. All multi-byte integers use big-endian (network) order.

## Fragmentation
- `FRAG_INFO` packs two 4-bit values: `total_fragments_minus_one` in bits 7:4 and `fragment_index` in bits 3:0.
- For unfragmented packets, `FRAG_INFO` must be `0x00` and `PAYLOAD_LEN` carries the full payload length.
- Fragmented packets set `total_fragments_minus_one` to `N-1` (1–15) and increment `fragment_index` from 0.
- Maximum fragments per packet exchange: 16 (payload capacity ≈ 240 bytes per fragment after accounting for the 16-byte header).

Forwarders propagate fragments while caching `<SRC_NODE_ID, PKT_ID, fragment_index>` until delivery is complete or the cache timer expires.

## Flags
`FLAGS` bits are defined as follows (bit 0 is LSB):

- Bit 0 (`RELIABLE`): Set when the sender expects an `ACK_SUMMARY`. Forwarders retain state until the exchange completes.
- Bit 1 (`FLOOD`): Indicates the packet should be rebroadcast by every node that has not yet seen `<SRC_NODE_ID, PKT_ID>`.
- Bit 2 (`ENC`): Payload is encrypted/authenticated; contents interpreted only by peers with the appropriate keys.
- Bit 3 (`ROUTE_CTRL`): Payload carries control-plane data (routes, sync). Useful for priority handling.
- Bits 4–6: Reserved, must be zero.
- Bit 7 (`CRITICAL`): Marks packets that should be retried aggressively (e.g., alarms).

## Packet Types
| Value | Name | Reliable? | Description |
|-------|------|-----------|-------------|
| `0x00` | `SYNC` | No | Flooded advertisement of node location, capabilities, and availability. Stored in LittleFS. |
| `0x01` | `ROUTE_REQ` | Yes | Proposed hop list from source to destination. Intermediate nodes validate inclusion and cache forwarding state. |
| `0x02` | `ROUTE_ACK` | No | Confirms or rejects a `ROUTE_REQ`; payload includes acceptance flag and optional error code. |
| `0x03` | `DATA` | Yes/No | Application payload. `FLAGS.RELIABLE` determines whether ACKs are expected. |
| `0x04` | `ACK_SUMMARY` | N/A | Bitfield describing received fragments. Sent only by the final destination. |
| `0x05` | `NACK_ROUTE` | N/A | Indicates route failure along with diagnostic reason codes. |
| `0x06` | `ROUTE_TEARDOWN` | No | Optional notification that cached forwarding state can be cleared early. |

Future packet types reserve the range `0x10–0x1F` for vendor-specific features.

## Payload Sketches
### SYNC (`PKT_TYPE = 0x00`)
```
struct {
    uint32_t sync_epoch;      // Monotonic epoch per node.
    int32_t latitude_e7;      // Degrees × 1e7.
    int32_t longitude_e7;     // Degrees × 1e7.
    int16_t altitude_dm;      // Decimetres.
    uint16_t capabilities;    // Bitmask: sensors, relay strength, etc.
    uint16_t metrics;         // Optional link-quality hints (RSSI, SNR buckets).
}
```
Flooded with `FLAGS.FLOOD = 1` and `HOP_LIMIT` large enough to reach the full mesh. Nodes overwrite older entries where `sync_epoch` increases or `last_seen` ages out.

### ROUTE_REQ (`PKT_TYPE = 0x01`)
```
struct {
    uint16_t route_version;   // Incremented on re-plan.
    uint16_t hop_count;       // Number of 16-bit IDs in hop_list (including destination).
    uint16_t hop_list[];      // Ordered list; first entry is next hop after sender.
    uint16_t cost;            // Optional path cost (A* score).
    uint16_t expiry_s;        // Validity window for this route.
}
```
Intermediate nodes confirm the sender is the upstream neighbor listed directly before them; mismatches trigger `NACK_ROUTE` with reason `MISMATCHED_PATH`.

### ROUTE_ACK (`PKT_TYPE = 0x02`)
```
struct {
    uint16_t route_version;
    uint8_t accepted;         // 1 = success, 0 = failure.
    uint8_t reason_code;      // Failure reason if `accepted` == 0.
}
```

### DATA (`PKT_TYPE = 0x03`)
```
struct {
    uint32_t timestamp_s;     // Seconds since epoch or mission start.
    uint8_t topic;            // Application-specific channel or sensor type.
    uint8_t reserved;         // Align payload to 4-byte boundary if needed.
    uint8_t application_payload[]; // Variable length up to PAYLOAD_LEN.
}
```
`FLAGS.RELIABLE` determines whether the destination emits `ACK_SUMMARY`.

### ACK_SUMMARY (`PKT_TYPE = 0x04`)
```
struct {
    uint16_t pkt_id;          // Echoed to help late listeners.
    uint16_t expected_frags;  // Total fragments expected for the transfer.
    uint16_t bitmap_len;      // Number of bytes in fragment bitmap.
    uint8_t bitmap[];         // Bit i == 1 means fragment i received.
    uint16_t retry_hint_ms;   // Sender backoff suggestion before retransmit.
}
```
If any bits are zero, the source retransmits only those fragments, reusing the original `PKT_ID` and `FRAG_INFO` values.

### NACK_ROUTE (`PKT_TYPE = 0x05`)
```
struct {
    uint16_t route_version;
    uint8_t reason_code;      // Enumerated: timeout, hop_unreachable, stale_path, etc.
    uint8_t failing_hop_idx;  // Index into hop_list identifying the problem link.
}
```

### ROUTE_TEARDOWN (`PKT_TYPE = 0x06`)
```
struct {
    uint16_t route_version;
}
```
Allows early release of forwarding state after reliable delivery completes or is cancelled.

## Forwarding State Machine
1. On `ROUTE_REQ`, nodes store `{route_version, pkt_id, upstream_id, downstream_id, expiry}` and emit `ROUTE_ACK` on success.
2. For reliable transfers, forwarders maintain fragment bitmaps per `<SRC_NODE_ID, PKT_ID>` to avoid retransmitting duplicates and to respond to retries quickly.
3. Cached state expires after `expiry` seconds or if `ROUTE_TEARDOWN` arrives. Wrapping `PKT_ID` values are safe because caches store timestamps and reject entries older than the wrap guard window.
4. `HOP_LIMIT` decrements at each forward; zero means drop and optionally emit `NACK_ROUTE` with `reason_code = TTL_EXPIRED`.

## Duplicate Suppression & Flood Control
- Every node keeps a sliding window of recently seen `<SRC_NODE_ID, PKT_ID>` pairs with a small Bloom filter or hash table.
- Flooded packets (`FLAGS.FLOOD`) are rebroadcast once with randomized delay (e.g., 5–20 ms) to reduce collisions.
- Non-flood packets are forwarded strictly according to cached route state; unexpected packets are dropped silently to prevent looping.

## Persistence & Path Planning
- SYNC payloads are stored in LittleFS along with `last_seen` timestamps and optional link-quality metrics.
- A* pathfinding uses stored GPS coordinates; edges are valid when the great-circle distance between nodes is ≤ 8 km and link metrics exceed a minimum threshold.
- Route recomputation increments `route_version` so stale forwarding state is easily detected.

## Implementation Checklist
- Define `enum mesh_pkt_type` and `mesh_pkt_header_t` under `components/packets/include/` for reuse.
- Provide encode/decode helpers that validate signature, version, and `PAYLOAD_LEN` bounds.
- Implement fragment assembler that feeds the bitmap-driven retransmission flow.
- Add tests covering: header parsing, fragment wrap-around, flood suppression, route acceptance/rejection, and ACK bitmap handling.
- Document reason codes, capability bits, and topic IDs in the same header to keep interoperability stable.
