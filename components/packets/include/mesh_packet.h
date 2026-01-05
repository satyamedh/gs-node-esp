#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MESH_PKT_SIGNATURE0 'G'
#define MESH_PKT_SIGNATURE1 'S'
#define MESH_PKT_SIGNATURE_LEN 2
#define MESH_PKT_HEADER_SIZE 16
#define MESH_PKT_MAX_FRAME_SIZE 256
#define MESH_PKT_MAX_PAYLOAD_LEN (MESH_PKT_MAX_FRAME_SIZE - MESH_PKT_HEADER_SIZE)

#define MESH_PKT_FLAG_RELIABLE   (1 << 0)
#define MESH_PKT_FLAG_FLOOD      (1 << 1)
#define MESH_PKT_FLAG_ENCRYPTED  (1 << 2)
#define MESH_PKT_FLAG_ROUTE_CTRL (1 << 3)
#define MESH_PKT_FLAG_CRITICAL   (1 << 7)

#define MESH_PKT_TYPE_FLAG_RESPONSE (1u << 7)
#define MESH_PKT_TYPE_FLAG_ACK      (1u << 6)
#define MESH_PKT_TYPE_BASE_MASK     0x3Fu

typedef enum {
    MESH_PKT_TYPE_SYNC = 0x00,
    MESH_PKT_TYPE_ROUTE_REQ = 0x01,
    MESH_PKT_TYPE_ROUTE_ACK = 0x02,
    MESH_PKT_TYPE_DATA = 0x03,
    MESH_PKT_TYPE_ACK_SUMMARY = 0x04,
    MESH_PKT_TYPE_NACK_ROUTE = 0x05,
    MESH_PKT_TYPE_ROUTE_TEARDOWN = 0x06,
    MESH_PKT_TYPE_INSTALL = 0x07,
    MESH_PKT_TYPE_INSTALL_RESP = 0x08,
} mesh_pkt_type_base_t;

typedef mesh_pkt_type_base_t mesh_pkt_type_t;

static inline uint8_t mesh_pkt_type_make_ack(mesh_pkt_type_base_t base)
{
    return (uint8_t)(base | MESH_PKT_TYPE_FLAG_RESPONSE | MESH_PKT_TYPE_FLAG_ACK);
}

static inline uint8_t mesh_pkt_type_make_nack(mesh_pkt_type_base_t base)
{
    return (uint8_t)(base | MESH_PKT_TYPE_FLAG_RESPONSE);
}

static inline mesh_pkt_type_base_t mesh_pkt_type_base(uint8_t type)
{
    return (mesh_pkt_type_base_t)(type & MESH_PKT_TYPE_BASE_MASK);
}

static inline bool mesh_pkt_type_is_response(uint8_t type)
{
    return (type & MESH_PKT_TYPE_FLAG_RESPONSE) != 0u;
}

static inline bool mesh_pkt_type_is_ack(uint8_t type)
{
    return mesh_pkt_type_is_response(type) && ((type & MESH_PKT_TYPE_FLAG_ACK) != 0u);
}

static inline bool mesh_pkt_type_is_nack(uint8_t type)
{
    return mesh_pkt_type_is_response(type) && ((type & MESH_PKT_TYPE_FLAG_ACK) == 0u);
}

typedef struct {
    uint8_t signature[MESH_PKT_SIGNATURE_LEN];
    uint8_t protocol_version;
    uint8_t pkt_type;
    uint16_t pkt_id;
    uint8_t frag_info;
    uint16_t src_node_id;
    uint16_t dst_node_id;
    uint8_t hop_limit;
    uint8_t flags;
    uint8_t payload_len;
    uint16_t reserved;
} mesh_pkt_header_t;

static inline bool mesh_pkt_is_fragmented(uint8_t frag_info)
{
    return frag_info != 0u;
}

static inline uint8_t mesh_pkt_frag_index(uint8_t frag_info)
{
    return frag_info & 0x0Fu;
}

static inline uint8_t mesh_pkt_frag_count(uint8_t frag_info)
{
    return mesh_pkt_is_fragmented(frag_info) ? ((frag_info >> 4) & 0x0Fu) + 1u : 1u;
}

static inline uint8_t mesh_pkt_make_frag_info(uint8_t total_fragments, uint8_t fragment_index)
{
    if (total_fragments < 2u || total_fragments > 16u || fragment_index >= total_fragments) {
        return 0u;
    }
    return (uint8_t)(((total_fragments - 1u) << 4) | (fragment_index & 0x0Fu));
}

esp_err_t mesh_packet_encode(const mesh_pkt_header_t *header,
                             const uint8_t *payload,
                             size_t payload_len,
                             uint8_t *out_buf,
                             size_t out_buf_len,
                             size_t *out_written_len);

esp_err_t mesh_packet_decode(const uint8_t *buf,
                             size_t buf_len,
                             mesh_pkt_header_t *out_header,
                             const uint8_t **out_payload,
                             size_t *out_payload_len);

#ifdef __cplusplus
}
#endif
