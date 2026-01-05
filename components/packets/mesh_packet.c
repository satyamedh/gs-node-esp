#include "mesh_packet.h"

#include <string.h>

#define HIGH_BYTE(x) (uint8_t)(((x) >> 8) & 0xFFu)
#define LOW_BYTE(x) (uint8_t)((x) & 0xFFu)

static inline uint16_t read_u16_be(const uint8_t *src)
{
    return (uint16_t)((src[0] << 8) | src[1]);
}

static inline void write_u16_be(uint8_t *dst, uint16_t value)
{
    dst[0] = HIGH_BYTE(value);
    dst[1] = LOW_BYTE(value);
}

esp_err_t mesh_packet_encode(const mesh_pkt_header_t *header,
                             const uint8_t *payload,
                             size_t payload_len,
                             uint8_t *out_buf,
                             size_t out_buf_len,
                             size_t *out_written_len)
{
    if (!header || !out_buf) {
        return ESP_ERR_INVALID_ARG;
    }

    if (header->signature[0] != (uint8_t)MESH_PKT_SIGNATURE0 ||
        header->signature[1] != (uint8_t)MESH_PKT_SIGNATURE1) {
        return ESP_ERR_INVALID_ARG;
    }

    if (header->payload_len != payload_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (payload_len > MESH_PKT_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (header->reserved != 0u) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t total_len = MESH_PKT_HEADER_SIZE + payload_len;
    if (out_buf_len < total_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (payload_len > 0 && !payload) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t frag_count = mesh_pkt_frag_count(header->frag_info);
    if (mesh_pkt_is_fragmented(header->frag_info) && mesh_pkt_frag_index(header->frag_info) >= frag_count) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(out_buf, 0, total_len);

    out_buf[0] = header->signature[0];
    out_buf[1] = header->signature[1];
    out_buf[2] = header->protocol_version;
    out_buf[3] = header->pkt_type;
    write_u16_be(&out_buf[4], header->pkt_id);
    out_buf[6] = header->frag_info;
    write_u16_be(&out_buf[7], header->src_node_id);
    write_u16_be(&out_buf[9], header->dst_node_id);
    out_buf[11] = header->hop_limit;
    out_buf[12] = header->flags;
    out_buf[13] = header->payload_len;
    write_u16_be(&out_buf[14], header->reserved);

    if (payload_len > 0) {
        memcpy(out_buf + MESH_PKT_HEADER_SIZE, payload, payload_len);
    }

    if (out_written_len) {
        *out_written_len = total_len;
    }

    return ESP_OK;
}

esp_err_t mesh_packet_decode(const uint8_t *buf,
                             size_t buf_len,
                             mesh_pkt_header_t *out_header,
                             const uint8_t **out_payload,
                             size_t *out_payload_len)
{
    if (!buf || !out_header) {
        return ESP_ERR_INVALID_ARG;
    }

    if (buf_len < MESH_PKT_HEADER_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (buf[0] != (uint8_t)MESH_PKT_SIGNATURE0 || buf[1] != (uint8_t)MESH_PKT_SIGNATURE1) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    mesh_pkt_header_t header = {0};
    header.signature[0] = buf[0];
    header.signature[1] = buf[1];
    header.protocol_version = buf[2];
    header.pkt_type = buf[3];
    header.pkt_id = read_u16_be(&buf[4]);
    header.frag_info = buf[6];
    header.src_node_id = read_u16_be(&buf[7]);
    header.dst_node_id = read_u16_be(&buf[9]);
    header.hop_limit = buf[11];
    header.flags = buf[12];
    header.payload_len = buf[13];
    header.reserved = read_u16_be(&buf[14]);

    if (header.payload_len > MESH_PKT_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (header.reserved != 0u) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t frag_count = mesh_pkt_frag_count(header.frag_info);
    if (mesh_pkt_is_fragmented(header.frag_info) && mesh_pkt_frag_index(header.frag_info) >= frag_count) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (buf_len < MESH_PKT_HEADER_SIZE + header.payload_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    *out_header = header;

    if (out_payload) {
        *out_payload = buf + MESH_PKT_HEADER_SIZE;
    }

    if (out_payload_len) {
        *out_payload_len = header.payload_len;
    }

    return ESP_OK;
}
