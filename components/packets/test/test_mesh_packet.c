#include "unity.h"
#include "mesh_packet.h"

#include <string.h>

TEST_CASE("mesh_packet encode decode roundtrip", "[mesh_packet]")
{
    mesh_pkt_header_t header = {
        .signature = {MESH_PKT_SIGNATURE0, MESH_PKT_SIGNATURE1},
        .protocol_version = 1,
        .pkt_type = MESH_PKT_TYPE_DATA,
        .pkt_id = 0x1234,
        .frag_info = mesh_pkt_make_frag_info(3, 1),
        .src_node_id = 0x0203,
        .dst_node_id = 0x0000,
        .hop_limit = 5,
        .flags = MESH_PKT_FLAG_RELIABLE | MESH_PKT_FLAG_CRITICAL,
        .payload_len = 4,
        .reserved = 0,
    };

    const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
    uint8_t buffer[MESH_PKT_MAX_FRAME_SIZE] = {0};
    size_t written = 0;

    TEST_ASSERT_EQUAL(ESP_OK, mesh_packet_encode(&header, payload, sizeof(payload), buffer, sizeof(buffer), &written));
    TEST_ASSERT_EQUAL_UINT32(MESH_PKT_HEADER_SIZE + sizeof(payload), written);

    mesh_pkt_header_t decoded_header = {0};
    const uint8_t *decoded_payload = NULL;
    size_t decoded_payload_len = 0;

    TEST_ASSERT_EQUAL(ESP_OK, mesh_packet_decode(buffer, written, &decoded_header, &decoded_payload, &decoded_payload_len));

    TEST_ASSERT_EQUAL_UINT8(MESH_PKT_SIGNATURE0, decoded_header.signature[0]);
    TEST_ASSERT_EQUAL_UINT8(MESH_PKT_SIGNATURE1, decoded_header.signature[1]);
    TEST_ASSERT_EQUAL_UINT8(header.protocol_version, decoded_header.protocol_version);
    TEST_ASSERT_EQUAL_UINT8(header.pkt_type, decoded_header.pkt_type);
    TEST_ASSERT_EQUAL_UINT16(header.pkt_id, decoded_header.pkt_id);
    TEST_ASSERT_TRUE(mesh_pkt_is_fragmented(decoded_header.frag_info));
    TEST_ASSERT_EQUAL_UINT8(mesh_pkt_frag_index(header.frag_info), mesh_pkt_frag_index(decoded_header.frag_info));
    TEST_ASSERT_EQUAL_UINT8(mesh_pkt_frag_count(header.frag_info), mesh_pkt_frag_count(decoded_header.frag_info));
    TEST_ASSERT_EQUAL_UINT16(header.src_node_id, decoded_header.src_node_id);
    TEST_ASSERT_EQUAL_UINT16(header.dst_node_id, decoded_header.dst_node_id);
    TEST_ASSERT_EQUAL_UINT8(header.hop_limit, decoded_header.hop_limit);
    TEST_ASSERT_EQUAL_UINT8(header.flags, decoded_header.flags);
    TEST_ASSERT_EQUAL_UINT8(header.payload_len, decoded_header.payload_len);
    TEST_ASSERT_EQUAL_UINT16(header.reserved, decoded_header.reserved);
    TEST_ASSERT_EQUAL_PTR(buffer + MESH_PKT_HEADER_SIZE, decoded_payload);
    TEST_ASSERT_EQUAL_UINT32(sizeof(payload), decoded_payload_len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, decoded_payload, sizeof(payload));
}

TEST_CASE("mesh_packet decode rejects invalid signature", "[mesh_packet]")
{
    mesh_pkt_header_t header = {
        .signature = {MESH_PKT_SIGNATURE0, MESH_PKT_SIGNATURE1},
        .protocol_version = 1,
        .pkt_type = MESH_PKT_TYPE_SYNC,
        .pkt_id = 1,
        .frag_info = 0,
        .src_node_id = 0x0100,
        .dst_node_id = 0xFFFF,
        .hop_limit = 10,
        .flags = MESH_PKT_FLAG_FLOOD,
        .payload_len = 0,
        .reserved = 0,
    };

    uint8_t buffer[MESH_PKT_HEADER_SIZE] = {0};
    TEST_ASSERT_EQUAL(ESP_OK, mesh_packet_encode(&header, NULL, 0, buffer, sizeof(buffer), NULL));

    buffer[0] = 'X';

    mesh_pkt_header_t decoded_header = {0};
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_RESPONSE, mesh_packet_decode(buffer, sizeof(buffer), &decoded_header, NULL, NULL));
}

TEST_CASE("mesh_packet decode rejects nonzero reserved", "[mesh_packet]")
{
    mesh_pkt_header_t header = {
        .signature = {MESH_PKT_SIGNATURE0, MESH_PKT_SIGNATURE1},
        .protocol_version = 1,
        .pkt_type = MESH_PKT_TYPE_ROUTE_REQ,
        .pkt_id = 7,
        .frag_info = 0,
        .src_node_id = 0x0010,
        .dst_node_id = 0x0000,
        .hop_limit = 3,
        .flags = MESH_PKT_FLAG_ROUTE_CTRL | MESH_PKT_FLAG_RELIABLE,
        .payload_len = 0,
        .reserved = 0,
    };

    uint8_t buffer[MESH_PKT_HEADER_SIZE] = {0};
    TEST_ASSERT_EQUAL(ESP_OK, mesh_packet_encode(&header, NULL, 0, buffer, sizeof(buffer), NULL));

    buffer[14] = 0x00;
    buffer[15] = 0x01;

    mesh_pkt_header_t decoded_header = {0};
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, mesh_packet_decode(buffer, sizeof(buffer), &decoded_header, NULL, NULL));
}

TEST_CASE("mesh_packet fragment helpers", "[mesh_packet]")
{
    const uint8_t info = mesh_pkt_make_frag_info(4, 2);
    TEST_ASSERT_TRUE(mesh_pkt_is_fragmented(info));
    TEST_ASSERT_EQUAL_UINT8(2, mesh_pkt_frag_index(info));
    TEST_ASSERT_EQUAL_UINT8(4, mesh_pkt_frag_count(info));

    const uint8_t single = mesh_pkt_make_frag_info(1, 0);
    TEST_ASSERT_FALSE(mesh_pkt_is_fragmented(single));
    TEST_ASSERT_EQUAL_UINT8(0, mesh_pkt_frag_index(single));
    TEST_ASSERT_EQUAL_UINT8(1, mesh_pkt_frag_count(single));
}
