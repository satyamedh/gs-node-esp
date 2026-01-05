#include "test_mode.h"

#include "sdkconfig.h"

#include "esp_err.h"

#if CONFIG_GS_TEST_MODE_ENABLE

#include <stdint.h>

#include "app_devices.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "interrupt_dispatcher.h"
#include "mesh_packet.h"
#include "packets_payload_sensor_data.h"

#define TEST_MODE_INTERVAL_MS      5000UL
#define TEST_MODE_ACK_TIMEOUT_MS   10000UL
#define TEST_MODE_QUEUE_DEPTH      8

typedef struct {
	uint16_t pkt_id;
	uint16_t src_node_id;
	uint16_t dst_node_id;
	uint8_t pkt_type;
	uint8_t base_type;
	uint8_t flags;
	uint8_t hop_limit;
	uint8_t payload_len;
	int16_t rssi_dbm;
	int16_t snr_db;
	int16_t signal_rssi_dbm;
	uint64_t rx_timestamp_ms;
	uint64_t observer_timestamp_ms;
} test_mode_ack_event_t;

static const char *TAG = "test_mode";

static TaskHandle_t s_test_task = NULL;
static QueueHandle_t s_ack_queue = NULL;

static void test_mode_ack_observer(const interrupt_dispatcher_ack_info_t *info, void *ctx)
{
	(void)ctx;
	if ((info == NULL) || (s_ack_queue == NULL)) {
		return;
	}

	test_mode_ack_event_t event = {
		.pkt_id = info->pkt_id,
		.src_node_id = info->src_node_id,
		.dst_node_id = info->dst_node_id,
		.pkt_type = info->pkt_type,
		.base_type = info->base_type,
		.flags = info->flags,
		.hop_limit = info->hop_limit,
		.payload_len = info->payload_len,
		.rssi_dbm = info->rssi_dbm,
		.snr_db = info->snr_db,
		.signal_rssi_dbm = info->signal_rssi_dbm,
		.rx_timestamp_ms = info->timestamp_ms,
		.observer_timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000ULL),
	};

	if (xQueueSend(s_ack_queue, &event, 0) != pdPASS) {
		ESP_LOGW(TAG, "ACK queue full; dropping pkt_id=0x%04X", (unsigned)info->pkt_id);
	}
}

static bool test_mode_wait_for_ack(uint16_t pkt_id, uint64_t send_timestamp_ms)
{
	if (s_ack_queue == NULL) {
		return false;
	}

	const TickType_t total_wait = pdMS_TO_TICKS(TEST_MODE_ACK_TIMEOUT_MS);
	const TickType_t deadline = xTaskGetTickCount() + total_wait;

	for (;;) {
		TickType_t now = xTaskGetTickCount();
		if (now >= deadline) {
			break;
		}

		TickType_t remaining = deadline - now;
		test_mode_ack_event_t event = {0};
		if (xQueueReceive(s_ack_queue, &event, remaining) != pdPASS) {
			break;
		}

		if ((event.base_type != MESH_PKT_TYPE_DATA) || (event.pkt_id != pkt_id)) {
			continue;
		}

		uint64_t latency_ms = 0;
		if (event.rx_timestamp_ms >= send_timestamp_ms) {
			latency_ms = event.rx_timestamp_ms - send_timestamp_ms;
		}

		uint64_t process_delay_ms = 0;
		if (event.observer_timestamp_ms >= event.rx_timestamp_ms) {
			process_delay_ms = event.observer_timestamp_ms - event.rx_timestamp_ms;
		}

		ESP_LOGI(TAG,
				 "TEST_MODE_ACK pkt_id=0x%04X src=0x%04X dst=0x%04X base_type=0x%02X pkt_type=0x%02X flags=0x%02X hop_limit=%u payload_len=%u rssi_dbm=%d snr_db=%d signal_rssi_dbm=%d send_ts_ms=%llu rx_ts_ms=%llu latency_ms=%llu process_delay_ms=%llu",
				 (unsigned)pkt_id,
				 (unsigned)event.src_node_id,
				 (unsigned)event.dst_node_id,
				 (unsigned)event.base_type,
				 (unsigned)event.pkt_type,
				 (unsigned)event.flags,
				 (unsigned)event.hop_limit,
				 (unsigned)event.payload_len,
				 (int)event.rssi_dbm,
				 (int)event.snr_db,
				 (int)event.signal_rssi_dbm,
				 (unsigned long long)send_timestamp_ms,
				 (unsigned long long)event.rx_timestamp_ms,
				 (unsigned long long)latency_ms,
				 (unsigned long long)process_delay_ms);
		return true;
	}

	return false;
}

static void test_mode_task(void *arg)
{
	(void)arg;
	const TickType_t interval_ticks = pdMS_TO_TICKS(TEST_MODE_INTERVAL_MS);

	for (;;) {
		app_device_handles_t *handles = app_device_handles_get();

		packets_payload_sensor_data_t payload;
		packets_payload_sensor_data_init(&payload);

		esp_err_t collect_err = (handles != NULL) ? packets_payload_sensor_data_collect(handles, &payload) : ESP_ERR_INVALID_STATE;
		if (collect_err != ESP_OK) {
			ESP_LOGW(TAG, "Sensor data collect failed: %s", esp_err_to_name(collect_err));
			vTaskDelay(interval_ticks);
			continue;
		}

		uint8_t payload_buf[MESH_PKT_MAX_PAYLOAD_LEN] = {0};
		size_t payload_len = 0;
		esp_err_t serialize_err = packets_payload_sensor_data_serialize(&payload, payload_buf, sizeof(payload_buf), &payload_len);
		if (serialize_err != ESP_OK) {
			ESP_LOGW(TAG, "Sensor data serialise failed: %s", esp_err_to_name(serialize_err));
			vTaskDelay(interval_ticks);
			continue;
		}

		mesh_pkt_header_t header = {0};
		header.signature[0] = MESH_PKT_SIGNATURE0;
		header.signature[1] = MESH_PKT_SIGNATURE1;
		header.protocol_version = 1;
		header.pkt_type = MESH_PKT_TYPE_DATA;
		header.pkt_id = interrupt_dispatcher_next_pkt_id();
		header.frag_info = 0;
		header.src_node_id = (uint16_t)CONFIG_GS_NODE_ID;
		header.dst_node_id = (uint16_t)CONFIG_GS_TEST_MODE_TARGET_NODE_ID;
		header.hop_limit = 5;
		header.flags = MESH_PKT_FLAG_RELIABLE;
		header.payload_len = (uint8_t)payload_len;
		header.reserved = 0;

		uint8_t frame[MESH_PKT_MAX_FRAME_SIZE] = {0};
		size_t frame_len = 0;
		esp_err_t encode_err = mesh_packet_encode(&header, payload_buf, payload_len, frame, sizeof(frame), &frame_len);
		if (encode_err != ESP_OK) {
			ESP_LOGW(TAG, "Mesh packet encode failed: %s", esp_err_to_name(encode_err));
			vTaskDelay(interval_ticks);
			continue;
		}

		if (s_ack_queue != NULL) {
			(void)xQueueReset(s_ack_queue);
		}

		const uint64_t send_timestamp_ms = (uint64_t)(esp_timer_get_time() / 1000ULL);
		esp_err_t send_err = interrupt_dispatcher_send_mesh_frame(frame, frame_len);
		if (send_err != ESP_OK) {
			ESP_LOGW(TAG, "Mesh frame send failed: %s", esp_err_to_name(send_err));
			vTaskDelay(interval_ticks);
			continue;
		}

		ESP_LOGI(TAG,
				 "Test mode DATA packet queued: dst=0x%04X pkt_id=0x%04X len=%u",
				 (unsigned)header.dst_node_id,
				 (unsigned)header.pkt_id,
				 (unsigned)frame_len);

		bool ack_received = test_mode_wait_for_ack(header.pkt_id, send_timestamp_ms);
		if (!ack_received) {
			ESP_LOGW(TAG,
					 "No ACK received for pkt_id=0x%04X within %u ms",
					 (unsigned)header.pkt_id,
					 (unsigned)TEST_MODE_ACK_TIMEOUT_MS);
		}

		vTaskDelay(interval_ticks);
	}
}

esp_err_t test_mode_start(void)
{
	if (s_test_task != NULL) {
		return ESP_OK;
	}

	if (s_ack_queue == NULL) {
		s_ack_queue = xQueueCreate(TEST_MODE_QUEUE_DEPTH, sizeof(test_mode_ack_event_t));
		if (s_ack_queue == NULL) {
			return ESP_ERR_NO_MEM;
		}
	} else {
		(void)xQueueReset(s_ack_queue);
	}

	esp_err_t observer_err = interrupt_dispatcher_register_ack_observer(test_mode_ack_observer, NULL);
	if (observer_err != ESP_OK) {
		QueueHandle_t queue = s_ack_queue;
		s_ack_queue = NULL;
		vQueueDelete(queue);
		return observer_err;
	}

	BaseType_t created = xTaskCreate(test_mode_task,
									 "test_mode",
									 4096,
									 NULL,
									 tskIDLE_PRIORITY + 3,
									 &s_test_task);
	if (created != pdPASS) {
		s_test_task = NULL;
		(void)interrupt_dispatcher_register_ack_observer(NULL, NULL);
		QueueHandle_t queue = s_ack_queue;
		s_ack_queue = NULL;
		vQueueDelete(queue);
		return ESP_ERR_NO_MEM;
	}

	ESP_LOGI(TAG,
			 "Radio test mode started: dst=0x%04X interval=%lu ms",
			 (unsigned)CONFIG_GS_TEST_MODE_TARGET_NODE_ID,
			 (unsigned long)TEST_MODE_INTERVAL_MS);

	return ESP_OK;
}

esp_err_t test_mode_stop(void)
{
	if (s_test_task != NULL) {
		TaskHandle_t task = s_test_task;
		s_test_task = NULL;
		vTaskDelete(task);
	}

	(void)interrupt_dispatcher_register_ack_observer(NULL, NULL);

	if (s_ack_queue != NULL) {
		QueueHandle_t queue = s_ack_queue;
		s_ack_queue = NULL;
		vQueueDelete(queue);
	}

	return ESP_OK;
}

#else

esp_err_t test_mode_start(void)
{
	return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t test_mode_stop(void)
{
	return ESP_OK;
}

#endif
