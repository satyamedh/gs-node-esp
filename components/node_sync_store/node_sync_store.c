#include "node_sync_store.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "app_littlefs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define NODE_SYNC_STORE_TAG "node_sync_store"

#define NODE_SYNC_STORE_RECORD_VERSION (1u)
#define NODE_SYNC_STORE_RESERVED_BYTE  (0u)
#define NODE_SYNC_STORE_RECORD_SIZE    (12u + PACKETS_PAYLOAD_SYNC_ENCODED_SIZE)

static const char *s_store_path = APP_LITTLEFS_BASE_PATH "/sync_log.bin";
static SemaphoreHandle_t s_mutex = NULL;

static inline void write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static inline uint16_t read_u16_le(const uint8_t *src)
{
    return (uint16_t)src[0] | (uint16_t)(src[1] << 8);
}

static inline void write_u64_le(uint8_t *dst, uint64_t value)
{
    for (size_t i = 0; i < 8; ++i) {
        dst[i] = (uint8_t)((value >> (8u * i)) & 0xFFu);
    }
}

static inline uint64_t read_u64_le(const uint8_t *src)
{
    uint64_t value = 0;
    for (size_t i = 0; i < 8; ++i) {
        value |= ((uint64_t)src[i] << (8u * i));
    }
    return value;
}

static esp_err_t ensure_mutex(void)
{
    if (s_mutex != NULL) {
        return ESP_OK;
    }

    s_mutex = xSemaphoreCreateMutex();
    if (s_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static esp_err_t errno_to_esp_err(int error)
{
    switch (error) {
    case ENOENT:
        return ESP_ERR_NOT_FOUND;
    case ENOSPC:
        return ESP_ERR_NO_MEM;
    case EACCES:
        return ESP_ERR_INVALID_STATE;
    default:
        return ESP_FAIL;
    }
}

static esp_err_t encode_record(const packets_payload_sync_t *payload,
                               uint64_t rx_timestamp_ms,
                               uint8_t *buffer,
                               size_t buffer_len)
{
    if (buffer_len < NODE_SYNC_STORE_RECORD_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (payload->version != PACKETS_PAYLOAD_SYNC_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    memset(buffer, 0, NODE_SYNC_STORE_RECORD_SIZE);

    size_t offset = 0;
    buffer[offset++] = NODE_SYNC_STORE_RECORD_VERSION;
    buffer[offset++] = NODE_SYNC_STORE_RESERVED_BYTE;
    write_u16_le(&buffer[offset], payload->node_id);
    offset += 2;
    write_u64_le(&buffer[offset], rx_timestamp_ms);
    offset += 8;

    size_t payload_written = 0;
    esp_err_t err = packets_payload_sync_encode(payload,
                                                &buffer[offset],
                                                buffer_len - offset,
                                                &payload_written);
    if (err != ESP_OK) {
        return err;
    }
    if (payload_written != PACKETS_PAYLOAD_SYNC_ENCODED_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}

static esp_err_t decode_record(const uint8_t *buffer,
                               size_t buffer_len,
                               node_sync_store_entry_t *entry)
{
    if (buffer_len < NODE_SYNC_STORE_RECORD_SIZE) {
        return ESP_ERR_INVALID_SIZE;
    }

    size_t offset = 0;
    const uint8_t record_version = buffer[offset++];
    if (record_version != NODE_SYNC_STORE_RECORD_VERSION) {
        return ESP_ERR_INVALID_VERSION;
    }

    offset++; /* reserved */
    const uint16_t stored_node_id = read_u16_le(&buffer[offset]);
    offset += 2;
    const uint64_t rx_timestamp_ms = read_u64_le(&buffer[offset]);
    offset += 8;

    packets_payload_sync_t payload;
    packets_payload_sync_init(&payload);
    esp_err_t err = packets_payload_sync_decode(&payload,
                                                &buffer[offset],
                                                buffer_len - offset);
    if (err != ESP_OK) {
        return err;
    }

    if (payload.node_id != stored_node_id) {
        /* Corruption: node ID must match the value stored in the record header. */
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (entry != NULL) {
        entry->payload = payload;
        entry->rx_timestamp_ms = rx_timestamp_ms;
    }

    return ESP_OK;
}

esp_err_t node_sync_store_init(void)
{
    esp_err_t err = ensure_mutex();
    if (err != ESP_OK) {
        return err;
    }

    FILE *file = fopen(s_store_path, "ab+");
    if (file == NULL) {
        err = errno_to_esp_err(errno);
        ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to open sync store '%s': %s", s_store_path, strerror(errno));
        return err;
    }

    fclose(file);
    return ESP_OK;
}

esp_err_t node_sync_store_append(const packets_payload_sync_t *payload,
                                 uint64_t rx_timestamp_ms,
                                 bool *out_replaced,
                                 node_sync_store_entry_t *out_previous)
{
    if (payload == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (out_replaced != NULL) {
        *out_replaced = false;
    }
    if (out_previous != NULL) {
        memset(out_previous, 0, sizeof(*out_previous));
    }

    esp_err_t err = ensure_mutex();
    if (err != ESP_OK) {
        return err;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t record[NODE_SYNC_STORE_RECORD_SIZE];
    err = encode_record(payload, rx_timestamp_ms, record, sizeof(record));
    if (err != ESP_OK) {
        xSemaphoreGive(s_mutex);
        return err;
    }

    FILE *file = fopen(s_store_path, "r+b");
    if (file == NULL && errno == ENOENT) {
        file = fopen(s_store_path, "w+b");
    }
    if (file == NULL) {
        err = errno_to_esp_err(errno);
        ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to open '%s' for update: %s", s_store_path, strerror(errno));
        xSemaphoreGive(s_mutex);
        return err;
    }

    err = ESP_OK;
    bool replaced = false;
    node_sync_store_entry_t previous_entry = {0};
    uint8_t existing[NODE_SYNC_STORE_RECORD_SIZE];

    while (!replaced) {
        long record_start = ftell(file);
        if (record_start < 0) {
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to query position in '%s'", s_store_path);
            break;
        }

        size_t read = fread(existing, 1, sizeof(existing), file);
        if (read == 0) {
            if (feof(file)) {
                break; /* no existing record */
            }
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Read failure on '%s': %s", s_store_path, strerror(errno));
            break;
        }

        if (read != sizeof(existing)) {
            err = ESP_ERR_INVALID_SIZE;
            ESP_LOGW(NODE_SYNC_STORE_TAG,
                     "Truncated record while scanning '%s' (got %u bytes)",
                     s_store_path,
                     (unsigned)read);
            break;
        }

        node_sync_store_entry_t entry = {0};
        esp_err_t decode_err = decode_record(existing, sizeof(existing), &entry);
        if (decode_err != ESP_OK) {
            ESP_LOGW(NODE_SYNC_STORE_TAG, "Failed to decode existing record: %s", esp_err_to_name(decode_err));
            continue;
        }

        if (entry.payload.node_id != payload->node_id) {
            continue;
        }

        previous_entry = entry;
        if (fseek(file, record_start, SEEK_SET) != 0) {
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to seek for overwrite in '%s': %s", s_store_path, strerror(errno));
            break;
        }

        size_t written = fwrite(record, 1, sizeof(record), file);
        if (written != sizeof(record)) {
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Short overwrite in '%s' (expected %u, got %u)",
                     s_store_path,
                     (unsigned)sizeof(record),
                     (unsigned)written);
            break;
        }

        replaced = true;
        break;
    }

    if (!replaced && err == ESP_OK) {
        if (fseek(file, 0, SEEK_END) != 0) {
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to seek end of '%s': %s", s_store_path, strerror(errno));
        } else {
            size_t written = fwrite(record, 1, sizeof(record), file);
            if (written != sizeof(record)) {
                err = ESP_FAIL;
                ESP_LOGE(NODE_SYNC_STORE_TAG, "Short write to '%s' (expected %u, got %u)",
                         s_store_path,
                         (unsigned)sizeof(record),
                         (unsigned)written);
            }
        }
    }

    if (err == ESP_OK && fflush(file) != 0) {
        err = ESP_FAIL;
        ESP_LOGW(NODE_SYNC_STORE_TAG, "Failed to flush '%s': %s", s_store_path, strerror(errno));
    }

    fclose(file);
    xSemaphoreGive(s_mutex);

    if (err == ESP_OK && replaced) {
        if (out_replaced != NULL) {
            *out_replaced = true;
        }
        if (out_previous != NULL) {
            *out_previous = previous_entry;
        }
    }

    return err;
}

esp_err_t node_sync_store_search(uint16_t node_id,
                                 node_sync_store_search_callback_t callback,
                                 void *ctx)
{
    esp_err_t err = ensure_mutex();
    if (err != ESP_OK) {
        return err;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    FILE *file = fopen(s_store_path, "rb");
    if (file == NULL) {
        err = errno_to_esp_err(errno);
        if (err != ESP_ERR_NOT_FOUND) {
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to open '%s' for reading: %s", s_store_path, strerror(errno));
        }
        xSemaphoreGive(s_mutex);
        return err;
    }

    uint8_t record[NODE_SYNC_STORE_RECORD_SIZE];
    bool continue_scan = true;

    while (continue_scan) {
        size_t read = fread(record, 1, sizeof(record), file);
        if (read == 0) {
            if (feof(file)) {
                break;
            }
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Read failure on '%s': %s", s_store_path, strerror(errno));
            break;
        }

        if (read != sizeof(record)) {
            err = ESP_ERR_INVALID_SIZE;
            ESP_LOGW(NODE_SYNC_STORE_TAG, "Truncated record in '%s' (got %u bytes)", s_store_path, (unsigned)read);
            break;
        }

        node_sync_store_entry_t entry = {0};
        err = decode_record(record, sizeof(record), &entry);
        if (err != ESP_OK) {
            ESP_LOGW(NODE_SYNC_STORE_TAG, "Failed to decode record: %s", esp_err_to_name(err));
            continue;
        }

        if (entry.payload.node_id != node_id) {
            continue;
        }

        if (callback != NULL) {
            continue_scan = callback(&entry, ctx);
        }
    }

    fclose(file);
    xSemaphoreGive(s_mutex);
    return err;
}

esp_err_t node_sync_store_iterate(node_sync_store_search_callback_t callback,
                                  void *ctx)
{
    esp_err_t err = ensure_mutex();
    if (err != ESP_OK) {
        return err;
    }

    if (xSemaphoreTake(s_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;
    }

    FILE *file = fopen(s_store_path, "rb");
    if (file == NULL) {
        err = errno_to_esp_err(errno);
        if (err == ESP_ERR_NOT_FOUND) {
            xSemaphoreGive(s_mutex);
            return ESP_OK;
        }
        ESP_LOGE(NODE_SYNC_STORE_TAG, "Failed to open '%s' for iteration: %s", s_store_path, strerror(errno));
        xSemaphoreGive(s_mutex);
        return err;
    }

    uint8_t record[NODE_SYNC_STORE_RECORD_SIZE];
    bool continue_scan = true;

    while (continue_scan) {
        size_t read = fread(record, 1, sizeof(record), file);
        if (read == 0) {
            if (feof(file)) {
                break;
            }
            err = ESP_FAIL;
            ESP_LOGE(NODE_SYNC_STORE_TAG, "Read failure on '%s': %s", s_store_path, strerror(errno));
            break;
        }

        if (read != sizeof(record)) {
            err = ESP_ERR_INVALID_SIZE;
            ESP_LOGW(NODE_SYNC_STORE_TAG, "Truncated record in '%s' (got %u bytes)", s_store_path, (unsigned)read);
            break;
        }

        node_sync_store_entry_t entry = {0};
        esp_err_t decode_err = decode_record(record, sizeof(record), &entry);
        if (decode_err != ESP_OK) {
            ESP_LOGW(NODE_SYNC_STORE_TAG, "Failed to decode record: %s", esp_err_to_name(decode_err));
            continue;
        }

        if (callback != NULL) {
            continue_scan = callback(&entry, ctx);
        }
    }

    fclose(file);
    xSemaphoreGive(s_mutex);
    return err;
}
