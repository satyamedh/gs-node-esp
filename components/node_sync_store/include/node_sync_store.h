#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "packets_payload_sync.h"

#ifdef __cplusplus
extern "C" {
#endif

/**\n * @brief Runtime representation of a stored SYNC record.\n */
typedef struct {
    packets_payload_sync_t payload;   /**< Payload exactly as received. */
    uint64_t rx_timestamp_ms;         /**< Milliseconds since boot when the frame was recorded. */
} node_sync_store_entry_t;

/**
 * @brief Iterator callback for searching stored entries.
 *
 * Return true to continue scanning, or false to stop the search early.
 */
typedef bool (*node_sync_store_search_callback_t)(const node_sync_store_entry_t *entry, void *ctx);

/**
 * @brief Prepare the persistent SYNC store. Must be called after LittleFS is mounted.
 */
esp_err_t node_sync_store_init(void);

/**
 * @brief Store a SYNC payload in the persistent log.
 *
 * If an entry for the payload's node ID already exists it is replaced in-place, otherwise a new
 * record is appended. When an existing record is replaced the previous entry can be returned to the
 * caller.
 *
 * @param payload           Decoded SYNC payload.
 * @param rx_timestamp_ms   Local timestamp in milliseconds when the frame was observed.
 * @param out_replaced      Optional; set to true when an existing record was updated.
 * @param out_previous      Optional; populated with the previous entry when @p out_replaced is true.
 */
esp_err_t node_sync_store_append(const packets_payload_sync_t *payload,
                                 uint64_t rx_timestamp_ms,
                                 bool *out_replaced,
                                 node_sync_store_entry_t *out_previous);

/**
 * @brief Scan the persistent store for all entries matching the supplied node ID.
 *
 * Each matching entry invokes @p callback in the order they were recorded. The search stops if
 * the callback returns false.
 */
esp_err_t node_sync_store_search(uint16_t node_id,
                                 node_sync_store_search_callback_t callback,
                                 void *ctx);

/**
 * @brief Iterate over every stored entry in the persistent log.
 */
esp_err_t node_sync_store_iterate(node_sync_store_search_callback_t callback,
                                  void *ctx);

#ifdef __cplusplus
}
#endif
