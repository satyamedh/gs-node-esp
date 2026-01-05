#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "packets_payload_sync.h"
#include "node_sync_store.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Ensure the node distance map artefact exists on LittleFS.
 */
esp_err_t node_distance_map_init(void);

/**
 * @brief Recalculate all pairwise node distances and overwrite the map file.
 */
esp_err_t node_distance_map_recalculate(void);

/**
 * @brief Trigger a recalculation when a node's coordinates change materially.
 *
 * @param latest_payload   Newly stored SYNC payload.
 * @param previous_entry   Optional; previous stored entry for the node. Pass NULL for newly
 *                         discovered nodes.
 */
esp_err_t node_distance_map_maybe_update(const packets_payload_sync_t *latest_payload,
                                          const node_sync_store_entry_t *previous_entry);

#ifdef __cplusplus
}
#endif
