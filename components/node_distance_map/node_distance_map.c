#include "node_distance_map.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_littlefs.h"
#include "esp_log.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NODE_DISTANCE_MAP_TAG "node_distance_map"
#define NODE_DISTANCE_MAP_PATH APP_LITTLEFS_BASE_PATH "/node_distance_map.csv"
#define NODE_DISTANCE_MAP_THRESHOLD_METERS (50.0)

typedef struct {
    node_sync_store_entry_t *entries;
    size_t capacity;
    size_t count;
} node_distance_map_vector_t;

static double degrees_to_radians(double degrees)
{
    return degrees * (M_PI / 180.0);
}

static double planar_distance_km(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg)
{
    const double avg_lat_rad = degrees_to_radians((lat1_deg + lat2_deg) / 2.0);
    const double delta_lon = lon2_deg - lon1_deg;
    const double delta_lat = lat2_deg - lat1_deg;

    const double delta_x_km = delta_lon * cos(avg_lat_rad) * 111.32;
    const double delta_y_km = delta_lat * 110.57;

    return sqrt((delta_x_km * delta_x_km) + (delta_y_km * delta_y_km));
}

static double planar_distance_meters_from_payloads(const packets_payload_sync_t *a,
                                                    const packets_payload_sync_t *b)
{
    if (a == NULL || b == NULL) {
        return 0.0;
    }

    const double lat1 = (double)a->latitude_e7 / 1e7;
    const double lon1 = (double)a->longitude_e7 / 1e7;
    const double lat2 = (double)b->latitude_e7 / 1e7;
    const double lon2 = (double)b->longitude_e7 / 1e7;

    return planar_distance_km(lat1, lon1, lat2, lon2) * 1000.0;
}

static bool count_callback(const node_sync_store_entry_t *entry, void *ctx)
{
    (void)entry;
    size_t *counter = (size_t *)ctx;
    if (counter != NULL) {
        (*counter)++;
    }
    return true;
}

static bool fill_callback(const node_sync_store_entry_t *entry, void *ctx)
{
    node_distance_map_vector_t *vector = (node_distance_map_vector_t *)ctx;
    if (vector == NULL || vector->entries == NULL) {
        return false;
    }

    if (vector->count >= vector->capacity) {
        return false;
    }

    vector->entries[vector->count++] = *entry;
    return true;
}

static esp_err_t gather_entries(node_distance_map_vector_t *vector)
{
    if (vector == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t count = 0;
    esp_err_t err = node_sync_store_iterate(count_callback, &count);
    if (err != ESP_OK) {
        return err;
    }

    vector->capacity = count;

    if (vector->capacity == 0) {
        vector->entries = NULL;
        vector->count = 0;
        return ESP_OK;
    }

    vector->entries = calloc(vector->capacity, sizeof(node_sync_store_entry_t));
    if (vector->entries == NULL) {
        return ESP_ERR_NO_MEM;
    }

    vector->count = 0;
    err = node_sync_store_iterate(fill_callback, vector);
    if (err != ESP_OK) {
        free(vector->entries);
        vector->entries = NULL;
        vector->capacity = 0;
        vector->count = 0;
        return err;
    }

    return ESP_OK;
}

esp_err_t node_distance_map_init(void)
{
    FILE *file = fopen(NODE_DISTANCE_MAP_PATH, "r");
    if (file != NULL) {
        fclose(file);
        return ESP_OK;
    }

    esp_err_t err = node_distance_map_recalculate();
    if (err != ESP_OK) {
        ESP_LOGW(NODE_DISTANCE_MAP_TAG,
                 "Initial recalculation failed for '%s': %s",
                 NODE_DISTANCE_MAP_PATH,
                 esp_err_to_name(err));
    }
    return err;
}

esp_err_t node_distance_map_recalculate(void)
{
    node_distance_map_vector_t vector = {
        .entries = NULL,
        .capacity = 0,
        .count = 0,
    };

    esp_err_t err = gather_entries(&vector);
    if (err != ESP_OK) {
        return err;
    }

    FILE *file = fopen(NODE_DISTANCE_MAP_PATH, "w");
    if (file == NULL) {
        err = ESP_FAIL;
        ESP_LOGE(NODE_DISTANCE_MAP_TAG,
                 "Failed to open '%s' for writing: %s",
                 NODE_DISTANCE_MAP_PATH,
                 strerror(errno));
        free(vector.entries);
        return err;
    }

    if (fprintf(file, "node_a,node_b,distance_m\n") < 0) {
        ESP_LOGW(NODE_DISTANCE_MAP_TAG, "Failed to write header to '%s'", NODE_DISTANCE_MAP_PATH);
    }

    for (size_t i = 0; err == ESP_OK && i < vector.count; ++i) {
        const packets_payload_sync_t *a = &vector.entries[i].payload;
        for (size_t j = i + 1; j < vector.count; ++j) {
            const packets_payload_sync_t *b = &vector.entries[j].payload;
            const double distance_m = planar_distance_meters_from_payloads(a, b);

            if (fprintf(file,
                        "0x%04X,0x%04X,%.2f\n",
                        (unsigned)a->node_id,
                        (unsigned)b->node_id,
                        distance_m) < 0) {
                err = ESP_FAIL;
                ESP_LOGE(NODE_DISTANCE_MAP_TAG, "Failed to write pair (%u,%u)", (unsigned)a->node_id, (unsigned)b->node_id);
                break;
            }
        }
    }

    if (fclose(file) != 0) {
        err = ESP_FAIL;
        ESP_LOGW(NODE_DISTANCE_MAP_TAG, "Failed to close '%s'", NODE_DISTANCE_MAP_PATH);
    }

    free(vector.entries);
    return err;
}

esp_err_t node_distance_map_maybe_update(const packets_payload_sync_t *latest_payload,
                                          const node_sync_store_entry_t *previous_entry)
{
    if (latest_payload == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    bool needs_recalc = false;

    if (previous_entry == NULL) {
        needs_recalc = true;
    } else {
        const double distance_m = planar_distance_meters_from_payloads(latest_payload,
                                                                       &previous_entry->payload);
        if (distance_m > NODE_DISTANCE_MAP_THRESHOLD_METERS) {
            needs_recalc = true;
        }
    }

    if (!needs_recalc) {
        return ESP_OK;
    }

    return node_distance_map_recalculate();
}
