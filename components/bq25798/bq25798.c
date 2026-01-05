#include "bq25798.h"

#include "sdkconfig.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/FreeRTOSConfig.h"
#include "freertos/task.h"

#include "i2c_handler.h"

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_VERBOSE
#endif

#ifndef CONFIG_FREERTOS_HZ
#define CONFIG_FREERTOS_HZ 1000
#endif

#ifndef configTICK_RATE_HZ
#define configTICK_RATE_HZ CONFIG_FREERTOS_HZ
#endif

#define BQ25798_REG_MIN_SYSTEM_VOLTAGE      0x00
#define BQ25798_REG_PART_INFORMATION        0x48
#define BQ25798_REG_CHARGE_OPTION_0         0x0F
#define BQ25798_REG_CHARGER_CONTROL_0       0x14
#define BQ25798_REG_CHARGER_CONTROL_1       0x10
#define BQ25798_REG_CHARGER_CONTROL_3       0x12
#define BQ25798_REG_CHARGER_CONTROL_4       0x13
#define BQ25798_REG_ICO_CURRENT_LIMIT       0x19
#define BQ25798_REG_CHARGER_STATUS_0        0x1B
#define BQ25798_REG_CHARGER_STATUS_2        0x1D
#define BQ25798_REG_CHARGER_FLAG_0          0x22
#define BQ25798_REG_CHARGER_FLAG_1          0x23
#define BQ25798_REG_CHARGER_FLAG_2          0x24
#define BQ25798_REG_CHARGER_FLAG_3          0x25
#define BQ25798_REG_FAULT_FLAG_0            0x26
#define BQ25798_REG_FAULT_FLAG_1            0x27
#define BQ25798_REG_ADC_CONTROL             0x2E
#define BQ25798_REG_IBUS_ADC                0x31
#define BQ25798_REG_IBAT_ADC                0x33
#define BQ25798_REG_VBUS_ADC                0x35
#define BQ25798_REG_VAC1_ADC                0x37
#define BQ25798_REG_VAC2_ADC                0x39
#define BQ25798_REG_VBAT_ADC                0x3B
#define BQ25798_REG_VSYS_ADC                0x3D
#define BQ25798_REG_TS_ADC                  0x3F
#define BQ25798_REG_TDIE_ADC                0x41
#define BQ25798_REG_DP_ADC                  0x43
#define BQ25798_REG_DM_ADC                  0x45

#define BQ25798_PN_EXPECTED                 0x03
#define BQ25798_REV_EXPECTED                0x01

#define BQ25798_WATCHDOG_FIELD_MASK         0x07u
#define BQ25798_WD_RST_BIT                  (1u << 3)
#define BQ25798_WD_STAT_BIT                 (1u << 5)
#define BQ25798_EN_CHG_BIT                  (1u << 5)
#define BQ25798_VBUS_PRESENT_BIT            (1u << 0)
#define BQ25798_AC1_PRESENT_BIT             (1u << 1)
#define BQ25798_AC2_PRESENT_BIT             (1u << 2)
#define BQ25798_SDRV_CTRL_MASK              0x03u
#define BQ25798_SDRV_CTRL_SHUTDOWN          0x01u
#define BQ25798_SFET_PRESENT_BIT            (1u << 7)
#define BQ25798_EN_IBAT_BIT                 (1u << 5)
#define BQ25798_EN_ICO_BIT                  (1u << 4)
#define BQ25798_FORCE_ICO_BIT               (1u << 3)
#define BQ25798_ADC_EN_BIT                  (1u << 7)
#define BQ25798_ICO_STAT_MASK               (0x03u << 6)
#define BQ25798_ICO_ILIM_MASK               0x01FFu
#define BQ25798_ICO_ILIM_LSB_MA             10u
#define BQ25798_DIS_ACDRV_BIT               (1u << 7)
#define BQ25798_EN_ACDRV2_BIT               (1u << 7)
#define BQ25798_EN_ACDRV1_BIT               (1u << 6)

#define BQ25798_DEFAULT_TASK_NAME           "bq25798_wdt"

#ifndef CONFIG_BQ25798_WATCHDOG_TASK_STACK
#define CONFIG_BQ25798_WATCHDOG_TASK_STACK  2048
#endif

#ifndef CONFIG_BQ25798_WATCHDOG_TASK_PRIORITY
#define CONFIG_BQ25798_WATCHDOG_TASK_PRIORITY 5
#endif

#ifndef CONFIG_BQ25798_DEFAULT_FEED_MARGIN_MS
#define CONFIG_BQ25798_DEFAULT_FEED_MARGIN_MS 10000u
#endif

#define BQ25798_DEFAULT_TASK_STACK          CONFIG_BQ25798_WATCHDOG_TASK_STACK
#define BQ25798_DEFAULT_TASK_PRIO           CONFIG_BQ25798_WATCHDOG_TASK_PRIORITY

#define BQ25798_DEFAULT_FEED_MARGIN_MS      CONFIG_BQ25798_DEFAULT_FEED_MARGIN_MS

#define BQ25798_VSYSMIN_BASE_MV             2500u
#define BQ25798_VSYSMIN_STEP_MV             250u
#define BQ25798_VSYSMIN_MASK                0x3Fu

#define BQ25798_TARGET_VSYS_MIN_MV          3700u

static const char *TAG = "bq25798";

static const bq25798_config_t s_default_cfg = {
    .i2c_address = BQ25798_I2C_ADDRESS,
    .watchdog_timeout_select = BQ25798_WATCHDOG_160_S,
    .feed_margin_ms = BQ25798_DEFAULT_FEED_MARGIN_MS,
    .watchdog_task_stack = BQ25798_DEFAULT_TASK_STACK,
    .watchdog_task_priority = BQ25798_DEFAULT_TASK_PRIO,
    .watchdog_task_name = BQ25798_DEFAULT_TASK_NAME,
};

static bq25798_config_t s_cfg;
static bool s_initialized = false;
static TaskHandle_t s_watchdog_task = NULL;

static esp_err_t bq25798_update_bits(uint8_t reg, uint8_t mask, uint8_t value);
static esp_err_t bq25798_read_byte(uint8_t reg, uint8_t *value);
static esp_err_t bq25798_configure_vac1_priority(void);

static uint32_t bq25798_round_up_vsysmin_steps(uint32_t target_mv)
{
    if (target_mv < BQ25798_VSYSMIN_BASE_MV) {
        target_mv = BQ25798_VSYSMIN_BASE_MV;
    }

    uint32_t max_mv = BQ25798_VSYSMIN_BASE_MV + (BQ25798_VSYSMIN_MASK * BQ25798_VSYSMIN_STEP_MV);
    if (target_mv > max_mv) {
        target_mv = max_mv;
    }

    uint32_t diff_mv = target_mv - BQ25798_VSYSMIN_BASE_MV;
    uint32_t steps = (diff_mv + (BQ25798_VSYSMIN_STEP_MV - 1u)) / BQ25798_VSYSMIN_STEP_MV;
    if (steps > BQ25798_VSYSMIN_MASK) {
        steps = BQ25798_VSYSMIN_MASK;
    }

    return steps;
}

static uint16_t bq25798_vsysmin_steps_to_mv(uint32_t steps)
{
    if (steps > BQ25798_VSYSMIN_MASK) {
        steps = BQ25798_VSYSMIN_MASK;
    }

    return (uint16_t)(BQ25798_VSYSMIN_BASE_MV + (steps * BQ25798_VSYSMIN_STEP_MV));
}

static esp_err_t bq25798_program_vsysmin_mv(uint16_t target_mv)
{
    uint32_t steps = bq25798_round_up_vsysmin_steps(target_mv);
    uint8_t reg_value = (uint8_t)steps;

    esp_err_t err = bq25798_update_bits(BQ25798_REG_MIN_SYSTEM_VOLTAGE, (uint8_t)BQ25798_VSYSMIN_MASK, reg_value);
    if (err == ESP_OK) {
        uint16_t programmed_mv = bq25798_vsysmin_steps_to_mv(steps);
        ESP_LOGI(TAG, "VSYSMIN set to %u mV (requested %u mV)", (unsigned)programmed_mv, (unsigned)target_mv);
    } else {
        ESP_LOGE(TAG, "Failed to program VSYSMIN: %s", esp_err_to_name(err));
    }

    return err;
}

static esp_err_t bq25798_configure_vac1_priority(void)
{
    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_3, BQ25798_DIS_ACDRV_BIT, 0u);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to clear DIS_ACDRV: %s", esp_err_to_name(err));
        return err;
    }

    err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_4,
                               (uint8_t)(BQ25798_EN_ACDRV1_BIT | BQ25798_EN_ACDRV2_BIT),
                               (uint8_t)BQ25798_EN_ACDRV1_BIT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to request VAC1 gate driver: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t control4 = 0;
    err = bq25798_read_byte(BQ25798_REG_CHARGER_CONTROL_4, &control4);
    if (err == ESP_OK) {
        if ((control4 & BQ25798_EN_ACDRV1_BIT) == 0u) {
            ESP_LOGW(TAG, "VAC1 enable bit not acknowledged (ACDRV lock or missing FET pair)");
        } else if ((control4 & BQ25798_EN_ACDRV2_BIT) != 0u) {
            ESP_LOGW(TAG, "VAC2 enable bit unexpectedly set alongside VAC1");
        } else {
            ESP_LOGI(TAG, "VAC1 gate driver enabled");
        }
    } else {
        ESP_LOGW(TAG, "VAC1 confirmation read failed: %s", esp_err_to_name(err));
    }

    return ESP_OK;
}

static uint32_t bq25798_watchdog_setting_to_ms(bq25798_watchdog_timeout_t sel)
{
    switch (sel) {
        case BQ25798_WATCHDOG_DISABLED:
            return 0;
        case BQ25798_WATCHDOG_0_5_S:
            return 500;
        case BQ25798_WATCHDOG_1_S:
            return 1000;
        case BQ25798_WATCHDOG_2_S:
            return 2000;
        case BQ25798_WATCHDOG_20_S:
            return 20000;
        case BQ25798_WATCHDOG_40_S:
            return 40000;
        case BQ25798_WATCHDOG_80_S:
            return 80000;
        case BQ25798_WATCHDOG_160_S:
        default:
            return 160000;
    }
}

static TickType_t bq25798_ms_to_ticks(uint32_t ms)
{
    if (ms == 0) {
        return 0;
    }

    uint64_t ticks = ((uint64_t)ms * CONFIG_FREERTOS_HZ + 999u) / 1000u;
    if (ticks == 0) {
        ticks = 1;
    }

    return (TickType_t)ticks;
}

static esp_err_t bq25798_read_byte(uint8_t reg, uint8_t *value)
{
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    esp_err_t err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (s_cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_start(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (s_cfg.i2c_address << 1) | I2C_MASTER_READ, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_read_byte(cmd, value, I2C_MASTER_NACK);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    return err;
}

static esp_err_t bq25798_read_bytes(uint8_t start_reg, uint8_t *buffer, size_t length)
{
    if (length == 0) {
        return ESP_OK;
    }

    ESP_RETURN_ON_FALSE(buffer != NULL, ESP_ERR_INVALID_ARG, TAG, "buffer pointer is NULL");

    esp_err_t err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (s_cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, start_reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_start(cmd);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (s_cfg.i2c_address << 1) | I2C_MASTER_READ, true);
    }
    if (err == ESP_OK) {
        if (length > 1) {
            err = i2c_master_read(cmd, buffer, length - 1, I2C_MASTER_ACK);
        }
    }
    if (err == ESP_OK) {
        err = i2c_master_read_byte(cmd, &buffer[length - 1], I2C_MASTER_NACK);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    return err;
}

static esp_err_t bq25798_write_byte(uint8_t reg, uint8_t value)
{
    esp_err_t err = i2c_handler_acquire_bus(0);
    if (err != ESP_OK) {
        return err;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (cmd == NULL) {
        i2c_handler_release_bus();
        return ESP_ERR_NO_MEM;
    }

    err = i2c_master_start(cmd);
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, (s_cfg.i2c_address << 1) | I2C_MASTER_WRITE, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, reg, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_write_byte(cmd, value, true);
    }
    if (err == ESP_OK) {
        err = i2c_master_stop(cmd);
    }

    if (err == ESP_OK) {
        err = i2c_handler_cmd_begin(cmd, 0);
    }

    i2c_cmd_link_delete(cmd);
    i2c_handler_release_bus();

    return err;
}

static esp_err_t bq25798_update_bits(uint8_t reg, uint8_t mask, uint8_t value)
{
    uint8_t current = 0;
    esp_err_t err = bq25798_read_byte(reg, &current);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t updated = (current & (uint8_t)~mask) | (value & mask);

    if (updated == current) {
        return ESP_OK;
    }

    return bq25798_write_byte(reg, updated);
}

static esp_err_t bq25798_configure_watchdog(void)
{
    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_CHARGER_CONTROL_1, &reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read Charger Control 1: %s", esp_err_to_name(err));
        return err;
    }

    reg_value &= ~(BQ25798_WATCHDOG_FIELD_MASK | BQ25798_WD_RST_BIT);
    reg_value |= (s_cfg.watchdog_timeout_select & BQ25798_WATCHDOG_FIELD_MASK);
    reg_value |= BQ25798_WD_RST_BIT; // reset watchdog and enter host mode.

    err = bq25798_write_byte(BQ25798_REG_CHARGER_CONTROL_1, reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure watchdog: %s", esp_err_to_name(err));
    }

    return err;
}

static esp_err_t bq25798_read_u16(uint8_t reg, uint16_t *value)
{
    ESP_RETURN_ON_FALSE(value != NULL, ESP_ERR_INVALID_ARG, TAG, "value pointer is NULL");

    uint8_t raw[2] = {0};
    esp_err_t err = bq25798_read_bytes(reg, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    *value = (uint16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    return ESP_OK;
}

static esp_err_t bq25798_read_status(uint8_t *status)
{
    return bq25798_read_byte(BQ25798_REG_CHARGER_STATUS_0, status);
}

esp_err_t bq25798_get_input_status(bq25798_input_status_t *status)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(status != NULL, ESP_ERR_INVALID_ARG, TAG, "status pointer is NULL");

    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_status(&reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read input status: %s", esp_err_to_name(err));
        return err;
    }

    status->vbus_present = (reg_value & BQ25798_VBUS_PRESENT_BIT) != 0;
    status->ac1_present = (reg_value & BQ25798_AC1_PRESENT_BIT) != 0;
    status->ac2_present = (reg_value & BQ25798_AC2_PRESENT_BIT) != 0;

    return ESP_OK;
}

static esp_err_t bq25798_kick_watchdog(void)
{
    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_CHARGER_CONTROL_1, &reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read watchdog register: %s", esp_err_to_name(err));
        return err;
    }

    reg_value &= ~(BQ25798_WATCHDOG_FIELD_MASK | BQ25798_WD_RST_BIT);
    reg_value |= (s_cfg.watchdog_timeout_select & BQ25798_WATCHDOG_FIELD_MASK);
    reg_value |= BQ25798_WD_RST_BIT;

    err = bq25798_write_byte(BQ25798_REG_CHARGER_CONTROL_1, reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to feed watchdog: %s", esp_err_to_name(err));
    }

    return err;
}

static void bq25798_watchdog_task(void *arg)
{
    const TickType_t delay_ticks = bq25798_ms_to_ticks(bq25798_get_watchdog_period_ms());

    for (;;) {
        if (!s_initialized) {
            break;
        }

        if (ulTaskNotifyTake(pdTRUE, delay_ticks) > 0) {
            break;
        }

        esp_err_t err = bq25798_kick_watchdog();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Watchdog feed failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "Watchdog fed successfully");
        }
    }

    s_watchdog_task = NULL;
    vTaskDelete(NULL);
}

void bq25798_get_default_config(bq25798_config_t *config)
{
    if (config == NULL) {
        return;
    }

    *config = s_default_cfg;
}

uint32_t bq25798_get_watchdog_period_ms(void)
{
    uint32_t base_ms = bq25798_watchdog_setting_to_ms(s_cfg.watchdog_timeout_select);
    if (!s_initialized) {
        base_ms = bq25798_watchdog_setting_to_ms(s_default_cfg.watchdog_timeout_select);
    }

    if (base_ms == 0) {
        return 0;
    }

    uint32_t margin = s_initialized ? s_cfg.feed_margin_ms : s_default_cfg.feed_margin_ms;

    if (margin >= base_ms) {
        return base_ms;
    }

    return base_ms - margin;
}

bq25798_watchdog_timeout_t bq25798_get_watchdog_timeout_select(void)
{
    return s_cfg.watchdog_timeout_select;
}

esp_err_t bq25798_set_min_system_voltage_mv(uint16_t voltage_mv)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    return bq25798_program_vsysmin_mv(voltage_mv);
}

esp_err_t bq25798_get_min_system_voltage_mv(uint16_t *voltage_mv)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(voltage_mv != NULL, ESP_ERR_INVALID_ARG, TAG, "voltage pointer is NULL");

    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_MIN_SYSTEM_VOLTAGE, &reg_value);
    if (err != ESP_OK) {
        return err;
    }

    *voltage_mv = bq25798_vsysmin_steps_to_mv(reg_value & (uint8_t)BQ25798_VSYSMIN_MASK);
    return ESP_OK;
}

esp_err_t bq25798_init(const bq25798_config_t *config)
{
    ESP_RETURN_ON_FALSE(!s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver already initialised");
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "Config must not be NULL");

    if (i2c_handler_get_port() == I2C_NUM_MAX) {
        ESP_LOGE(TAG, "I2C handler is not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    s_cfg = *config;
    if (s_cfg.i2c_address == 0) {
        s_cfg.i2c_address = BQ25798_I2C_ADDRESS;
    }
    if (s_cfg.watchdog_timeout_select > BQ25798_WATCHDOG_160_S) {
        s_cfg.watchdog_timeout_select = BQ25798_WATCHDOG_160_S;
    }
    if (s_cfg.watchdog_task_stack == 0) {
        s_cfg.watchdog_task_stack = BQ25798_DEFAULT_TASK_STACK;
    }
    if (s_cfg.watchdog_task_name == NULL) {
        s_cfg.watchdog_task_name = BQ25798_DEFAULT_TASK_NAME;
    }
    if (s_cfg.watchdog_task_priority < (tskIDLE_PRIORITY + 1)) {
        s_cfg.watchdog_task_priority = tskIDLE_PRIORITY + 1;
    }

    uint8_t part = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_PART_INFORMATION, &part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read part information: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t pn = (part >> 3) & 0x07u;
    uint8_t rev = part & 0x07u;

    if (pn != BQ25798_PN_EXPECTED) {
        ESP_LOGE(TAG, "Unexpected part number 0x%02X", pn);
        return ESP_ERR_NOT_FOUND;
    }

    if (rev != BQ25798_REV_EXPECTED) {
        ESP_LOGW(TAG, "Device revision mismatch: expected %u got %u", BQ25798_REV_EXPECTED, rev);
    }
    ESP_LOGI(TAG, "Detected BQ25798 device rev %u", rev);

    err = bq25798_configure_watchdog();
    if (err != ESP_OK) {
        return err;
    }

    // Inform the charger that an external ship FET is populated.
    err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_0, BQ25798_SFET_PRESENT_BIT,
                              BQ25798_SFET_PRESENT_BIT);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to assert SFET_PRESENT: %s", esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "SFET presence flag asserted");

    err = bq25798_program_vsysmin_mv(BQ25798_TARGET_VSYS_MIN_MV);
    if (err != ESP_OK) {
        return err;
    }

    err = bq25798_configure_vac1_priority();
    if (err != ESP_OK) {
        return err;
    }

    uint8_t status = 0;
    err = bq25798_read_status(&status);
    if (err == ESP_OK && (status & BQ25798_WD_STAT_BIT) != 0) {
        ESP_LOGW(TAG, "Watchdog status bit set, host mode may not be active");
    }

    s_initialized = true;

    uint32_t base_ms = bq25798_watchdog_setting_to_ms(s_cfg.watchdog_timeout_select);
    uint32_t feed_ms = bq25798_get_watchdog_period_ms();

    if (feed_ms != 0) {
        if (xTaskCreate(bq25798_watchdog_task, s_cfg.watchdog_task_name,
                        s_cfg.watchdog_task_stack, NULL,
                        s_cfg.watchdog_task_priority, &s_watchdog_task) != pdPASS) {
            s_initialized = false;
            ESP_LOGE(TAG, "Failed to create watchdog task");
            return ESP_ERR_NO_MEM;
        }

        ESP_LOGI(TAG, "Watchdog configured to %lu ms, task feeds every %lu ms",
                 (unsigned long)base_ms,
                 (unsigned long)feed_ms);
    } else {
        ESP_LOGI(TAG, "Watchdog disabled per configuration");
    }

    return ESP_OK;
}

esp_err_t bq25798_deinit(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    s_initialized = false;

    if (s_watchdog_task != NULL) {
        xTaskNotifyGive(s_watchdog_task);
        while (s_watchdog_task != NULL) {
            vTaskDelay(bq25798_ms_to_ticks(10));
        }
    }

    return ESP_OK;
}

bool bq25798_is_initialised(void)
{
    return s_initialized;
}

esp_err_t bq25798_force_watchdog_kick(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    return bq25798_kick_watchdog();
}

esp_err_t bq25798_get_charging_enabled(bool *enabled)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(enabled != NULL, ESP_ERR_INVALID_ARG, TAG, "enabled pointer is NULL");

    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_CHARGE_OPTION_0, &reg_value);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read charger enable state: %s", esp_err_to_name(err));
        return err;
    }

    *enabled = (reg_value & BQ25798_EN_CHG_BIT) != 0;
    return ESP_OK;
}

esp_err_t bq25798_set_charging_enabled(bool enable)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGE_OPTION_0, BQ25798_EN_CHG_BIT,
                                        enable ? BQ25798_EN_CHG_BIT : 0);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Charging %s", enable ? "enabled" : "disabled");
    } else {
        ESP_LOGE(TAG, "Failed to %s charging: %s",
                 enable ? "enable" : "disable", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_enter_shutdown_mode(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_3, BQ25798_SDRV_CTRL_MASK,
                                        BQ25798_SDRV_CTRL_SHUTDOWN);
    if (err == ESP_OK) {
        ESP_LOGW(TAG, "Charger entering shutdown mode");
    } else {
        ESP_LOGE(TAG, "Failed to enter shutdown mode: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_set_adc_enabled(bool enable)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_0, BQ25798_EN_IBAT_BIT,
                                        enable ? BQ25798_EN_IBAT_BIT : 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable IBAT sensing: %s", esp_err_to_name(err));
        return err;
    }

    err = bq25798_update_bits(BQ25798_REG_ADC_CONTROL, BQ25798_ADC_EN_BIT, enable ? BQ25798_ADC_EN_BIT : 0);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "BQ25798 ADC %s", enable ? "enabled" : "disabled");
    } else {
        ESP_LOGE(TAG, "Failed to update ADC enable: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_read_battery_current_ma(int16_t *current_ma)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(current_ma != NULL, ESP_ERR_INVALID_ARG, TAG, "current pointer is NULL");

    uint16_t raw = 0;
    esp_err_t err = bq25798_read_u16(BQ25798_REG_IBAT_ADC, &raw);
    if (err != ESP_OK) {
        return err;
    }

    *current_ma = (int16_t)raw;

    return ESP_OK;
}

esp_err_t bq25798_read_input_current_ma(uint16_t *current_ma)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(current_ma != NULL, ESP_ERR_INVALID_ARG, TAG, "current pointer is NULL");

    uint16_t raw = 0;
    esp_err_t err = bq25798_read_u16(BQ25798_REG_IBUS_ADC, &raw);
    if (err != ESP_OK) {
        return err;
    }

    *current_ma = raw;
    return ESP_OK;
}

esp_err_t bq25798_read_vbus_voltage_mv(uint16_t *voltage_mv)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(voltage_mv != NULL, ESP_ERR_INVALID_ARG, TAG, "voltage pointer is NULL");

    return bq25798_read_u16(BQ25798_REG_VBUS_ADC, voltage_mv);
}

esp_err_t bq25798_read_vbat_voltage_mv(uint16_t *voltage_mv)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(voltage_mv != NULL, ESP_ERR_INVALID_ARG, TAG, "voltage pointer is NULL");

    return bq25798_read_u16(BQ25798_REG_VBAT_ADC, voltage_mv);
}

esp_err_t bq25798_read_vsys_voltage_mv(uint16_t *voltage_mv)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(voltage_mv != NULL, ESP_ERR_INVALID_ARG, TAG, "voltage pointer is NULL");

    return bq25798_read_u16(BQ25798_REG_VSYS_ADC, voltage_mv);
}

esp_err_t bq25798_set_ico_enabled(bool enable)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_0, BQ25798_EN_ICO_BIT,
                                        enable ? BQ25798_EN_ICO_BIT : 0);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ICO %s", enable ? "enabled" : "disabled");
    } else {
        ESP_LOGE(TAG, "Failed to update ICO enable: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_force_ico(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_update_bits(BQ25798_REG_CHARGER_CONTROL_0, BQ25798_FORCE_ICO_BIT,
                                        BQ25798_FORCE_ICO_BIT);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ICO force trigger issued");
    } else {
        ESP_LOGE(TAG, "Failed to force ICO: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_get_ico_status(bq25798_ico_status_t *status)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(status != NULL, ESP_ERR_INVALID_ARG, TAG, "status pointer is NULL");

    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_CHARGER_STATUS_2, &reg_value);
    if (err != ESP_OK) {
        return err;
    }

    *status = (bq25798_ico_status_t)((reg_value & BQ25798_ICO_STAT_MASK) >> 6);
    return ESP_OK;
}

esp_err_t bq25798_get_ico_flag(bool *flag_set)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(flag_set != NULL, ESP_ERR_INVALID_ARG, TAG, "flag pointer is NULL");

    uint8_t reg_value = 0;
    esp_err_t err = bq25798_read_byte(BQ25798_REG_CHARGER_FLAG_1, &reg_value);
    if (err != ESP_OK) {
        return err;
    }

    *flag_set = (reg_value & BQ25798_CHARGER_FLAG1_ICO_DONE) != 0u;
    return ESP_OK;
}

esp_err_t bq25798_clear_ico_flag(void)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");

    esp_err_t err = bq25798_write_byte(BQ25798_REG_CHARGER_FLAG_1, BQ25798_CHARGER_FLAG1_ICO_DONE);
    if (err == ESP_OK) {
        ESP_LOGD(TAG, "ICO flag cleared");
    } else {
        ESP_LOGE(TAG, "Failed to clear ICO flag: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t bq25798_read_ico_current_limit_ma(uint16_t *current_limit_ma)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(current_limit_ma != NULL, ESP_ERR_INVALID_ARG, TAG, "output pointer is NULL");

    uint8_t raw[2] = {0};
    esp_err_t err = bq25798_read_bytes(BQ25798_REG_ICO_CURRENT_LIMIT, raw, sizeof(raw));
    if (err != ESP_OK) {
        return err;
    }

    uint16_t steps = (uint16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    steps &= BQ25798_ICO_ILIM_MASK;
    *current_limit_ma = (uint16_t)(steps * BQ25798_ICO_ILIM_LSB_MA);

    return ESP_OK;
}

esp_err_t bq25798_read_interrupt_flags(bq25798_interrupt_flags_t *flags)
{
    ESP_RETURN_ON_FALSE(s_initialized, ESP_ERR_INVALID_STATE, TAG, "Driver not initialised");
    ESP_RETURN_ON_FALSE(flags != NULL, ESP_ERR_INVALID_ARG, TAG, "flags pointer is NULL");

    uint8_t raw[6] = {0};
    esp_err_t err = bq25798_read_bytes(BQ25798_REG_CHARGER_FLAG_0, raw, sizeof(raw));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read interrupt flags: %s", esp_err_to_name(err));
        return err;
    }

    flags->charger_flag0 = raw[0];
    flags->charger_flag1 = raw[1];
    flags->charger_flag2 = raw[2];
    flags->charger_flag3 = raw[3];
    flags->fault_flag0 = raw[4];
    flags->fault_flag1 = raw[5];

    return ESP_OK;
}
