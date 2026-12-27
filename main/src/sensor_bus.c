// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#include "board.h"
#include "sensor_bus.h"
#include "hdc302x.h"
#include "scd4x.h"
#include "bme68x_esp.h"
#include "bsec_integration.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <string.h>

// 30 s apart. On our board the first two read about 170 and 100 ppm too high.
#define SCD4X_SETTLING_RESULTS 2

static const char *TAG = "sensor_bus";

esp_err_t sensor_bus_init(sensor_bus_handle_t sensor_bus)
{
    if (sensor_bus == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (sensor_bus->bus_handle != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }
    sensor_bus->hdc302x_device_handle = NULL;
    sensor_bus->scd4x_device_handle = NULL;
    sensor_bus->present_mask = 0;
    if (sensor_bus->bme68x_mutex == NULL)
    {
        sensor_bus->bme68x_mutex = xSemaphoreCreateMutex();
        if (sensor_bus->bme68x_mutex == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

static inline esp_err_t sensor_bus_reg_enable(void)
{
    esp_err_t ret;
    ret = gpio_set_level(PIN_2V8_EN, 1);
    if (ret == ESP_OK)
    {
        // Hold the pad, so that a restart (every ETS download ends in one) does
        // not switch the sensors off: the SCD4x needs minutes to settle again.
        // Releasing a hold left from before the restart changes nothing here,
        // because the level behind it is already the same.
        gpio_hold_dis(PIN_2V8_EN);
        ret = gpio_hold_en(PIN_2V8_EN);
    }
    vTaskDelay(pdMS_TO_TICKS(SENSOR_BUS_STARTUP_TIME));
    return ret;
}

static inline esp_err_t sensor_bus_reg_disable(void)
{
    esp_err_t ret = gpio_set_level(PIN_2V8_EN, 0);
    gpio_hold_dis(PIN_2V8_EN);
    return ret;
}

// Moves a reading from a part the board warms by `heating_k` to the room: the
// air holds the same water at the lower temperature, so its humidity is higher.
static void remove_self_heating(float heating_k, float *temperature, float *humidity)
{
    const float room = *temperature - heating_k;
    // Ratio of the Magnus saturation pressures.
    *humidity *= expf(17.62f * *temperature / (243.12f + *temperature)
                      - 17.62f * room / (243.12f + room));
    if (*humidity > 100.0f)
    {
        *humidity = 100.0f;
    }
    *temperature = room;
}

static esp_err_t start_scd4x(sensor_bus_handle_t sensor_bus_handle)
{
    i2c_master_dev_handle_t dev =
        scd4x_device_create(sensor_bus_handle->bus_handle, SCD4X_ADDR_0, SENSOR_BUS_SPEED);
    if (dev == NULL)
    {
        return ESP_FAIL;
    }
    sensor_bus_handle->scd4x_settling = 0;
    if (scd4x_is_measuring(dev))
    {
        ESP_LOGI(TAG, "SCD4x kept measuring through the restart");
    }
    else
    {
        esp_err_t ret = scd4x_set_temperature_offset(dev, BOARD_SCD4X_SELF_HEATING_K);
        if (ret == ESP_OK)
        {
            ret = scd4x_start_low_power_periodic_measurement(dev);
        }
        if (ret != ESP_OK)
        {
            scd4x_device_delete(dev);
            return ret;
        }
        sensor_bus_handle->scd4x_settling = SCD4X_SETTLING_RESULTS;
    }
    sensor_bus_handle->scd4x_device_handle = dev;
    sensor_bus_handle->present_mask |= SENSOR_BUS_PRESENT_SCD4X;
    return ESP_OK;
}

static esp_err_t init_bme68x(sensor_bus_handle_t sensor_bus_handle)
{
    esp_err_t ret;
    ret = bme68x_device_create_i2c(&sensor_bus_handle->bme68x_dev, sensor_bus_handle->bus_handle, BME68X_I2C_ADDR_LOW, SENSOR_BUS_SPEED);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create BME68x device: %s", esp_err_to_name(ret));
        return ret;
    }
    // The first transaction with the part: a BME688 that is not fitted fails
    // here, and its device handle has to go back to the bus with it.
    int8_t rslt = bme68x_init(&sensor_bus_handle->bme68x_dev);
    if (rslt != BME68X_OK)
    {
        ESP_LOGE(TAG, "BME68x init failed: %d", rslt);
        bme68x_device_delete_i2c(&sensor_bus_handle->bme68x_dev);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BME68x device created");
    struct bme68x_conf conf;
    conf.filter = BME68X_FILTER_OFF;
    conf.odr = BME68X_ODR_NONE;
    conf.os_hum = BME68X_OS_8X;
    conf.os_pres = BME68X_OS_16X;
    conf.os_temp = BME68X_OS_8X;
    rslt = bme68x_set_conf(&conf, &sensor_bus_handle->bme68x_dev);
    if (rslt != BME68X_OK)
    {
        ESP_LOGE(TAG, "Failed to set BME68x conf: %d", rslt);
        bme68x_device_delete_i2c(&sensor_bus_handle->bme68x_dev);
        return ESP_FAIL;
    }
    bme68x_get_conf(&conf, &sensor_bus_handle->bme68x_dev);
    ESP_LOGI(TAG, "BME68x conf: os_hum: %d, os_temp: %d, os_pres: %d, filter: %d, odr: %d",
        conf.os_hum, conf.os_temp, conf.os_pres, conf.filter, conf.odr);

    sensor_bus_handle->bme68x_wait_time = bme68x_get_meas_dur(BME68X_FORCED_MODE, &conf, &sensor_bus_handle->bme68x_dev) / 1000;

    // Hand the BME688 to BSEC for air-quality fusion when compiled in
    // (CONFIG_BME688_USE_BSEC). BSEC then owns the gas-measurement cadence
    // (heater profile + timing) via its own task, and this reader pulls the
    // fused outputs. Inert no-op in stub builds — then this reader does its own
    // BME688 forced T/H/P reads instead (see sensor_bus_read).
    esp_err_t bsec_ret = bsec_integration_init(&sensor_bus_handle->bme68x_dev,
                                               sensor_bus_handle->bme68x_mutex,
                                               BOARD_BME688_SELF_HEATING_K);
    if (bsec_ret == ESP_OK)
    {
        bsec_integration_start();
    }
    else
    {
        ESP_LOGW(TAG, "BSEC init failed: %s", esp_err_to_name(bsec_ret));
    }
    return ESP_OK;
}

esp_err_t sensor_bus_enable(sensor_bus_handle_t sensor_bus_handle)
{
    esp_err_t ret;
    ESP_LOGI(TAG, "Enabling sensor bus...");
    if (sensor_bus_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (sensor_bus_handle->bus_handle != NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }
    sensor_bus_handle->present_mask = 0;
    ret = sensor_bus_reg_enable();
    if (ret != ESP_OK)
    {
        return ret;
    }
    ret = i2c_bus_init(&sensor_bus_handle->bus_handle,
            PIN_SDA,
            PIN_SCL,
            true);
    if (ret != ESP_OK)
    {
        // The one failure that is the bus's rather than a part's: with no bus
        // there is nothing to degrade to.
        ESP_LOGE(TAG, "Failed to create the sensor I2C bus: %s", esp_err_to_name(ret));
        sensor_bus_handle->bus_handle = NULL;
        sensor_bus_reg_disable();
        return ret;
    }

    // Each part from here on is optional. A missing or dead one used to fail
    // the whole enable, and main.c turned that into a reboot loop; now it is
    // left out, and the fusion layer reports what it measured as unavailable
    // while everything else keeps working.
    sensor_bus_handle->hdc302x_device_handle = hdc302x_device_create(
                                                sensor_bus_handle->bus_handle,
                                                HDC203X_ADDR_0,
                                                SENSOR_BUS_SPEED);
    if (sensor_bus_handle->hdc302x_device_handle != NULL)
    {
        sensor_bus_handle->present_mask |= SENSOR_BUS_PRESENT_HDC302X;
    }
    else
    {
        ESP_LOGE(TAG, "HDC302x unavailable: its temperature and humidity will not be read");
    }

    if (start_scd4x(sensor_bus_handle) != ESP_OK)
    {
        // The supply survives a restart, so a sensor that hung before one is
        // still hung after it. Cycle it once: the parts below come up later.
        ESP_LOGW(TAG, "SCD4x did not start; cycling the sensor supply");
        sensor_bus_reg_disable();
        vTaskDelay(pdMS_TO_TICKS(SENSOR_BUS_STARTUP_TIME));
        sensor_bus_reg_enable();
        start_scd4x(sensor_bus_handle);
    }
    if ((sensor_bus_handle->present_mask & SENSOR_BUS_PRESENT_SCD4X) == 0)
    {
        ESP_LOGE(TAG, "SCD4x unavailable: CO2 will be reported as unavailable");
    }

    if (init_bme68x(sensor_bus_handle) == ESP_OK)
    {
        sensor_bus_handle->present_mask |= SENSOR_BUS_PRESENT_BME68X;
    }
    else
    {
        ESP_LOGE(TAG, "BME68x unavailable: pressure and air quality will be reported as "
                      "unavailable");
    }

    ESP_LOGI(TAG, "Sensor bus enabled (present: HDC302x %s, SCD4x %s, BME68x %s)",
             (sensor_bus_handle->present_mask & SENSOR_BUS_PRESENT_HDC302X) ? "yes" : "no",
             (sensor_bus_handle->present_mask & SENSOR_BUS_PRESENT_SCD4X) ? "yes" : "no",
             (sensor_bus_handle->present_mask & SENSOR_BUS_PRESENT_BME68X) ? "yes" : "no");
    return ESP_OK;
}

esp_err_t sensor_bus_disable(sensor_bus_handle_t sensor_bus_handle)
{
    esp_err_t ret;
    ESP_LOGI(TAG, "Disabling sensor bus...");
    if (sensor_bus_handle->hdc302x_device_handle != NULL)
    {
        ret = hdc302x_device_delete(sensor_bus_handle->hdc302x_device_handle);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to delete HDC302x device: %s", esp_err_to_name(ret));
        }
        sensor_bus_handle->hdc302x_device_handle = NULL;
    }
    if (sensor_bus_handle->scd4x_device_handle != NULL)
    {
        ret = scd4x_device_delete(sensor_bus_handle->scd4x_device_handle);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to delete SCD4x device: %s", esp_err_to_name(ret));
        }
        sensor_bus_handle->scd4x_device_handle = NULL;
    }
    if (sensor_bus_handle->bme68x_dev.intf_ptr != NULL)
    {
        ret = bme68x_device_delete_i2c(&sensor_bus_handle->bme68x_dev);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to delete BME68x device: %s", esp_err_to_name(ret));
        }
        sensor_bus_handle->bme68x_dev.intf_ptr = NULL;
    }
    if (sensor_bus_handle->bus_handle != NULL)
    {
        ret = i2c_del_master_bus(sensor_bus_handle->bus_handle);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to delete I2C bus: %s", esp_err_to_name(ret));
        }
        sensor_bus_handle->bus_handle = NULL;
    }
    sensor_bus_handle->present_mask = 0;
    sensor_bus_reg_disable();
    ESP_LOGI(TAG, "Sensor bus disabled");
    return ESP_OK;
}

esp_err_t sensor_bus_read(sensor_bus_handle_t sensor_bus_handle, sensor_bus_results_t *results)
{
    esp_err_t ret;
    struct bme68x_data data;
    uint8_t n_data;
    int8_t rslt;

    if (sensor_bus_handle == NULL || results == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }
    // Clear the whole record, not just the mask. Several fields are written
    // only under a condition — the BSEC air-quality block needs accuracy > 0 —
    // so anything less leaves a consumer reading whatever was in the caller's
    // memory, and a consumer that reads a value without checking its mask bit
    // gets stack garbage rather than a zero it can recognise.
    memset(results, 0, sizeof(*results));

    // A part that did not come up in sensor_bus_enable() is skipped, not
    // counted as an error every cycle: its absence was reported once, and its
    // measurands go unavailable through the fusion layer's staleness window.
    const uint8_t present = sensor_bus_handle->present_mask;

    if (present & SENSOR_BUS_PRESENT_HDC302X)
    {
        ret = hdc302x_start_measurement(sensor_bus_handle->hdc302x_device_handle);
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed to start HDC302x measurement: %s", esp_err_to_name(ret));
            results->error_count++;
        }
        vTaskDelay(pdMS_TO_TICKS(25)); // wait for measurement to complete
        ret = hdc302x_read_measurement(
                sensor_bus_handle->hdc302x_device_handle,
                &results->hdc302x_temperature,
                &results->hdc302x_humidity);
        if (ret == ESP_OK)
        {
            results->updated_mask |= SENSOR_BUS_HDC302X_TEMPERATURE | SENSOR_BUS_HDC302X_HUMIDITY;
        }
        else
        {
            ESP_LOGW(TAG, "Failed to read HDC302x: %s", esp_err_to_name(ret));
            results->error_count++;
        }
    }
    if ((present & SENSOR_BUS_PRESENT_BME68X) == 0)
    {
        // No BME688: no T/H/P, no air quality, and no BSEC task to ask.
    }
    else if (bsec_integration_available())
    {
        // BSEC owns the BME688 and produces fused T/H/P + air-quality outputs on
        // its own cadence; just snapshot the latest here.
        bsec_air_quality_t aq;
        if (bsec_integration_get_latest(&aq))
        {
            results->bme68x_temperature = aq.comp_temperature;
            results->bme68x_humidity = aq.comp_humidity;
            results->bme68x_pressure = aq.pressure;
            results->updated_mask |= SENSOR_BUS_BME68X_TEMPERATURE | SENSOR_BUS_BME68X_HUMIDITY
                                     | SENSOR_BUS_BME68X_PRESSURE;
            // Only surface air quality once BSEC has started calibrating
            // (accuracy 0 = unreliable warm-up).
            if (aq.iaq_accuracy > 0)
            {
                results->bme68x_iaq = aq.iaq;
                results->bme68x_iaq_accuracy = aq.iaq_accuracy;
                results->bme68x_co2_equivalent = aq.co2_equivalent;
                results->bme68x_voc_equivalent = aq.voc_equivalent;
                results->updated_mask |= SENSOR_BUS_BME68X_IAQ | SENSOR_BUS_BME68X_CO2_EQUIVALENT
                                         | SENSOR_BUS_BME68X_VOC_EQUIVALENT;
            }
        }
    }
    else
    {
        // No BSEC: read BME688 temperature/humidity/pressure directly (forced
        // mode, gas heater unused). The mutex is uncontended here since the BSEC
        // task does not run, but keeps the access pattern uniform.
        xSemaphoreTake(sensor_bus_handle->bme68x_mutex, portMAX_DELAY);
        rslt = bme68x_set_op_mode(BME68X_FORCED_MODE, &sensor_bus_handle->bme68x_dev);
        if (rslt != BME68X_OK)
        {
            ESP_LOGW(TAG, "Failed to set BME68x op mode: %d", rslt);
            results->error_count++;
        }
        vTaskDelay(pdMS_TO_TICKS(sensor_bus_handle->bme68x_wait_time + 10)); // wait for measurement to complete
        rslt = bme68x_get_data(BME68X_FORCED_MODE, &data, &n_data, &sensor_bus_handle->bme68x_dev);
        xSemaphoreGive(sensor_bus_handle->bme68x_mutex);
        if (rslt != BME68X_OK && rslt != BME68X_W_NO_NEW_DATA)
        {
            ESP_LOGW(TAG, "Failed to get BME68x data: %d", rslt);
            results->error_count++;
        }
        if (n_data > 0 && rslt == BME68X_OK)
        {
            results->bme68x_temperature = data.temperature;
            results->bme68x_humidity = data.humidity;
            remove_self_heating(BOARD_BME688_SELF_HEATING_K, &results->bme68x_temperature,
                                &results->bme68x_humidity);
            results->bme68x_pressure = data.pressure;
            results->updated_mask |= SENSOR_BUS_BME68X_TEMPERATURE | SENSOR_BUS_BME68X_HUMIDITY
                                     | SENSOR_BUS_BME68X_PRESSURE;
        }
    }

    if ((present & SENSOR_BUS_PRESENT_SCD4X) && (results->updated_mask & SENSOR_BUS_BME68X_PRESSURE))
    {
        ret = scd4x_set_ambient_pressure(sensor_bus_handle->scd4x_device_handle,
                (uint16_t)((float)results->bme68x_pressure / 100.0f));
        if (ret != ESP_OK)
        {
            ESP_LOGW(TAG, "Failed to set SCD4x ambient pressure: %s", esp_err_to_name(ret));
            results->error_count++;
        }
    }
    // The SCD4x runs its own low-power periodic cadence (~30 s), so most cycles
    // legitimately find no new sample. That is not an error and must not be
    // counted as one — the fusion layer's staleness window is what decides when
    // the CO2 reading has actually gone quiet.
    if ((present & SENSOR_BUS_PRESENT_SCD4X)
        && scd4x_data_ready_status(sensor_bus_handle->scd4x_device_handle))
    {
        ret = scd4x_read_measurement(
                sensor_bus_handle->scd4x_device_handle,
                &results->scd4x_co2,
                &results->scd4x_temperature,
                &results->scd4x_humidity);
        if (ret == ESP_OK && sensor_bus_handle->scd4x_settling > 0)
        {
            sensor_bus_handle->scd4x_settling--;
            ESP_LOGI(TAG, "SCD4x: result dropped while the sensor settles (%u ppm)",
                     (unsigned)results->scd4x_co2);
        }
        else if (ret == ESP_OK)
        {
            results->updated_mask |= SENSOR_BUS_SCD4X_TEMPERATURE | SENSOR_BUS_SCD4X_HUMIDITY
                                     | SENSOR_BUS_SCD4X_CO2;
        }
        else
        {
            // A failed read here used to abort the whole cycle, throwing away
            // the HDC3020 and BME688 readings already collected above.
            ESP_LOGW(TAG, "Failed to read SCD4x: %s", esp_err_to_name(ret));
            results->error_count++;
        }
    }

    return results->updated_mask != 0 ? ESP_OK : ESP_ERR_INVALID_STATE;
}
