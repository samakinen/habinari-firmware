// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

/*
 * Habinari room HVAC sensor/controller — application entry point.
 *
 * Three things start here, in this order and for this reason:
 *
 *   control_service   owns the room-control model, the settings, NVS and the
 *                     1 Hz control tick. The device *is* this; everything else
 *                     is a way of reaching it.
 *   protocol adapters whichever field-bus personalities this image was built
 *                     with — KNX TP1, Modbus RTU, MQTT over Wi-Fi. They are
 *                     alternatives, chosen in menuconfig; see
 *                     protocol_registry.c for why a KNX image cannot also
 *                     carry a radio.
 *   oob_service       the out-of-band service channel, if this image has one:
 *                     BLE GATT, for the settings that decide whether a field
 *                     bus works at all and therefore cannot be written over it.
 *                     Not a personality — see oob_service.h — and absent from
 *                     every KNX image, where ETS already does this job.
 *   sensor_service    samples the sensor package and runs the fusion layer.
 *
 * The order is the dependency order and nothing more: adapters need
 * control_state_get() to answer, the service channel needs the adapters to have
 * registered their settings, and the sensor service needs somewhere to deliver
 * to. An image with no adapter at all still boots, samples and controls — it
 * just has nobody to tell.
 *
 * The board's own user interface, the programming button and the LED, is
 * device_controls.cpp; this file only runs it. Neither knows which protocols
 * are compiled in.
 */
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "board.h"
#include "control_service.h"
#include "control_state.h"
#include "device_controls.h"
#include "oob_service.h"
#include "protocol_adapter.h"
#include "sensor_service.h"

static const char *TAG = "app";

static sensor_service_t s_sensor_service;

// Called from the sensor task once per sampling cycle. One call, one owner: the
// control service stores the record and fans it out to whichever adapters asked
// to see it. Adding a protocol does not add a line here.
static void on_sensor_data(const sensor_data_t *data)
{
    // The provenance fields are on the line because without them a change of
    // temperature source reads as an unexplained step: how many sources are live
    // and which of them are disagreeing is what says whether that step was a
    // sensor dying or the sensors merely arguing.
    ESP_LOGD(TAG,
             "Room T=%.2f C (src%u of %u%s%s) RH=%.1f %% CO2=%.0f ppm P=%.0f Pa IAQ=%.0f(acc%u) | "
             "Probe T=%.2f C RH=%.1f %% | dT=%+.2f K/min health=0x%02x suspect=0x%02x%s%s",
             data->temperature.value, data->temperature.source,
             (unsigned)data->temperature.healthy_count,
             data->temperature.fallback ? ",fallback" : "",
             data->temperature.disagreement ? ",disputed" : "", data->humidity.value,
             data->co2.value, data->pressure.value, data->iaq.value,
             (unsigned)data->air_quality_accuracy, data->probe_temperature.value,
             data->probe_humidity.value, data->trends.temperature.per_minute,
             data->health.healthy_mask, data->health.suspect_mask,
             data->events.occupancy_detected ? " occupied" : "",
             data->events.fire_alarm ? " FIRE" : "");

    control_service_update_sensor_data(data);
}

// Where the board's programming mode fans out. control_service owns the state;
// this routes it to the service channel, which advertises exactly while it is
// set (the LED reads it in device_controls.cpp). On an image with no channel
// the call is an inline no-op, so this file still does not know which one it has.
static void on_programming_mode_changed(bool active)
{
    oob_service_set_programming_mode(active);
}

// The button is sampled this often: well inside its 50 ms debounce, and fine
// enough for the LED's 5 Hz flash.
#define DEVICE_CONTROLS_PERIOD_MS 10

// Log levels for the whole image, set once before anything starts logging.
// They used to be set from inside the KNX task, which made one adapter decide
// the verbosity of every other component; they live here now, still applied
// only to images with KNX, so no other image's output changes.
static void configure_logging(void)
{
#if defined(CONFIG_HABINARI_PROTOCOL_KNX)
    esp_log_level_set("*", ESP_LOG_INFO);
    // The default image carries Modbus beside KNX. Keep its driver's
    // per-transaction chatter out of the KNX diagnostics; esp_log matches tags
    // exactly (no prefix matching), so every component tag needs its own entry.
    esp_log_level_set("mb_port.event", ESP_LOG_WARN);
    esp_log_level_set("mb_port.serial", ESP_LOG_WARN);
    esp_log_level_set("mb_port.timer", ESP_LOG_WARN);
    esp_log_level_set("mb_object.master", ESP_LOG_WARN);
    esp_log_level_set("mb_object.slave", ESP_LOG_WARN);
    esp_log_level_set("mb_transaction", ESP_LOG_WARN);
    esp_log_level_set("mb_transp.rtu_master", ESP_LOG_WARN);
    esp_log_level_set("mb_transp.rtu_slave", ESP_LOG_WARN);
#endif
}

// What Kconfig's HABINARI_REQUIRES_AUX_POWER promises: a board that will not
// come up on KNX bus power alone says so first, so a field failure reads as a
// wiring mistake rather than a dead board.
static void log_power_requirement(void)
{
#if defined(CONFIG_HABINARI_REQUIRES_AUX_POWER)
    ESP_LOGW(TAG, "This image needs the 5-30 V auxiliary supply; KNX bus power alone "
                  "is not enough for its radio");
#else
    ESP_LOGI(TAG, "This image runs on KNX bus power");
#endif
}

static void log_enabled_protocols(void)
{
    size_t count = 0;
    const protocol_adapter_t *const *adapters = protocol_adapters(&count);
    if (count == 0) {
        ESP_LOGW(TAG, "No field-bus personality in this image");
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        ESP_LOGI(TAG, "Protocol %u/%u: %s%s", (unsigned)(i + 1), (unsigned)count,
                 adapters[i]->name, adapters[i]->required ? " (required)" : "");
    }
}

void app_main(void)
{
    configure_logging();
    log_power_requirement();
    ESP_ERROR_CHECK(init_pins());

    // First: the device itself. This initialises NVS, which several adapters
    // read their configuration from, and starts the control tick.
    control_service_set_programming_mode_callback(on_programming_mode_changed);
    ESP_ERROR_CHECK(control_service_start());

    log_enabled_protocols();
    // An optional adapter that fails to start is logged and skipped inside;
    // only a personality marked required can stop the boot.
    ESP_ERROR_CHECK(protocol_adapters_start_all());

    // After the adapters, because they are the ones that registered the
    // settings this channel exists to carry — and an adapter that failed to
    // start registered them anyway, which is the case that matters most.
    // Not ESP_ERROR_CHECK: losing the service hatch is a reason to complain,
    // never a reason to stop controlling the room.
    const esp_err_t oob_err = oob_service_start();
    if (oob_err != ESP_OK) {
        ESP_LOGE(TAG, "Out-of-band service channel unavailable: %s", esp_err_to_name(oob_err));
    }

    // Not ESP_ERROR_CHECK either. A missing sensor is already absorbed inside
    // (sensor_bus_enable() leaves it out and its readings go unavailable); what
    // is left to fail here is the sensor bus itself or the task. Even then the
    // device still has its adapters, its button and its settings, and a
    // reboot loop would take all of those away to report one fault.
    esp_err_t sensor_err = sensor_service_init(&s_sensor_service, on_sensor_data);
    if (sensor_err == ESP_OK) {
        sensor_err = sensor_service_start(&s_sensor_service);
    }
    if (sensor_err != ESP_OK) {
        ESP_LOGE(TAG, "Sensor service unavailable: %s — running without measurements",
                 esp_err_to_name(sensor_err));
    }

    // Everything is started. On a KNX image this locks the heap.
    protocol_adapters_notify_startup_complete();

    for (;;) {
        device_controls_service();
        // Owns the BLE radio's bring-up and tear-down. Here rather than in the
        // programming-mode callback because taking the radio down blocks on the
        // NimBLE host task, and that callback runs on whichever task changed the
        // mode — this loop, the KNX service, or the channel's own timer.
        oob_service_loop();
        vTaskDelay(pdMS_TO_TICKS(DEVICE_CONTROLS_PERIOD_MS));
    }
}
