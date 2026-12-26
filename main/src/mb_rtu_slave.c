// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#include "mb_rtu_slave.h"

#include <inttypes.h>
#include <string.h>

#include "board.h"
#include "control_state.h"
#include "device_config.h"
#include "protocol_adapter.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "mbcontroller.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "soc/gpio_sig_map.h"

// Modbus RTU adapter. Everything protocol-specific — scaling, addressing, line
// settings — is here; everything about what the device *is* comes from
// control_state.h, the same source the KNX side publishes from.

static const char *TAG = "modbus_rtu_slave";

#define MB_NVS_NAMESPACE "modbus"
#define MB_NVS_KEY_ADDRESS "address"
#define MB_NVS_KEY_BAUD "baud"

#define MB_DEFAULT_SLAVE_ADDRESS MB_SLAVE_ADDR_UNASSIGNED
#define MB_DEFAULT_BAUD_CODE MB_BAUD_19200

// How often the register images are refreshed from control_state and master
// writes are picked up. 200 ms is far below any BMS poll interval and keeps a
// written setpoint feeling immediate, at negligible cost.
#define MB_SERVICE_PERIOD_MS 200

// Report Slave ID carries this after the address and the run status, and the
// stack refuses an answer longer than its buffer.
#define MB_DEVICE_NAME "Habinari Room HVAC Controller"
_Static_assert(sizeof(MB_DEVICE_NAME) - 1 + 2 <= CONFIG_FMB_CONTROLLER_SLAVE_ID_MAX_SIZE,
               "the device name does not fit Report Slave ID");

// --- Line settings ---------------------------------------------------------

static void mb_load_line_settings(mb_rtu_slave_t *slave)
{
    slave->slave_address = MB_DEFAULT_SLAVE_ADDRESS;
    slave->baud_code = MB_DEFAULT_BAUD_CODE;

    nvs_handle_t handle = 0;
    if (nvs_open(MB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        ESP_LOGI(TAG, "No stored Modbus settings; this device has no address yet");
        return;
    }

    uint8_t address = 0;
    if (nvs_get_u8(handle, MB_NVS_KEY_ADDRESS, &address) == ESP_OK
        && mb_address_assignable(address)) {
        slave->slave_address = address;
    }
    uint16_t baud = 0;
    if (nvs_get_u16(handle, MB_NVS_KEY_BAUD, &baud) == ESP_OK && baud < MB_BAUD_CODE_COUNT) {
        slave->baud_code = baud;
    }
    nvs_close(handle);
    if (mb_address_assignable(slave->slave_address)) {
        ESP_LOGI(TAG, "Modbus settings: address %u at %" PRIu32 " baud", slave->slave_address,
                 mb_baud_from_code(slave->baud_code));
    } else {
        ESP_LOGW(TAG,
                 "Modbus address not assigned: this device stays silent until the programming "
                 "button selects it, or a master writes its serial to the select registers");
    }
}

static esp_err_t mb_store_line_settings(const mb_rtu_slave_t *slave)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(MB_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, MB_NVS_KEY_ADDRESS, slave->slave_address);
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, MB_NVS_KEY_BAUD, slave->baud_code);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

// --- Out-of-band configuration ---------------------------------------------
//
// The circular one. Address and baud rate are writable over Modbus, which works
// exactly until it does not: two boards out of the box are both address 1 on
// the same pair, and a master cannot address either of them to move one. The
// service channel (oob_service.h) breaks that loop; this is the Modbus side's
// half of the contract, and it does not know or care what renders it.
//
// Both take effect at the next boot rather than immediately. Re-opening a UART
// underneath a live master mid-transaction is a way to lose the frame that told
// you to do it, and the installer is standing at the device anyway.

static uint8_t mb_stored_address(void)
{
    nvs_handle_t handle = 0;
    if (nvs_open(MB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return MB_DEFAULT_SLAVE_ADDRESS;
    }
    uint8_t address = MB_DEFAULT_SLAVE_ADDRESS;
    if (nvs_get_u8(handle, MB_NVS_KEY_ADDRESS, &address) != ESP_OK) {
        address = MB_DEFAULT_SLAVE_ADDRESS;
    }
    nvs_close(handle);
    return address;
}

static uint16_t mb_stored_baud_code(void)
{
    nvs_handle_t handle = 0;
    if (nvs_open(MB_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return MB_DEFAULT_BAUD_CODE;
    }
    uint16_t code = MB_DEFAULT_BAUD_CODE;
    if (nvs_get_u16(handle, MB_NVS_KEY_BAUD, &code) != ESP_OK || code >= MB_BAUD_CODE_COUNT) {
        code = MB_DEFAULT_BAUD_CODE;
    }
    nvs_close(handle);
    return code;
}

static esp_err_t mb_cfg_get_address(const device_config_item_t *item, device_config_value_t *out)
{
    (void)item;
    out->num.u = mb_stored_address();
    return ESP_OK;
}

static esp_err_t mb_cfg_set_address(const device_config_item_t *item,
                                    const device_config_value_t *value)
{
    (void)item;
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(MB_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, MB_NVS_KEY_ADDRESS, (uint8_t)value->num.u);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static esp_err_t mb_cfg_get_baud(const device_config_item_t *item, device_config_value_t *out)
{
    (void)item;
    out->num.u = mb_stored_baud_code();
    return ESP_OK;
}

static esp_err_t mb_cfg_set_baud(const device_config_item_t *item,
                                 const device_config_value_t *value)
{
    (void)item;
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(MB_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u16(handle, MB_NVS_KEY_BAUD, (uint16_t)value->num.u);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

// Indexed by mb_baud_code_t, so the registry's enum bound and the UART's are
// the same list. Adding a rate means adding it in both places or neither.
static const char *const mb_baud_labels[] = {"9600", "19200", "38400", "57600", "115200"};
_Static_assert(sizeof(mb_baud_labels) / sizeof(mb_baud_labels[0]) == MB_BAUD_CODE_COUNT,
               "baud labels must match mb_baud_code_t");

static const device_config_item_t mb_config_items[] = {
    {
        .key = "mb.addr",
        // 0 is offered deliberately: it is how a board being pulled out of one
        // installation and into another is put back into the silent, unaddressed
        // state it left the factory in.
        .label = "Modbus slave address (0 = unassigned, silent)",
        .type = DEVICE_CONFIG_TYPE_UINT,
        .flags = DEVICE_CONFIG_FLAG_REBOOT,
        .min = 0.0f,
        .max = (float)MB_SLAVE_ADDR_MAX,
        .get = mb_cfg_get_address,
        .set = mb_cfg_set_address,
    },
    {
        .key = "mb.baud",
        .label = "Modbus baud rate",
        .unit = "bit/s",
        .type = DEVICE_CONFIG_TYPE_ENUM,
        .flags = DEVICE_CONFIG_FLAG_REBOOT,
        .enum_labels = mb_baud_labels,
        .enum_count = MB_BAUD_CODE_COUNT,
        .get = mb_cfg_get_baud,
        .set = mb_cfg_set_baud,
    },
};

/// The selection has expired or been spent. Its registers are cleared with the
/// next refresh, so that writing the same serial again is seen as a new one.
static void mb_end_serial_selection(mb_rtu_slave_t *slave)
{
    slave->serial_select_expiry_us = 0;
    slave->serial_select_ended = true;
}

/// True while a serial-number selection is armed and unexpired.
static bool mb_serial_selection_active(mb_rtu_slave_t *slave)
{
    if (slave->serial_select_expiry_us == 0) {
        return false;
    }
    if (esp_timer_get_time() >= slave->serial_select_expiry_us) {
        mb_end_serial_selection(slave);
        ESP_LOGI(TAG, "Serial selection expired");
        return false;
    }
    return true;
}

// --- An unassigned device: hears broadcasts, answers nothing ---------------
//
// esp-modbus does not start an RTU slave on address 0. An unassigned device
// therefore runs on the commissioning address, and two things here keep it
// what modbus_registers.h promises. Its transmitter is off the pins, so
// whatever the stack answers never reaches the pair. And a write that was not
// broadcast is refused, so one meant for the board whose button is pressed
// does not change the silent ones next to it.

/// The function codes that write, all below MB_WRITE_CODES_END.
static const uint8_t mb_write_codes[] = {0x05, 0x06, 0x0F, 0x10, 0x16, 0x17};
#define MB_WRITE_CODES_END 0x18

static mb_fn_handler_fp mb_stack_write_handlers[MB_WRITE_CODES_END];
static void *mb_silent_slave_handle;

static mb_exception_t mb_broadcast_write_only(void *inst, uint8_t *frame, uint16_t *length)
{
    uint8_t request_address = MB_SLAVE_ADDR_COMMISSIONING;
    const uint8_t code = frame[0];
    if (mbc_slave_get_request_uid(mb_silent_slave_handle, &request_address) != ESP_OK
        || request_address != MB_SLAVE_ADDR_UNASSIGNED || code >= MB_WRITE_CODES_END
        || mb_stack_write_handlers[code] == NULL) {
        return MB_EX_ILLEGAL_FUNCTION;
    }
    return mb_stack_write_handlers[code](inst, frame, length);
}

static esp_err_t mb_accept_broadcast_writes_only(void *handle)
{
    mb_silent_slave_handle = handle;
    for (size_t i = 0; i < sizeof(mb_write_codes); i++) {
        const uint8_t code = mb_write_codes[i];
        mb_stack_write_handlers[code] = NULL;
        // Not every code has a handler; one without is refused by the stack.
        if (mbc_get_handler(handle, code, &mb_stack_write_handlers[code]) != ESP_OK
            || mb_stack_write_handlers[code] == NULL) {
            continue;
        }
        const esp_err_t err = mbc_set_handler(handle, code, mb_broadcast_write_only);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

/// Connects the UART to the RS-485 transceiver, for a silent device the
/// receiver only: the driver stays disabled and its input idle.
static esp_err_t mb_connect_pins(bool silent)
{
    if (!silent) {
        return uart_set_pin(MODBUS_RTU_UART_NUM, PIN_RS485_TX, PIN_RS485_RX, PIN_RS485_TEN,
                            UART_PIN_NO_CHANGE);
    }
    static const struct {
        gpio_num_t pin;
        uint32_t level;
    } idle[] = {{PIN_RS485_TEN, 0}, {PIN_RS485_TX, 1}};
    for (size_t i = 0; i < sizeof(idle) / sizeof(idle[0]); i++) {
        gpio_set_level(idle[i].pin, idle[i].level);
        const esp_err_t err = gpio_set_direction(idle[i].pin, GPIO_MODE_OUTPUT);
        if (err != ESP_OK) {
            return err;
        }
        // The pin may still carry the UART's signal from an earlier start.
        esp_rom_gpio_connect_out_signal(idle[i].pin, SIG_GPIO_OUT_IDX, false, false);
    }
    return uart_set_pin(MODBUS_RTU_UART_NUM, UART_PIN_NO_CHANGE, PIN_RS485_RX, UART_PIN_NO_CHANGE,
                        UART_PIN_NO_CHANGE);
}

// --- Stack lifecycle -------------------------------------------------------

static esp_err_t mb_register_area(mb_rtu_slave_t *slave,
                                  mb_param_type_t type,
                                  uint16_t start_offset,
                                  void *address,
                                  size_t size,
                                  mb_param_access_t access)
{
    mb_register_area_descriptor_t area = {
        .type = type,
        .start_offset = start_offset,
        .address = address,
        .size = size,
        .access = access,
    };
    const esp_err_t err = mbc_slave_set_descriptor(slave->mbc_slave_handle, area);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register area type %d: %s", (int)type, esp_err_to_name(err));
    }
    return err;
}

static esp_err_t mb_stack_start(mb_rtu_slave_t *slave)
{
    const bool silent = slave->listen_address == MB_SLAVE_ADDR_UNASSIGNED;
    const uint8_t stack_address = silent ? MB_SLAVE_ADDR_COMMISSIONING : slave->listen_address;
    mb_communication_info_t comm_config = {
        .ser_opts.port = MODBUS_RTU_UART_NUM,
        .ser_opts.mode = MB_RTU,
        .ser_opts.baudrate = mb_baud_from_code(slave->baud_code),
        .ser_opts.parity = MB_PARITY_NONE,
        .ser_opts.uid = stack_address,
        .ser_opts.data_bits = UART_DATA_8_BITS,
        .ser_opts.stop_bits = UART_STOP_BITS_1,
    };

    esp_err_t err = mbc_slave_create_serial(&comm_config, &slave->mbc_slave_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create Modbus controller: %s", esp_err_to_name(err));
        return err;
    }

    // sizeof() in bytes is what the descriptor wants. The previous code passed
    // `sizeof(...) << 1` for the input area, publishing twice the struct and
    // letting a master read whatever followed it in memory.
    err = mb_register_area(slave, MB_PARAM_INPUT, 0, &slave->input_regs,
                           sizeof(slave->input_regs), MB_ACCESS_RO);
    if (err == ESP_OK) {
        err = mb_register_area(slave, MB_PARAM_HOLDING, 0, &slave->holding_regs,
                               sizeof(slave->holding_regs), MB_ACCESS_RW);
    }
    if (err == ESP_OK) {
        err = mb_register_area(slave, MB_PARAM_DISCRETE, 0, slave->discrete_bits,
                               sizeof(slave->discrete_bits), MB_ACCESS_RO);
    }
    if (err == ESP_OK) {
        err = mb_register_area(slave, MB_PARAM_COIL, 0, slave->coil_bits,
                               sizeof(slave->coil_bits), MB_ACCESS_RW);
    }
    if (err == ESP_OK && silent) {
        err = mb_accept_broadcast_writes_only(slave->mbc_slave_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to limit the slave to broadcasts: %s", esp_err_to_name(err));
        }
    }
    if (err != ESP_OK) {
        mbc_slave_delete(slave->mbc_slave_handle);
        slave->mbc_slave_handle = NULL;
        return err;
    }

    err = mb_connect_pins(silent);
    if (err == ESP_OK) {
        err = uart_set_mode(MODBUS_RTU_UART_NUM, UART_MODE_RS485_HALF_DUPLEX);
    }
    if (err == ESP_OK) {
        err = mbc_slave_start(slave->mbc_slave_handle);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start Modbus slave: %s", esp_err_to_name(err));
        mbc_slave_delete(slave->mbc_slave_handle);
        slave->mbc_slave_handle = NULL;
        return err;
    }

    const esp_err_t id_err =
        mbc_set_slave_id(slave->mbc_slave_handle, stack_address, true,
                         (uint8_t *)MB_DEVICE_NAME, strlen(MB_DEVICE_NAME));
    if (id_err != ESP_OK) {
        ESP_LOGW(TAG, "Report Slave ID unavailable: %s", esp_err_to_name(id_err));
    }

    if (silent) {
        // Not an error and not idle: the stack is running and receiving, with
        // its transmitter disconnected. This is how a shelf of unaddressed
        // boards shares one pair in silence and still hears the broadcast that
        // names one of them.
        ESP_LOGI(TAG,
                 "Modbus RTU slave listening for broadcasts only at %" PRIu32
                 " baud (no address assigned)",
                 mb_baud_from_code(slave->baud_code));
    } else {
        ESP_LOGI(TAG, "Modbus RTU slave listening as address %u at %" PRIu32 " baud%s",
                 slave->listen_address, mb_baud_from_code(slave->baud_code),
                 slave->listen_address == MB_SLAVE_ADDR_COMMISSIONING
                     ? " (commissioning address)"
                     : "");
    }
    return ESP_OK;
}

static void mb_stack_stop(mb_rtu_slave_t *slave)
{
    if (slave->mbc_slave_handle == NULL) {
        return;
    }
    mbc_slave_stop(slave->mbc_slave_handle);
    mbc_slave_delete(slave->mbc_slave_handle);
    slave->mbc_slave_handle = NULL;
}

// --- Register images -------------------------------------------------------

static void mb_fill_identity(mb_rtu_slave_t *slave)
{
    const uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000);
    slave->input_regs.device_id = MB_DEVICE_ID;
    slave->input_regs.map_version = MB_MAP_VERSION;
    slave->input_regs.firmware_version = (1 << 8) | 0;
    slave->input_regs.uptime_hours = (uint16_t)(uptime_s / 3600);
    slave->input_regs.uptime_seconds = (uint16_t)(uptime_s % 3600);

    uint16_t serial[3];
    mb_serial_encode(slave->serial, serial);
    slave->input_regs.serial_0 = serial[0];
    slave->input_regs.serial_1 = serial[1];
    slave->input_regs.serial_2 = serial[2];
}

static void mb_fill_measurements(mb_rtu_slave_t *slave, const sensor_data_t *d)
{
    mb_input_registers_t *r = &slave->input_regs;

    r->room_temperature = mb_encode_signed(d->temperature.value, d->temperature.valid,
                                           MB_SCALE_TEMPERATURE);
    r->room_humidity = mb_encode_signed(d->humidity.value, d->humidity.valid, MB_SCALE_HUMIDITY);
    // Pa to 0.1 hPa: a station pressure in Pa does not fit a 16-bit register.
    r->air_pressure = mb_encode_unsigned(d->pressure.value / 100.0f, d->pressure.valid,
                                         MB_SCALE_PRESSURE);
    r->co2 = mb_encode_unsigned(d->co2.value, d->co2.valid, 1);
    r->air_quality_index = mb_encode_unsigned(d->iaq.value, d->iaq.valid, 1);
    r->co2_equivalent = mb_encode_unsigned(d->co2_equivalent.value, d->co2_equivalent.valid, 1);
    r->voc_equivalent = mb_encode_unsigned(d->voc_equivalent.value, d->voc_equivalent.valid, 10);
    r->air_quality_accuracy = d->air_quality_accuracy;

    r->probe_temperature = mb_encode_signed(d->probe_temperature.value,
                                            d->probe_temperature.valid, MB_SCALE_TEMPERATURE);
    r->probe_humidity =
        mb_encode_signed(d->probe_humidity.value, d->probe_humidity.valid, MB_SCALE_HUMIDITY);

    r->temperature_trend = mb_encode_signed(d->trends.room_temperature.per_minute * 60.0f,
                                            d->trends.room_temperature.valid, MB_SCALE_TREND);
    r->co2_baseline = mb_encode_unsigned(d->events.co2_baseline_ppm,
                                         d->events.co2_baseline_ppm > 0.0f, 1);
    r->estimated_occupants = d->events.estimated_occupants;
    r->fire_reason_mask = d->events.fire_reason_mask;

    r->sensor_health_mask = d->health.healthy_mask;
    r->sensor_present_mask = d->health.present_mask;
    r->sensor_suspect_mask = d->health.suspect_mask;
    r->sample_count = (uint16_t)d->health.sample_count;
    r->error_count = (uint16_t)d->health.error_count;
    r->temperature_source = d->temperature.source;
    r->humidity_source = d->humidity.source;

    mb_bit_set(slave->discrete_bits, MB_DISCRETE_PROBE_PRESENT,
               (d->health.present_mask & SENSOR_SOURCE_BIT(SENSOR_SOURCE_SHT4X)) != 0);
    mb_bit_set(slave->discrete_bits, MB_DISCRETE_FIRE_ALARM, d->events.fire_alarm);
    mb_bit_set(slave->discrete_bits, MB_DISCRETE_FIRE_PRE_ALARM, d->events.fire_pre_alarm);
    mb_bit_set(slave->discrete_bits, MB_DISCRETE_OCCUPANCY_DETECTED,
               d->events.occupancy_detected);
    mb_bit_set(slave->discrete_bits, MB_DISCRETE_WINDOW_OPEN_DETECTED,
               d->events.window_open_detected);
    mb_bit_set(slave->discrete_bits, MB_DISCRETE_SENSOR_DISAGREEMENT,
               d->temperature.disagreement || d->humidity.disagreement);
}

static void mb_fill_control(mb_rtu_slave_t *slave, const control_state_t *state)
{
    mb_input_registers_t *r = &slave->input_regs;

    r->air_pressure_sea = mb_encode_unsigned(state->sea_level_pressure_pa / 100.0f,
                                             state->sensors.pressure.valid, MB_SCALE_PRESSURE);
    r->room_dew_point = mb_encode_signed(state->room_dew_point_c,
                                         state->sensors.temperature.valid
                                             && state->sensors.humidity.valid,
                                         MB_SCALE_TEMPERATURE);
    r->room_absolute_humidity = mb_encode_unsigned(state->room_absolute_humidity_gm3,
                                                   state->sensors.humidity.valid,
                                                   MB_SCALE_DENSITY);
    r->probe_absolute_humidity = mb_encode_unsigned(state->floor_absolute_humidity_gm3,
                                                    state->sensors.probe_humidity.valid,
                                                    MB_SCALE_DENSITY);
    r->dew_point_margin = mb_encode_signed(state->dew_point_margin_k, state->has_sensor_data,
                                           MB_SCALE_TEMPERATURE);

    r->active_setpoint =
        mb_encode_signed(state->active_setpoint_c, true, MB_SCALE_TEMPERATURE);
    r->heating_setpoint =
        mb_encode_signed(state->heating_setpoint_c, true, MB_SCALE_TEMPERATURE);
    r->cooling_setpoint =
        mb_encode_signed(state->cooling_setpoint_c, true, MB_SCALE_TEMPERATURE);
    r->setpoint_shift = mb_encode_signed(state->setpoint_shift_k, true, MB_SCALE_TEMPERATURE);
    r->heating_percent = state->heating_percent;
    r->cooling_percent = state->cooling_percent;
    r->ventilation_percent = state->ventilation_percent;
    r->ventilation_stage = state->ventilation_level;
    r->hvac_mode_active = state->hvac_operating_mode;
    r->controller_mode_active = state->controller_mode;
    r->controller_status = state->controller_status;
    r->air_quality_status = state->air_quality_status;
    r->room_sensor_status = state->room_sensor_status;
    r->floor_probe_status = state->floor_probe_status;
    r->air_quality_sensor_status = state->air_quality_sensor_status;

    uint8_t *bits = slave->discrete_bits;
    mb_bit_set(bits, MB_DISCRETE_SERVICE_RUNNING, true);
    mb_bit_set(bits, MB_DISCRETE_DEVICE_FAULT, state->device_fault);
    mb_bit_set(bits, MB_DISCRETE_HEATING_REQUEST, state->heating_request);
    mb_bit_set(bits, MB_DISCRETE_COOLING_REQUEST, state->cooling_request);
    mb_bit_set(bits, MB_DISCRETE_HEAT_MODE, state->heat_cool_mode_heating);
    mb_bit_set(bits, MB_DISCRETE_ENABLE_HEAT, state->enable_heat);
    mb_bit_set(bits, MB_DISCRETE_ENABLE_COOL, state->enable_cool);
    mb_bit_set(bits, MB_DISCRETE_DEW_POINT_ALARM, state->dew_point_alarm);
    mb_bit_set(bits, MB_DISCRETE_FLOOR_MOISTURE_ALARM, state->floor_moisture_alarm);
    mb_bit_set(bits, MB_DISCRETE_FLOOR_LIMIT_ACTIVE, state->floor_limit_active);
    mb_bit_set(bits, MB_DISCRETE_FLOOR_COMFORT_ACTIVE, state->floor_comfort_active);
    mb_bit_set(bits, MB_DISCRETE_FREE_COOLING, state->free_cooling_available);
    mb_bit_set(bits, MB_DISCRETE_FREE_DRYING, state->free_drying_available);
    mb_bit_set(bits, MB_DISCRETE_VENTILATION_BOOST, state->ventilation_boost_request);
    mb_bit_set(bits, MB_DISCRETE_DEHUMIDIFY_REQUEST, state->dehumidify_request);
    mb_bit_set(bits, MB_DISCRETE_PROGRAMMING_MODE, state->programming_mode);
}

// --- Applying master writes ------------------------------------------------

// control_state_write() is the validation gate; this only reports what it
// refused. The register is not retried: the refresh writes the device's actual
// value back over it, which is what the master reads to see it was not adopted.
static esp_err_t mb_write_command(control_command_t command, float value, void *ctx)
{
    (void)ctx;
    const esp_err_t err = control_state_write(command, value);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Master write refused (command %d, value %g): %s", (int)command,
                 (double)value, esp_err_to_name(err));
    }
    return err;
}

static bool mb_apply_writes(mb_rtu_slave_t *slave, bool programming_mode)
{
    mb_writable_image_t current;

    if (mbc_slave_lock(slave->mbc_slave_handle) != ESP_OK) {
        return false;
    }
    mb_sync_take_snapshot(&slave->holding_regs, slave->coil_bits, &current);
    mbc_slave_unlock(slave->mbc_slave_handle);

    (void)mb_sync_apply_commands(&current, &slave->applied, mb_write_command, NULL);

    // A serial-number write selects this device, and only this device. It is
    // checked before the commit below so that one broadcast frame carrying both
    // — select and commit — is honoured in the order the master wrote it.
    const uint16_t selection[3] = {
        current.holding.serial_select_0,
        current.holding.serial_select_1,
        current.holding.serial_select_2,
    };
    // Detected as a change rather than as a write, because a memory-mapped
    // register area has no write callback and rewriting the same value looks
    // like nothing happening. The registers are therefore cleared when a
    // selection ends (mb_end_serial_selection()).
    if (memcmp(selection, &slave->applied.holding.serial_select_0, sizeof(selection)) != 0) {
        if (mb_serial_selected(selection, slave->serial)) {
            slave->serial_select_expiry_us =
                esp_timer_get_time() + (int64_t)MB_SERIAL_SELECT_TIMEOUT_S * 1000000;
            ESP_LOGW(TAG, "Selected by serial number for %d s", MB_SERIAL_SELECT_TIMEOUT_S);
        } else if (slave->serial_select_expiry_us != 0) {
            // Somebody else's serial, or an explicit clear. Either way this
            // device is no longer the one being addressed.
            slave->serial_select_expiry_us = 0;
            ESP_LOGI(TAG, "Serial selection released");
        }
    }

    // Everything in the snapshot has now been acted on, and only now: the
    // selection check above still needed the previous record.
    mb_sync_mark_applied(&current, &slave->applied);

    const mb_commissioning_inputs_t commissioning = {
        .assigned_address = slave->slave_address,
        .programming_mode = programming_mode,
        .serial_selected = mb_serial_selection_active(slave),
    };
    const mb_commissioning_state_t allowed = mb_commissioning_resolve(commissioning);

    // Line settings only change on an explicit commit: rewriting the address of
    // the device you are mid-conversation with would drop the response to the
    // very write that requested it.
    bool reconfigure = false;
    if (current.holding.config_commit != 0) {
        if (!allowed.accept_line_settings) {
            // Reachable is not the same as selected. Without this a stray or
            // mistargeted master write could re-address a device in a running
            // building, and the first anyone would know is a BMS point going
            // dark.
            ESP_LOGW(TAG,
                     "Refused a line-settings commit: this device is not selected. Press the "
                     "programming button, or write its serial to registers 12..14 first.");
        } else {
            const bool address_ok = mb_address_assignable(current.holding.slave_address)
                                    || current.holding.slave_address == MB_SLAVE_ADDR_UNASSIGNED;
            const bool baud_ok = current.holding.baud_rate_code < MB_BAUD_CODE_COUNT;
            if (address_ok && baud_ok) {
                slave->slave_address = (uint8_t)current.holding.slave_address;
                slave->baud_code = current.holding.baud_rate_code;
                const esp_err_t err = mb_store_line_settings(slave);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to persist Modbus settings: %s", esp_err_to_name(err));
                }
                reconfigure = true;
                // The selection is spent: a commissioning script that crashes
                // after this must not leave the device writable.
                mb_end_serial_selection(slave);
                if (slave->slave_address == MB_SLAVE_ADDR_UNASSIGNED) {
                    ESP_LOGW(TAG, "Modbus address cleared; this device is silent again");
                } else {
                    ESP_LOGW(TAG, "Modbus line settings committed: address %u at %" PRIu32 " baud",
                             slave->slave_address, mb_baud_from_code(slave->baud_code));
                }
            } else {
                ESP_LOGW(TAG,
                         "Rejected invalid Modbus settings: address %u (allowed %u..%u, or %u to "
                         "unassign), baud code %u",
                         current.holding.slave_address, MB_SLAVE_ADDR_MIN, MB_SLAVE_ADDR_MAX,
                         MB_SLAVE_ADDR_UNASSIGNED, current.holding.baud_rate_code);
            }
        }
    }
    return reconfigure;
}

// --- Task ------------------------------------------------------------------

static void mb_service_task(void *param)
{
    mb_rtu_slave_t *slave = (mb_rtu_slave_t *)param;
    control_state_t state;

    while (!slave->stop_requested) {
        control_state_get(&state);

        const bool reconfigure = mb_apply_writes(slave, state.programming_mode);
        // Read again: the refresh below writes this state back into the
        // registers, and the copy taken above predates the writes just applied.
        // With it, a master reading straight after a write saw its old value
        // for one cycle.
        control_state_get(&state);

        if (mbc_slave_lock(slave->mbc_slave_handle) == ESP_OK) {
            mb_fill_identity(slave);
            mb_fill_control(slave, &state);
            mb_sync_refresh(&slave->holding_regs, slave->coil_bits, &slave->applied, &state,
                            slave->slave_address, slave->baud_code);
            if (slave->serial_select_ended) {
                mb_sync_clear_selection(&slave->holding_regs, &slave->applied);
                slave->serial_select_ended = false;
            }
            mbc_slave_unlock(slave->mbc_slave_handle);
        }

        // What this device should be answering to right now. It changes when a
        // commit lands, and also when programming mode does — an unaddressed
        // board comes up on the commissioning address while somebody is standing
        // at it and goes mute again when they leave.
        const mb_commissioning_state_t want = mb_commissioning_resolve((mb_commissioning_inputs_t){
            .assigned_address = slave->slave_address,
            .programming_mode = state.programming_mode,
            .serial_selected = mb_serial_selection_active(slave),
        });

        if (reconfigure || want.listen_address != slave->listen_address) {
            // Give the stack time to finish the response to the commit before
            // the line settings change underneath it.
            vTaskDelay(pdMS_TO_TICKS(100));
            // Under the handle lock, so the sensor task's publish cannot be
            // inside the controller while it is deleted and recreated.
            xSemaphoreTake(slave->handle_mutex, portMAX_DELAY);
            mb_stack_stop(slave);
            slave->listen_address = want.listen_address;
            const esp_err_t restarted = mb_stack_start(slave);
            xSemaphoreGive(slave->handle_mutex);
            if (restarted != ESP_OK) {
                ESP_LOGE(TAG, "Failed to restart with the new settings; slave is offline");
                break;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(MB_SERVICE_PERIOD_MS));
    }

    ESP_LOGI(TAG, "Modbus service task exiting");
    slave->task_handle = NULL;
    vTaskDelete(NULL);
}

// --- Public API ------------------------------------------------------------

esp_err_t mb_rtu_slave_start(mb_rtu_slave_t *slave)
{
    if (slave == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (slave->mbc_slave_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    // Nothing stops the slave, so a handle lock already here can only come from
    // an earlier start that failed part-way; keep it rather than create a second.
    SemaphoreHandle_t handle_mutex = slave->handle_mutex;
    memset(slave, 0, sizeof(*slave));
    slave->handle_mutex = handle_mutex != NULL ? handle_mutex : xSemaphoreCreateMutex();
    if (slave->handle_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
    mb_load_line_settings(slave);

    // The identity a master selects this device by, and the same six bytes the
    // KNX device object and the BLE advertisement use. Without it the device can
    // still be commissioned from the button, just not remotely.
    if (esp_read_mac(slave->serial, ESP_MAC_BASE) != ESP_OK) {
        ESP_LOGW(TAG, "esp_read_mac failed; serial-number selection will not work");
    }

    // Start where the commissioning state says, not where the stored address
    // says. A fresh device comes up mute; the task moves it when programming
    // mode changes.
    control_state_t initial;
    control_state_get(&initial);
    slave->listen_address =
        mb_commissioning_resolve((mb_commissioning_inputs_t){
                                     .assigned_address = slave->slave_address,
                                     .programming_mode = initial.programming_mode,
                                     .serial_selected = false,
                                 })
            .listen_address;

    // Until the first sampling cycle every measurement is genuinely unknown,
    // and the map has a way to say that. Zero would have claimed 0.0 °C.
    memset(&slave->input_regs, 0xFF, sizeof(slave->input_regs));

    xSemaphoreTake(slave->handle_mutex, portMAX_DELAY);
    esp_err_t err = mb_stack_start(slave);
    xSemaphoreGive(slave->handle_mutex);
    if (err != ESP_OK) {
        return err;
    }

    slave->stop_requested = false;
    if (xTaskCreate(mb_service_task, "ModbusService", 3072, slave, tskIDLE_PRIORITY + 1,
                    &slave->task_handle)
        != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Modbus service task");
        xSemaphoreTake(slave->handle_mutex, portMAX_DELAY);
        mb_stack_stop(slave);
        xSemaphoreGive(slave->handle_mutex);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t mb_rtu_slave_publish(mb_rtu_slave_t *slave, const sensor_data_t *data)
{
    if (slave == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    // Not waited for: the only holder besides start/stop is the service task
    // re-addressing the slave, and a sensor cycle skipped during that loses
    // nothing — the next one is a few seconds away. The sensor task must not
    // stall on a field bus.
    if (slave->handle_mutex == NULL || xSemaphoreTake(slave->handle_mutex, 0) != pdTRUE) {
        return ESP_ERR_INVALID_STATE;  // Modbus is optional; sampling continues
    }
    // Checked under the lock: before it, the handle could be deleted between
    // this test and its use.
    if (slave->mbc_slave_handle == NULL) {
        xSemaphoreGive(slave->handle_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = mbc_slave_lock(slave->mbc_slave_handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to lock Modbus controller: %s", esp_err_to_name(err));
    } else {
        mb_fill_measurements(slave, data);
        err = mbc_slave_unlock(slave->mbc_slave_handle);
    }
    xSemaphoreGive(slave->handle_mutex);
    return err;
}

bool mb_rtu_slave_led_requested(const mb_rtu_slave_t *slave)
{
    if (slave == NULL) {
        return false;
    }
    return mb_bit_get(slave->coil_bits, MB_COIL_IDENTIFY_LED);
}

// ---------------------------------------------------------------------------
// Protocol adapter descriptor.
//
// The instance-based API above is kept — it is the testable shape, and it is
// what docs/modbus-register-map.md describes — and this is the thin binding
// that lets the registry start it alongside whatever else is compiled in.
// ---------------------------------------------------------------------------

static mb_rtu_slave_t s_slave;

static esp_err_t mb_adapter_start(void)
{
    // Registered even if the stack below fails to come up. A board whose RS-485
    // driver did not start is exactly the board somebody needs to reconfigure.
    const esp_err_t cfg =
        device_config_register(mb_config_items, sizeof(mb_config_items) / sizeof(*mb_config_items));
    if (cfg != ESP_OK) {
        ESP_LOGW(TAG, "Modbus line settings not exposed out of band: %s", esp_err_to_name(cfg));
    }
    return mb_rtu_slave_start(&s_slave);
}

static void mb_adapter_on_sensor_data(const sensor_data_t *data)
{
    // Measurements go straight into the input-register image so a master
    // polling faster than the control tick still sees fresh readings. The rest
    // of the map is refreshed by the slave's own task from control_state.
    (void)mb_rtu_slave_publish(&s_slave, data);
}

static bool mb_adapter_identify_active(void)
{
    return mb_rtu_slave_led_requested(&s_slave);
}

const protocol_adapter_t modbus_protocol_adapter = {
    .name = "modbus-rtu",
    .start = mb_adapter_start,
    // No tick hook: the slave's own task refreshes the register image on its
    // own cadence, and a master reads whenever it likes. There is nothing to
    // push.
    .on_control_tick = NULL,
    .on_sensor_data = mb_adapter_on_sensor_data,
    .identify_active = mb_adapter_identify_active,
    // Optional: a board with nothing wired to the RS-485 terminal is a
    // correctly installed board, not a broken one.
    .required = false,
};
