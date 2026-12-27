// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

// GPIO pin number
#define PIN_PROBE_EN GPIO_NUM_0
#define PIN_2V8_EN GPIO_NUM_1

// How much warmer than the HDC3020 the board keeps its other two sensors, in
// kelvin, measured on a settled board. Both corrections are for this layout.
#define BOARD_BME688_SELF_HEATING_K 1.8f
#define BOARD_SCD4X_SELF_HEATING_K 1.7f
#define PIN_KNX_OK GPIO_NUM_3
#define PIN_SDA GPIO_NUM_6
#define PIN_SCL GPIO_NUM_7
#define PIN_PROG_BTN GPIO_NUM_9
#define PIN_USB_DP GPIO_NUM_12
#define PIN_USB_DM GPIO_NUM_13
#define PIN_RS485_TX GPIO_NUM_14
#define PIN_RS485_RX GPIO_NUM_15
#define PIN_PROBE_SCL GPIO_NUM_18
#define PIN_PROBE_SDA GPIO_NUM_19
#define PIN_LED GPIO_NUM_20
#define PIN_RS485_TEN GPIO_NUM_21

#define MODBUS_RTU_UART_NUM UART_NUM_1

// Time to wait for the probe to stabilize
#define PROBE_STABILIZE_TIME 250

esp_err_t init_pins(void);
esp_err_t i2c_bus_init(i2c_master_bus_handle_t *bus_handle, uint8_t sda_io, uint8_t scl_io, bool lp_i2c);
