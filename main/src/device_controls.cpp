// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

// The programming button and the LED: device_controls.h.

#include "device_controls.h"

#include "board.h"
#include "control_service.h"
#include "oob_service.h"
#include "protocol_adapter.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "knx/product/programming_controls.hpp"

#include <cstdint>

namespace {

constexpr const char *TAG = "controls";

using knx::product::ProgrammingControls;
using knx::product::ProgrammingControlsEvent;

ProgrammingControls g_controls;

uint32_t nowMs()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

}  // namespace

extern "C" void device_controls_service(void)
{
    const uint32_t now = nowMs();
    const bool pressed = gpio_get_level(PIN_PROG_BTN) == 0;  // active low
    const auto event = g_controls.update(pressed, control_service_programming_mode_active(), now);
    if (event != ProgrammingControlsEvent::None) {
        ESP_LOGI(TAG, "Programming button: %s", knx::product::programmingControlsEventName(event));
    }
    switch (event) {
        case ProgrammingControlsEvent::EnterProgrammingMode:
            control_service_request_programming_mode(true);
            break;
        case ProgrammingControlsEvent::LeaveProgrammingMode:
        case ProgrammingControlsEvent::ProgrammingModeTimedOut:
            control_service_request_programming_mode(false);
            break;
        case ProgrammingControlsEvent::FactoryReset:
            control_service_request_factory_reset();
            break;
        default:
            break;
    }

    const knx::product::ProgrammingIndication indication{
        .identify = oob_service_identify_active(),
        .application = protocol_adapters_identify_active(),
    };
    gpio_set_level(PIN_LED, g_controls.ledOn(now, indication) ? 1 : 0);
}
