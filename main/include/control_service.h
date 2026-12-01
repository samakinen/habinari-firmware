// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "control_state.h"
#include "esp_err.h"
#include "sensor_data.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file control_service.h
 * @brief The service that owns the device. Protocol adapters are its clients.
 *
 * This is the piece that used to be missing. The room-control model, the
 * settings, NVS and the 1 Hz tick all lived inside knx_service.cpp, so KNX was
 * not one way to reach the device — it *was* the device, and Modbus was a
 * passenger on a KNX stack. Turning KNX off left nothing running.
 *
 * Now the ownership is here:
 *
 *   control_service   owns Settings, Inputs, Outputs, NVS and the control task
 *   knx_service       adapter — maps group objects onto them
 *   mb_rtu_slave      adapter — maps holding/input registers onto them
 *   mqtt_service      adapter — maps JSON topics onto them
 *
 * Every adapter is optional and none of them can see another. A build with no
 * adapter at all still samples, still controls, still logs — it just has nobody
 * to tell, which is a sensible thing for a bench build to be.
 *
 * C++ code in-tree should prefer control_service.hpp, which exposes the typed
 * Settings/Inputs/Outputs structs directly instead of the flattened C view.
 */

/// Start the control task. Initialises NVS, so call it before any adapter.
/// Idempotent.
esp_err_t control_service_start(void);

/// Hand in a new fused measurement record. Stores it and fans it out to the
/// adapters; the control loops react on the next tick rather than in the
/// caller's context. Safe from any task.
void control_service_update_sensor_data(const sensor_data_t *data);

/// Ask for programming mode on or off: the programming button, its timeout,
/// the BLE service channel. Protocol-neutral: where an adapter owns
/// programming mode (KNX), that adapter applies the request on its own task;
/// otherwise it is applied here and now. A state, never a toggle: ETS turns
/// KNX programming mode off as well, and a toggle arriving after that would
/// turn it back on. Safe from any task.
void control_service_request_programming_mode(bool active);

/// Report programming mode as it now is. Only its owner calls this: the KNX
/// adapter when its stack's mode changes (the button or ETS), or the control
/// service itself on a build without one. The LED, control_state_t and the
/// service channel follow it. This is the board's one commissioning gate —
/// KNX individual addressing, BLE pairing and Modbus re-addressing all wait
/// on it.
void control_service_set_programming_mode(bool active);

/// Programming mode as last reported.
bool control_service_programming_mode_active(void);

/// Ask for a factory reset: the programming button held for 10 s and released.
/// Where an adapter owns programming mode (KNX), that adapter does it on its
/// own task: every setting outside the KNX stack is erased, then the stack's
/// own factory reset keeps what a KNX Master Reset keeps (the Data Secure
/// sequence number) and restarts the device. Without one, all persisted state
/// is erased here and the device restarts. Does not return in that case.
void control_service_request_factory_reset(void);

/// Erase every NVS namespace of the default partition except those whose name
/// starts with one of @p keep_prefixes, for the owner of the factory reset.
esp_err_t control_service_erase_settings(const char *const *keep_prefixes, size_t keep_count);

/// Notification callback for programming-mode changes (drives the board LED).
typedef void (*control_programming_mode_callback_t)(bool active);
void control_service_set_programming_mode_callback(control_programming_mode_callback_t callback);

#ifdef __cplusplus
}
#endif
