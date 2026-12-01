// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file device_controls.h
 * @brief The programming button and the LED
 *
 * KNstaX's ProgrammingControls, the behaviour every KNstaX product shares,
 * whichever protocols this image speaks:
 *
 *   press and release        programming mode on, or off if it is on
 *   hold 10 s                the LED flashes fast: a factory reset is armed
 *   ... release within 5 s   factory reset
 *   ... or hold on past 15 s disarmed; releasing does nothing
 *   15 min in programming    programming mode off, however it came on
 *
 * Programming mode and the factory reset go through control_service.h, so
 * the adapter that owns them (KNX) applies them on its own task.
 *
 * The LED, by priority: the armed factory reset's fast flash; a slow blink
 * while the service channel identifies the device; steady in programming
 * mode; otherwise what the adapters ask for (a Modbus master's LED coil).
 */

/// Sample the button, act on it and drive the LED. Call every 10 ms or so
/// from one task; the first call must come after control_service_start().
void device_controls_service(void);

#ifdef __cplusplus
}
#endif
