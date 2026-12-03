// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

#pragma once

/**
 * @file device_identity.hpp
 * @brief Hex dumps of the device's KNX identity (serial number, keys) for logs.
 *
 * The ETS device certificate itself is KNstaX's
 * (knx/security/device_certificate.hpp): the root-secret dry run and the boot
 * report print the same one. Free of ESP-IDF so main/test can pin it.
 */

#include <cstddef>
#include <cstdint>
#include <span>

namespace habinari::identity {

/// Render bytes as uppercase hex into caller storage, optionally separated.
void toHex(std::span<const uint8_t> bytes, char sep, char *out, size_t outLen);

} // namespace habinari::identity
