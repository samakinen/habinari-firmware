// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2025-2026 Sami Mäkinen

/**
 * @file device_identity.cpp
 * @brief Hex dumps of the device's KNX identity; see device_identity.hpp.
 */

#include "device_identity.hpp"

#include <cstdio>

namespace habinari::identity {

void toHex(std::span<const uint8_t> bytes, char sep, char *out, size_t outLen)
{
    size_t pos = 0;
    for (size_t i = 0; i < bytes.size() && pos + 3 < outLen; ++i) {
        if (i != 0 && sep != '\0' && pos + 1 < outLen) {
            out[pos++] = sep;
        }
        pos += static_cast<size_t>(std::snprintf(out + pos, outLen - pos, "%02X", bytes[i]));
    }
    if (outLen > 0) {
        out[(pos < outLen) ? pos : (outLen - 1)] = '\0';
    }
}

} // namespace habinari::identity
