#pragma once

namespace nodeweb {
constexpr char kApSsidPrefix[] = "Tower-Node";
// Empty uses a temporary password printed at 115200 baud when the AP starts.
constexpr char kApPassword[] = "";
static_assert(sizeof(kApPassword) == 1 || (sizeof(kApPassword) >= 9 && sizeof(kApPassword) <= 64),
              "Use an 8 to 63 character Wi-Fi passphrase");
} // namespace nodeweb
