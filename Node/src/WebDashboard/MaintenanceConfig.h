#pragma once

namespace nodeweb {
constexpr char kApSsidPrefix[] = "Tower-Node";
// Password for the maintenance access point.
constexpr char kApPassword[] = "luatpham";
static_assert(sizeof(kApPassword) >= 9 && sizeof(kApPassword) <= 64,
              "Use an 8 to 63 character Wi-Fi passphrase");
} // namespace nodeweb
