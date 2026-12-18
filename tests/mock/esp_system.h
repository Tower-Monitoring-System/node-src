#pragma once
#include <cstdint>
inline uint32_t esp_random() { return 0x8d9c78f3; }
struct MockEsp { uint64_t getEfuseMac() const { return 17; } };
inline MockEsp ESP;
