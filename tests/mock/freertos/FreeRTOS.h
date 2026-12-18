#pragma once
#include <cstddef>
#include <cstdint>
using TickType_t = uint32_t;
using UBaseType_t = unsigned;
using BaseType_t = int;
constexpr int pdTRUE = 1;
constexpr int portNUM_PROCESSORS = 2, configTICK_RATE_HZ = 1000;
constexpr TickType_t pdMS_TO_TICKS(unsigned ms) { return ms; }
