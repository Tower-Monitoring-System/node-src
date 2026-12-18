#pragma once
#include "FreeRTOS.h"
using StackType_t = uint32_t;
struct StaticTask_t {};

namespace mock {
inline TickType_t clockMs = 0;
inline unsigned releases = 0;
inline void (*samplingTask)(void*) = nullptr;
inline void* context = nullptr;
inline void (*onRelease)(unsigned) = nullptr;
struct EndSimulation {};
}

inline StaticTask_t* xTaskCreateStaticPinnedToCore(void (*entry)(void*), const char*, uint32_t,
                                                 void* context, unsigned, StackType_t*,
                                                 StaticTask_t* task, int) {
  mock::samplingTask = entry;
  mock::context = context;
  return task;
}
inline TickType_t xTaskGetTickCount() { return mock::clockMs; }
inline unsigned uxTaskGetStackHighWaterMark(void*) { return 4096; }
inline void vTaskDelayUntil(TickType_t* wake, TickType_t period) {
  *wake += period;
  mock::clockMs = *wake;
  if (mock::onRelease) mock::onRelease(++mock::releases);
}
