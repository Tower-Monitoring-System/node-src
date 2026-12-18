#pragma once
#include "FreeRTOS.h"
#include <cstring>

struct StaticQueue_t {
  size_t capacity, size, count, head;
  uint8_t* data;
};
using QueueHandle_t = StaticQueue_t*;

inline QueueHandle_t xQueueCreateStatic(size_t capacity, size_t size, uint8_t* data, StaticQueue_t* q) {
  *q = {capacity, size, 0, 0, data};
  return q;
}
inline int xQueueSend(QueueHandle_t q, const void* item, TickType_t) {
  if (q->count == q->capacity) return 0;
  const size_t tail = (q->head + q->count) % q->capacity;
  std::memcpy(q->data + tail * q->size, item, q->size);
  ++q->count;
  return pdTRUE;
}
inline int xQueuePeek(QueueHandle_t q, void* item, TickType_t) {
  if (!q->count) return 0;
  std::memcpy(item, q->data + q->head * q->size, q->size);
  return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* item, TickType_t timeout) {
  if (!xQueuePeek(q, item, timeout)) return 0;
  q->head = (q->head + 1) % q->capacity;
  --q->count;
  return pdTRUE;
}
inline void xQueueOverwrite(QueueHandle_t q, const void* item) {
  q->count = q->head = 0;
  xQueueSend(q, item, 0);
}
