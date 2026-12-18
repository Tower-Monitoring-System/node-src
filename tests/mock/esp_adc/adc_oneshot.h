#pragma once
#include "Arduino.h"
#include "esp_err.h"
#include <cassert>

enum adc_unit_t { ADC_UNIT_1, ADC_UNIT_2 };
enum adc_atten_t { ADC_ATTEN_DB_0, ADC_ATTEN_DB_12 = 3 };
enum adc_bitwidth_t { ADC_BITWIDTH_12 = 12 };
enum adc_channel_t { GPIO4_CHANNEL, GPIO27_CHANNEL };
enum { ADC_ULP_MODE_DISABLE };
struct adc_oneshot_unit_init_cfg_t { adc_unit_t unit_id; int clk_src; int ulp_mode; };
struct adc_oneshot_chan_cfg_t { adc_bitwidth_t bitwidth; adc_atten_t atten; };

namespace mock {
struct AdcUnit { bool created = false; bool configured[2]{}; };
inline AdcUnit adcUnit;
inline unsigned adcTimeouts = 0, batteryTimeoutsRemaining = 0;
inline adc_atten_t lastAdcAttenuation;
}
using adc_oneshot_unit_handle_t = mock::AdcUnit*;

inline esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t* config, adc_oneshot_unit_handle_t* out) {
  assert(config->unit_id == ADC_UNIT_2 && !mock::adcUnit.created);
  mock::adcUnit.created = true;
  *out = &mock::adcUnit;
  return ESP_OK;
}
inline esp_err_t adc_oneshot_io_to_channel(int pin, adc_unit_t* unit, adc_channel_t* channel) {
  *unit = ADC_UNIT_2;
  if (pin == 4) *channel = GPIO4_CHANNEL;
  else if (pin == 27) *channel = GPIO27_CHANNEL;
  else return ESP_FAIL;
  return ESP_OK;
}
inline esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t unit, adc_channel_t channel,
                                         const adc_oneshot_chan_cfg_t* config) {
  assert(config->bitwidth == ADC_BITWIDTH_12);
  assert(config->atten == (channel == GPIO4_CHANNEL ? ADC_ATTEN_DB_0 : ADC_ATTEN_DB_12));
  unit->configured[channel] = true;
  return ESP_OK;
}
inline esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t unit, adc_channel_t channel, int* raw) {
  assert(unit->configured[channel]);
  ++mock::adcReads;
  if (mock::wifiActive || static_cast<int32_t>(millis() - mock::adcBlockedUntil) < 0) {
    ++mock::adcTimeouts;
    *raw = 0;
    return ESP_ERR_TIMEOUT;
  }
  if (channel == GPIO27_CHANNEL && mock::batteryTimeoutsRemaining) {
    --mock::batteryTimeoutsRemaining;
    *raw = 0;
    return ESP_ERR_TIMEOUT;
  }
  // For host tests the raw counts model the desired millivolt inputs.
  mock::lastAdcAttenuation = channel == GPIO4_CHANNEL ? ADC_ATTEN_DB_0 : ADC_ATTEN_DB_12;
  *raw = static_cast<int>(mock::adcMilliVolts[channel == GPIO4_CHANNEL ? 4 : 27]);
  return ESP_OK;
}
