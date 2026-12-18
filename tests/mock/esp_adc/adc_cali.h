#pragma once
#include "adc_oneshot.h"

struct MockCalibration { adc_atten_t attenuation; };
using adc_cali_handle_t = MockCalibration*;
inline esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t calibration, int raw, int* mv) {
  assert(calibration && calibration->attenuation == mock::lastAdcAttenuation);
  *mv = raw;
  return ESP_OK;
}
