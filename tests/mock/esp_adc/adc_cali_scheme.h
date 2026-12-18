#pragma once
#include "adc_cali.h"

struct adc_cali_line_fitting_config_t {
  adc_unit_t unit_id;
  adc_atten_t atten;
  adc_bitwidth_t bitwidth;
  uint32_t default_vref;
};
inline esp_err_t adc_cali_create_scheme_line_fitting(const adc_cali_line_fitting_config_t* config,
                                                    adc_cali_handle_t* out) {
  static MockCalibration atZero{ADC_ATTEN_DB_0}, atTwelve{ADC_ATTEN_DB_12};
  assert(config->unit_id == ADC_UNIT_2 && config->bitwidth == ADC_BITWIDTH_12);
  *out = config->atten == ADC_ATTEN_DB_0 ? &atZero : &atTwelve;
  return ESP_OK;
}
