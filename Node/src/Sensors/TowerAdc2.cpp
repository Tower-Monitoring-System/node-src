#include "TowerAdc2.h"
#include <Arduino.h>
#include <esp_adc/adc_cali_scheme.h>

void TowerAdc2::begin(uint8_t lm35Pin, uint8_t batteryPin) {
  adc_oneshot_unit_init_cfg_t config{};
  config.unit_id = ADC_UNIT_2;
  config.ulp_mode = ADC_ULP_MODE_DISABLE;
  const auto error = adc_oneshot_new_unit(&config, &unit_);
  if (error != ESP_OK) {
    Serial.printf("[ADC2] Initialization failed (%d)\n", int(error));
    return;
  }
  if (!configure(temperature_, lm35Pin, ADC_ATTEN_DB_0))
    Serial.println("[ADC2] LM35 channel configuration failed");
  if (!configure(battery_, batteryPin, ADC_ATTEN_DB_12))
    Serial.println("[ADC2] Battery channel configuration failed");
}

bool TowerAdc2::configure(Channel& channel, uint8_t pin, adc_atten_t attenuation) {
  adc_unit_t unit;
  if (adc_oneshot_io_to_channel(pin, &unit, &channel.id) != ESP_OK || unit != ADC_UNIT_2) return false;

  adc_oneshot_chan_cfg_t config{};
  config.bitwidth = ADC_BITWIDTH_12;
  config.atten = attenuation;
  if (adc_oneshot_config_channel(unit_, channel.id, &config) != ESP_OK) return false;

  // Calibration must match each channel's attenuation. IDF prefers eFuse
  // calibration data and uses the ESP32 nominal reference only when absent.
  adc_cali_line_fitting_config_t calibration{};
  calibration.unit_id = ADC_UNIT_2;
  calibration.atten = attenuation;
  calibration.bitwidth = ADC_BITWIDTH_12;
  calibration.default_vref = 1100;
  return adc_cali_create_scheme_line_fitting(&calibration, &channel.calibration) == ESP_OK;
}

bool TowerAdc2::read(const Channel& channel, uint16_t& raw, uint16_t& milliVolts) const {
  int count, voltage;
  // A Wi-Fi/ADC2 arbitration failure can leave a zero in a caller's buffer.
  // Use the driver's result code so it cannot pass as an LM35 measurement.
  if (!channel.calibration || adc_oneshot_read(unit_, channel.id, &count) != ESP_OK ||
      count < 0 || count > 4095 ||
      adc_cali_raw_to_voltage(channel.calibration, count, &voltage) != ESP_OK ||
      voltage < 0 || voltage > UINT16_MAX) return false;
  raw = static_cast<uint16_t>(count);
  milliVolts = static_cast<uint16_t>(voltage);
  return true;
}
