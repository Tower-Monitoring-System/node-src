#pragma once
#include <cstdint>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_oneshot.h>

class TowerAdc2 {
 public:
  void begin(uint8_t lm35Pin, uint8_t batteryPin);
  bool readTemperature(uint16_t& raw, uint16_t& milliVolts) const {
    return read(temperature_, raw, milliVolts);
  }
  bool readBattery(uint16_t& raw, uint16_t& milliVolts) const {
    return read(battery_, raw, milliVolts);
  }

 private:
  struct Channel {
    adc_channel_t id{};
    adc_cali_handle_t calibration = nullptr;
  };

  adc_oneshot_unit_handle_t unit_ = nullptr;
  Channel temperature_, battery_;

  bool configure(Channel& channel, uint8_t pin, adc_atten_t attenuation);
  bool read(const Channel& channel, uint16_t& raw, uint16_t& milliVolts) const;
};
