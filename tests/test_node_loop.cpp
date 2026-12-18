#include "../Node/src/Sensors/Tower_Sensors.h"
#include "../Node/src/Imu/SensorCalibration/CalibrationStore.h"
#include <cassert>
#include <cstdio>

namespace test {
struct DisplayReading {
  float x = NAN, y = NAN, z = NAN;
  float temperature = NAN, battery = NAN;
  bool awake = false;
  unsigned frames = 0;
} display;
}

// Run the real sketch and sensor code with the OLED and radio devices replaced at their interfaces.
#define LORA_CONNECT_EFFECT_H
enum class LoraNodeState : uint8_t { SLEEP, READY, SENDING, SUCCESS, FAILED, RETRY, DISCONNECTED };
class Lora_Connect_Effect {
 public:
  bool begin(uint8_t address) { return address == 0x3c; }
  void setTowerId(const char*) {}
  void setAngles(float x, float y, float z) {
    test::display.x = x;
    test::display.y = y;
    test::display.z = z;
  }
  void setTemperature(float c) { test::display.temperature = c; }
  void setBatteryVoltage(float v) { test::display.battery = v; }
  void setLoraState(LoraNodeState) {}
  void wake() { test::display.awake = true; }
  void sleep() { test::display.awake = false; }
  void forceRedraw() {}
  void update() { ++test::display.frames; }
};

#define NODE_LORA_MANAGER_H
enum class NodeLoRaStatus : uint8_t { SLEEP, READY, SENDING, SUCCESS, RETRY, FAILED, DISCONNECTED };
class NodeLoRaManager {
 public:
  NodeLoRaManager(HardwareSerial&, int8_t, int8_t, int8_t, int8_t, int8_t, uint16_t) {}
  bool begin(uint32_t) { return true; }
  void update(uint32_t, TowerSensors&) {}
  NodeLoRaStatus status() const { return NodeLoRaStatus::SLEEP; }
};

#define NODE_MAINTENANCE_DASHBOARD_H
namespace nodeweb {
class MaintenanceDashboard {
 public:
  MaintenanceDashboard(nodeimu::MpuSampler& sampler, uint16_t) : sampler_(sampler) {}
  bool start() { active_ = true; sampler_.setMaintenance(true); return true; }
  void stop() { active_ = false; sampler_.setMaintenance(false); }
  bool ownsAdc2() const { return active_; }
 private:
  nodeimu::MpuSampler& sampler_;
  bool active_ = false;
};
} // namespace nodeweb

#include "../Node/Node.ino"

namespace {
TowerSensors::BatteryRequestId batteryRequest = TowerSensors::INVALID_BATTERY_REQUEST_ID;
unsigned pausedAdcReads = 0;

void setAcceleration(float roll, float pitch) {
  const auto gravity = imu::tilt::gravityVector({roll, pitch, NAN});
  const float sensor[] = {gravity.x, -gravity.y, -gravity.z};
  for (unsigned i = 0; i < 3; ++i) {
    const auto count = uint16_t(int16_t(lroundf(sensor[i] * 16384)));
    mpuWire.registers[0x3b + i * 2] = count >> 8;
    mpuWire.registers[0x3c + i * 2] = count & 0xff;
  }
}

void onRelease(unsigned slot) {
  if (slot == 20 || slot == 790 || slot == 920) mock::pinLevel[OLED_BUTTON_PIN] = LOW;
  if (slot == 28 || slot == 900 || slot == 1030) mock::pinLevel[OLED_BUTTON_PIN] = HIGH;
  if (slot == 790) mock::adcMilliVolts[LM35_PIN] = 384;
  if (slot == 30) {
    batteryRequest = towerSensors.requestBatteryMeasurement(millis());
    assert(batteryRequest != TowerSensors::INVALID_BATTERY_REQUEST_ID);
    assert(digitalRead(BATTERY_MEASURE_PIN) == HIGH);
  }
  if (slot == 60) mock::adcMilliVolts[LM35_PIN] = 520;
  if (slot == 165) mock::adcMilliVolts[LM35_PIN] = 384;
  if (slot == 390) mock::adcMilliVolts[LM35_PIN] = 520;
  if (slot == 510) {
    mock::adcMilliVolts[LM35_PIN] = 1000; // LM35 fault.
    mpuWire.available = false;
  }
  if (slot == 650) {
    mpuWire.available = true;
    mock::adcMilliVolts[LM35_PIN] = 384;
  }
  if (slot == 745) mock::serialInput += "IMU MOUNT ON\n";
  if (slot == 750) mock::serialInput += "IMU ACC6 1 0 0\n";
  if (slot == 755) {
    mock::serialInput += "IMU ACC6 1.000000 0.002000 0.000000 -1.000000 -0.002000 0.000000 "
                         "0.000000 1.000000 0.000000 0.000000 -1.000000 0.000000 "
                         "0.000000 0.000000 1.000000 0.000000 0.000000 -1.000000\n";
  }

  loop();
  const auto& data = towerSensors.data();
  if (slot == 20 || slot == 21) assert(!test::display.awake);
  if (slot == 25) {
    assert(test::display.awake && test::display.frames > 0);
    assert(data.orientationValid && fabsf(test::display.x - 5) < .02f);
    assert(fabsf(test::display.y - 2) < .02f && fabsf(test::display.z - 5.384f) < .02f);
    assert(data.temperatureValid && fabsf(test::display.temperature - 33.52f) < .02f);
    assert(digitalRead(OVERHEAT_RELAY_PIN) == LOW);
  }
  if (slot == 50) {
    assert(towerSensors.didBatteryMeasurementSucceed(batteryRequest));
    assert(digitalRead(BATTERY_MEASURE_PIN) == LOW);
    assert(data.batteryValid && fabsf(test::display.battery - 12.23f) < .01f);
  }
  if (slot == 160) assert(data.temperatureValid && digitalRead(OVERHEAT_RELAY_PIN) == HIGH);
  if (slot == 380) assert(data.temperatureValid && digitalRead(OVERHEAT_RELAY_PIN) == LOW);
  if (slot == 500) assert(data.temperatureValid && digitalRead(OVERHEAT_RELAY_PIN) == HIGH);
  if (slot == 645) {
    assert(!data.temperatureValid && isnan(test::display.temperature));
    assert(!data.orientationValid && isnan(test::display.x) && isnan(test::display.y));
    assert(digitalRead(OVERHEAT_RELAY_PIN) == HIGH);
  }
  if (slot == 740) {
    assert(data.orientationValid && fabsf(test::display.x - 5) < .02f);
    assert(data.temperatureValid && fabsf(test::display.temperature - 33.52f) < .02f);
  }
  if (slot == 754) {
    imu::CalibrationData stored;
    assert(!imu::readCalibration(stored));
    char expected[24];
    const auto sensorX = sinf(2 * .017453293f);
    const float rawX = roundf(sensorX * 16384) / 16384;
    std::snprintf(expected, sizeof(expected), "A[g] r=%.6f/", rawX);
    assert(mock::serialOutput.find(expected) != std::string::npos);
  }
  if (slot == 780) {
    imu::CalibrationData stored;
    assert(!imu::readCalibration(stored));
    assert(mock::serialOutput.find(" mat=0\n") != std::string::npos);
    assert(mock::serialOutput.find("dieC=36.53") != std::string::npos);
    assert(!test::display.awake);
  }
  if (slot == 889) assert(!maintenance.ownsAdc2());
  if (slot == 891) {
    assert(maintenance.ownsAdc2() && !data.temperatureValid && !data.batteryValid);
    pausedAdcReads = mock::adcReads;
    assert(towerSensors.requestBatteryMeasurement(millis()) == TowerSensors::INVALID_BATTERY_REQUEST_ID);
  }
  if (slot == 1019) assert(maintenance.ownsAdc2() && mock::adcReads == pausedAdcReads);
  if (slot == 1050) {
    assert(!maintenance.ownsAdc2() && mock::adcReads > pausedAdcReads);
    assert(data.temperatureValid && fabsf(data.temperatureCelsius - 33.52f) < .02f);
    throw mock::EndSimulation{};
  }
}
} // namespace

int main() {
  mock::pinLevel[OLED_BUTTON_PIN] = HIGH;
  mock::adcMilliVolts[LM35_PIN] = 384;
  mock::adcMilliVolts[BATTERY_ADC_PIN] = 2506;
  mpuWire.respondingAddress = 0x68;
  mpuWire.registers[0x75] = 0x68;
  mpuWire.registers[0x3a] = 1;
  setAcceleration(5, -2);
  setup();
  assert(mock::samplingTask && mpuWire.sda == 18 && mpuWire.scl == 19);
  assert(!test::display.awake && digitalRead(OVERHEAT_RELAY_PIN) == LOW);
  mock::onRelease = onRelease;
  try {
    mock::samplingTask(mock::context);
    assert(false);
  } catch (const mock::EndSimulation&) {
    std::puts("Node loop: GPIO23 hold, ADC2 pause and restore, OLED, gyro-only operation and relay passed");
  }
}
