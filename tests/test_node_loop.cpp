#include "../Node/src/Sensors/Tower_Sensors.h"
#include "../Node/src/Imu/SensorCalibration/CalibrationStore.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <WiFi.h>
#include <esp_adc/adc_oneshot.h>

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

#define LoRa_E32_h
enum MODE_TYPE { MODE_0_NORMAL, MODE_3_SLEEP = 3, MODE_INIT = 255 };
enum { UART_BPS_RATE_9600, SERIAL_8N1, E32_SUCCESS };
class LoRa_E32 {
 public:
  LoRa_E32(int, int, HardwareSerial*, int, int m0, int m1, int, int) : m0_(m0), m1_(m1) {}
  bool begin() { return true; }
  int setModePinsNoWait(MODE_TYPE mode) {
    digitalWrite(m0_, mode == MODE_3_SLEEP ? HIGH : LOW);
    digitalWrite(m1_, mode == MODE_3_SLEEP ? HIGH : LOW);
    return E32_SUCCESS;
  }
 private:
  int m0_, m1_;
};

#include "../Node/Node.ino"
#include "../Node/src/LoRa/NodeLoRaManager.cpp"

namespace {
TowerSensors::BatteryRequestId batteryRequest = TowerSensors::INVALID_BATTERY_REQUEST_ID;
unsigned pausedAdcReads = 0;
uint32_t previousMessageId = 0;

void setAcceleration(float roll, float pitch) {
  const auto gravity = imu::tilt::gravityVector({roll, pitch, NAN});
  const float sensor[] = {gravity.x, -gravity.y, -gravity.z};
  for (unsigned i = 0; i < 3; ++i) {
    const auto count = uint16_t(int16_t(lroundf(sensor[i] * 16384)));
    mpuWire.registers[0x3b + i * 2] = count >> 8;
    mpuWire.registers[0x3c + i * 2] = count & 0xff;
  }
}

void acceptPacket(size_t count, bool expectOrientation = true) {
  using namespace TowerLoRaProtocol;
  DataPacket packet{};
  assert(mock::radioOutput.size() == count * sizeof(packet));
  std::memcpy(&packet, mock::radioOutput.data() + (count - 1) * sizeof(packet), sizeof(packet));
  assert(validate(packet) && packet.nodeId == LORA_NODE_ID);
  assert(packet.messageId != previousMessageId);
  previousMessageId = packet.messageId;
  constexpr uint8_t angleFlags = FLAG_X_VALID | FLAG_Y_VALID | FLAG_Z_VALID | FLAG_FAST_ORIENTATION;
  constexpr uint8_t sensorFlags = FLAG_TEMPERATURE_VALID | FLAG_BATTERY_VALID;
  assert((packet.validFlags & sensorFlags) == sensorFlags);
  assert((packet.validFlags & angleFlags) == (expectOrientation ? angleFlags : 0));
  assert(packet.batteryMillivolts == 12230 && packet.temperatureCentidegreesC == 3352);
  assert(digitalRead(BATTERY_MEASURE_PIN) == LOW && towerSensors.data().batteryValid);
  AckPacket ack{};
  ack.nodeId = packet.nodeId;
  ack.messageId = packet.messageId;
  ack.status = ACK_ACCEPTED;
  finalize(ack);
  mock::radioInput.append(reinterpret_cast<const char*>(&ack), sizeof(ack));
}

void onRelease(unsigned slot) {
  if (slot == 20 || slot == 790 || slot == 920 || slot == 1300 || slot == 4200 || slot == 4600)
    mock::pinLevel[OLED_BUTTON_PIN] = LOW;
  if (slot == 28 || slot == 900 || slot == 1030 || slot == 1410 || slot == 4310 || slot == 4710)
    mock::pinLevel[OLED_BUTTON_PIN] = HIGH;
  if (slot == 4600) mock::softApStartFails = true;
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
  if (slot == 1019) {
    assert(maintenance.ownsAdc2() && mock::adcReads == pausedAdcReads);
    mock::wifiStopFailures = 1;
  }
  if (slot == 1029) {
    assert(!mock::httpRunning && maintenance.ownsAdc2());
    assert(mock::adcReads == pausedAdcReads && mock::radioOutput.empty());
  }
  if (slot == 1050) {
    assert(!maintenance.ownsAdc2() && !data.temperatureValid);
    assert(mock::radioOutput.empty() && mock::adcTimeouts > 0);
  }
  if (slot == 1070) {
    assert(!maintenance.ownsAdc2() && mock::adcReads > pausedAdcReads);
    assert(data.temperatureValid && fabsf(data.temperatureCelsius - 33.52f) < .02f);
  }
  if (slot == 1110) acceptPacket(1);
  if (slot == 1111) assert(nodeLoRa.status() == NodeLoRaStatus::SUCCESS);
  if (slot == 1415) {
    assert(maintenance.ownsAdc2() && mock::httpRunning);
    pausedAdcReads = mock::adcReads;
  }
  if (slot == 4199) {
    // The next regular telemetry deadline passed inside this AP session.
    assert(maintenance.ownsAdc2() && mock::adcReads == pausedAdcReads);
    assert(mock::radioOutput.size() == sizeof(TowerLoRaProtocol::DataPacket));
    assert(digitalRead(LORA_M0_PIN) == HIGH && digitalRead(LORA_M1_PIN) == HIGH);
  }
  if (slot == 4300) mock::batteryTimeoutsRemaining = TowerSensorConfig::BATTERY_MAX_SAMPLE_ATTEMPTS;
  if (slot == 4340) {
    assert(mock::batteryTimeoutsRemaining == 0 && !data.batteryValid && data.temperatureValid);
    assert(mock::radioOutput.size() == sizeof(TowerLoRaProtocol::DataPacket));
    assert(digitalRead(BATTERY_MEASURE_PIN) == LOW && digitalRead(LORA_M0_PIN) == HIGH);
  }
  if (slot == 4420) acceptPacket(2);
  if (slot == 4421) {
    assert(nodeLoRa.status() == NodeLoRaStatus::SUCCESS);
    assert(!mock::httpRunning && mock::wifiStops == 3);
  }
  if (slot == 4750) {
    assert(!maintenance.ownsAdc2() && !mock::httpRunning && !mock::wifiActive);
    assert(data.temperatureValid && mock::wifiStops == 4);
    mock::softApStartFails = false;
  }
  if (slot == 7410) {
    // Keep AUX low once the next packet has gone out, with no ACK for it.
    assert(mock::radioOutput.size() == 3 * sizeof(TowerLoRaProtocol::DataPacket));
    mock::pinLevel[LORA_AUX_PIN] = LOW;
  }
  if (slot == 7600) {
    assert(nodeLoRa.status() == NodeLoRaStatus::DISCONNECTED);
    assert(digitalRead(LORA_M0_PIN) == HIGH && digitalRead(LORA_M1_PIN) == HIGH);
    mock::pinLevel[LORA_AUX_PIN] = HIGH;
  }
  if (slot == 10420) acceptPacket(4);
  if (slot == 10421) assert(nodeLoRa.status() == NodeLoRaStatus::SUCCESS);

  static unsigned auxHeldAt = 0, sixthSentAt = 0;
  constexpr size_t packetSize = sizeof(TowerLoRaProtocol::DataPacket);
  if (slot > 10421 && !auxHeldAt && nodeLoRa.status() == NodeLoRaStatus::READY) {
    auxHeldAt = slot;
    assert(data.orientationValid && mock::radioOutput.size() == 4 * packetSize);
    mock::pinLevel[LORA_AUX_PIN] = LOW;
    mpuWire.available = false;
    // A delayed ACK for the preceding cycle cannot finish this unsent packet.
    TowerLoRaProtocol::AckPacket lateAck{};
    lateAck.nodeId = LORA_NODE_ID;
    lateAck.messageId = previousMessageId;
    lateAck.status = TowerLoRaProtocol::ACK_DUPLICATE;
    TowerLoRaProtocol::finalize(lateAck);
    mock::radioInput.append(reinterpret_cast<const char*>(&lateAck), sizeof(lateAck));
  }
  if (auxHeldAt && slot == auxHeldAt + 6) {
    assert(!data.orientationValid && mock::radioOutput.size() == 4 * packetSize);
    mock::pinLevel[LORA_AUX_PIN] = HIGH;
  }
  if (auxHeldAt && slot == auxHeldAt + 10) {
    acceptPacket(5, false);
    mpuWire.available = true;
  }
  if (!sixthSentAt && mock::radioOutput.size() == 6 * packetSize) {
    sixthSentAt = slot;
    assert(data.orientationValid);
    mpuWire.available = false; // No ACK. This pose may not be replayed past the interruption.
  }
  if (sixthSentAt && slot == sixthSentAt + 18) mpuWire.available = true;
  if (sixthSentAt && slot == sixthSentAt + 100) {
    assert(data.orientationValid && mock::radioOutput.size() == 6 * packetSize);
    assert(nodeLoRa.status() == NodeLoRaStatus::FAILED);
    throw mock::EndSimulation{};
  }
  assert(slot <= 16600);
}
} // namespace

int main() {
  mock::pinLevel[OLED_BUTTON_PIN] = HIGH;
  mock::pinLevel[LORA_AUX_PIN] = HIGH;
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
    std::puts("Node loop: AP shutdown retry, ADC2 ownership, fresh LoRa recovery and Master ACK passed");
  }
}
