#include "MPU6050Driver/MPU6050Driver.h"
#include <cassert>
#include <cstdio>

int main() {
  using imu::SampleStatus;
  TwoWire wire;
  wire.registers[0x75] = 0x68; // AD0 high does not change WHO_AM_I.
  wire.registers[0x3a] = 1;
  wire.registers[0x3f] = 0x40; // +1 g on Z.
  imu::MPU6050Driver driver(wire, {18, 19, 400000, 4, 0, 4, 1000000});
  assert(driver.begin());
  unsigned seq = 0;
  int64_t now = 0;
  const auto poll = [&] { now += 20000; return driver.read(now, ++seq); };
  imu::Sample s;
  for (unsigned i = 0; i < 10; ++i) s = poll();
  assert(s.status == SampleStatus::Valid && s.accelerationG.z == 1);
  assert(s.timeUs == now && s.sequence == seq);
  assert(driver.connected() && driver.address() == 0x69 && driver.errors() == 0);
  wire.registers[0x3a] = 0;
  assert(poll().status == SampleStatus::NotReady && driver.connected());
  wire.registers[0x3a] = 1;
  wire.registers[0x43] = 0x80;
  assert(poll().status == SampleStatus::GyroSaturated && driver.connected());
  wire.registers[0x43] = 0;
  wire.available = false;
  for (unsigned i = 0; i < 3; ++i) {
    s = poll();
    assert(s.status == SampleStatus::I2cError && s.sequence == seq);
  }
  assert(!driver.connected() && driver.errors() == 3 && poll().status == SampleStatus::Offline);
  wire.available = true;
  for (unsigned i = 0; i < 60; ++i) s = poll();
  assert(s.status == SampleStatus::Valid && driver.connected() && wire.beginCalls == 1);
  driver.reconfigure(0);
  for (unsigned i = 0; i < 10; ++i) s = poll();
  assert(s.status == SampleStatus::Valid && wire.registers[0x19] == 79 && wire.registers[0x1a] == 0);
  std::puts("Driver integration passed: AD0, no fresh frame, gyro saturation, disconnect/retry, DLPF");
}
