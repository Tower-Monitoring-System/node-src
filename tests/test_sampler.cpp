#include "MpuSampler.h"
#include <cassert>
#include <cstdio>

namespace {
nodeimu::MpuSampler sampler(Wire, 0x68);

void release(unsigned n) {
  nodeimu::Snapshot frame;
  const bool fresh = sampler.snapshot(frame);
  if (n == 2) assert(fresh && frame.timeUs == 20000);
  if (n == 20) assert(fresh && frame.connected && !frame.inclination.valid);
  if (n == 2300) {
    assert(fresh && frame.connected && frame.inclination.valid);
    assert(frame.timeUs == int64_t(n - 1) * 20000);
    assert(frame.inclination.baselineSamples == config::kBaselineCaptureSamples);
    mock::clockMs += 45;
  }
  if (n == 2301) assert(fresh && !frame.inclination.valid && frame.timeUs == 46045000);
  if (n == 2320) Wire.available = false;
  if (n == 2324) {
    assert(fresh && !frame.connected && !frame.inclination.valid);
    Wire.available = true;
  }
  if (n == 2400) assert(fresh && frame.connected && !frame.inclination.valid);
  if (n == 4440) {
    assert(fresh && frame.connected && frame.inclination.valid);
    assert(frame.inclination.baselineSamples == config::kBaselineCaptureSamples);
    throw mock::EndSimulation{};
  }
}
} // namespace

int main() {
  Wire.respondingAddress = 0x68;
  Wire.registers[0x75] = 0x68;
  Wire.registers[0x3a] = 1;
  Wire.registers[0x3f] = 0x40;
  assert(sampler.begin(18, 19));
  assert(Wire.sda == 18 && Wire.scl == 19);
  mock::onRelease = release;
  try {
    mock::samplingTask(mock::context);
  } catch (const mock::EndSimulation&) {
    assert(Wire.registers[0x1a] == 4 && Wire.registers[0x19] == 9);
    mock::clockMs += 120;
    nodeimu::Snapshot stale;
    assert(!sampler.snapshot(stale));
    std::puts("Node 50 Hz task, skipped slots, I2C recovery and snapshot freshness passed");
    return 0;
  }
  return 1;
}
