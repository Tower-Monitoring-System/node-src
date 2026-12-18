// Replays host fixture frames through the production calibration, filters and NVS format.
#include "BaselineStore.h"
#include "LoRaProtocol.h"
#include <cstdio>

int main() {
  nodeimu::TowerInclination pipeline;
  imu::SensorCalibration calibration;
  nodeimu::BaselineCapture capture;
  imu::Sample sample;
  unsigned phase, status;
  long long timeUs;
  bool started = false;
  nodeimu::BaselineRecord baseline;
  while (scanf("%u %u %lld %u %f %f %f %f %f %f %f", &phase, &sample.sequence,
               &timeUs, &status,
               &sample.accelerationG.x, &sample.accelerationG.y, &sample.accelerationG.z,
               &sample.gyroDps.x, &sample.gyroDps.y, &sample.gyroDps.z, &sample.temperatureC) == 11) {
    sample.timeUs = timeUs;
    sample.status = static_cast<imu::SampleStatus>(status);
    if (phase == 1) {
      if (!calibration.active() && !calibration.data().gyroConfirmed) calibration.start(sample.timeUs);
      if (calibration.active()) calibration.update(sample);
      continue;
    }
    if (phase == 3) {
      pipeline.interrupt();
      if (!nodeimu::readBaseline(baseline)) return 2;
      capture.restore(baseline);
    }
    const auto measured = pipeline.update(sample, calibration.data());
    if (phase == 2) {
      if (!started && measured.valid()) {
        if (!capture.start(sample.timeUs, calibration.data().gyroConfirmed)) return 3;
        started = true;
      }
      capture.observe(sample, measured, calibration.data(), true, true, false, sample.timeUs);
      if (capture.takeWrite(nodeimu::baselineFrame(calibration.data()), baseline)) {
        capture.finishWrite(nodeimu::writeBaseline(baseline));
      }
    }
    const auto& g = measured.gravity;
    TowerLoRaProtocol::DataPacket packet{};
    if (measured.valid())
      TowerLoRaProtocol::setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured),
                                        measured.absolute.tilt);
    printf("%u,%u,%.9g,%.9g,%.9g,%d,%d\n", sample.sequence, unsigned(measured.valid()), g.x, g.y, g.z,
           int(packet.xCentidegrees), int(packet.yCentidegrees));
  }
  const auto view = capture.view(nodeimu::baselineFrame(calibration.data()));
  const auto& a = view.saved.angles;
  fprintf(stderr, "%u,%u,%.9g,%.9g,%.9g\n", unsigned(view.state), view.saved.samples,
          a.roll, a.pitch, a.tilt);
}
