// Replays host fixture frames through the production calibration, filters and NVS format.
#include "BaselineStore.h"
#include "LoRaProtocol.h"
#include <cstdio>

int main() {
  namespace wire = TowerLoRaProtocol;
  nodeimu::TowerInclination pipeline;
  imu::SensorCalibration calibration;
  nodeimu::BaselineCapture capture;
  wire::PacketParser parser;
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
      calibration.load(calibration.forStorage());
      capture.restart();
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
    const float roll = measured.absolute.roll;
    const float pitch = nodeimu::legacyPitch(measured);
    const float tilt = measured.absolute.tilt;
    wire::DataPacket packet{};
    if (measured.valid()) wire::setOrientation(packet, roll, pitch, tilt);
    packet.messageId = sample.sequence;
    wire::finalize(packet);
    wire::DataPacket decoded{};
    wire::AckPacket ack{};
    auto parsed = wire::ParseResult::NONE;
    for (size_t i = 0; i < sizeof(packet); ++i)
      parsed = parser.push(reinterpret_cast<const uint8_t*>(&packet)[i], decoded, ack);
    if (parsed != wire::ParseResult::DATA || decoded.messageId != sample.sequence) return 4;
    const float wireRoll = decoded.validFlags & wire::FLAG_X_VALID ? decoded.xCentidegrees / 100.0f : NAN;
    const float wirePitch = decoded.validFlags & wire::FLAG_Y_VALID ? decoded.yCentidegrees / 100.0f : NAN;
    const float wireTilt = decoded.validFlags & wire::FLAG_Z_VALID ? decoded.zCentidegrees / 100.0f : NAN;
    printf("%u,%u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n", sample.sequence,
           unsigned(measured.valid()), g.x, g.y, g.z, roll, pitch, tilt, wireRoll, wirePitch, wireTilt);
  }
  const auto view = capture.view(nodeimu::baselineFrame(calibration.data()));
  const auto& a = view.saved.angles;
  fprintf(stderr, "%u,%u,%.9g,%.9g,%.9g\n", unsigned(view.state), view.saved.samples,
          a.roll, a.pitch, a.tilt);
}
