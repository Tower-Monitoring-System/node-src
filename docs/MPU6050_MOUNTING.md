# Verify the MPU6050 mounting on the assembled Node

## Coordinate frames

- **Sensor** is the MPU6050 chip's original X/Y/Z. Accelerometer offset and scale and gyroscope bias are applied in these axes.
- **Node** stays fixed to the enclosure. Mark +Z along the intended upward longitudinal direction of the upright Tower. Choose and mark +X along a reproducible transverse feature of the enclosure. Mark +Y using **+Y = +Z Ã— +X**. Positive rotations use the right-hand rule.
- **World** has +Z pointing up, opposite gravity. An accelerometer at rest measures specific force toward World +Z. As the enclosure tilts, the World vertical has changing components in the Node frame.

The sensor's angle to the PCB describes only part of the mechanical assembly. Use the whole enclosure in the orientation it will have on the Tower, or a controlled fixture that reproduces that orientation. The verified mapping for this enclosure is `{+1,-2,-3}`.

## Collect the signed axes

1. Use a level or plumb reference to seat the **fully assembled enclosure** upright on the fixture. Let the gyro confirm its stationary bias. Open Serial Monitor at **115200 baud** with newline termination. Send `IMU STATUS`, then `IMU MOUNT ON`.
2. With the enclosure stationary, identify the dominant component of **`A[g] c=`**, the calibrated accelerometer in Sensor axes. Its signed axis is the candidate `kMountingZ`. Its magnitude should be near 1 g. Sustained transverse components can reflect fixture alignment, sensor calibration or a mounting offset that an orthogonal mapping cannot correct.
3. Starting upright, rotate the fixture slowly in the positive right-hand direction around the marked **Node X**. Read **`G[dps] c=`** while the fixture is moving. The dominant signed Sensor axis is the candidate `kMountingX`. Repeat in the negative direction and verify the same component reverses sign. Return upright and repeat both directions around the marked **Node Y** to identify `kMountingY`. Label each log section before sharing it. Send `IMU MOUNT OFF` when finished.
4. Use three different Sensor axes and check that their signed directions form a right-handed frame. The firmware requires determinant **+1** at compile time. If the trial results imply reflection, repeated axes or ambiguous signs, repeat the controlled motions and check the axis labels. A stationary reading establishes one vertical axis. The gyro motions establish the transverse directions.

The diagnostic emits up to ten sample groups per second. Each group has a sequence and monotonic timestamp plus the configured signed mapping. In each vector row, `r` is raw Sensor, `c` is calibrated Sensor, and `n` is calibrated Node. `deg` lists **roll / pitch / spatial tilt** for the absolute measurement after the Moving Average. The header includes `ac` and `gc` for confirmed accelerometer and gyro calibration and `mat=1` when cross-axis correction is active. For physical mapping, use valid samples (`st=5`) and verify gyro confirmation (`gc=1`) before using its rate. `ac=0` means the acceleration is uncalibrated. The `dieC` and `gyroCalC` fields identify the current die temperature and its gyro calibration reference. Unavailable fields appear as `nan`. The angles in this log use structural conventions. LoRa v1 Z carries the same absolute spatial tilt.

## Commission the assembled Node

Keep the enclosure still in its installed orientation and confirm gyro bias from the dashboard. Capture the baseline after the filters settle. The production workflow uses raw acceleration when a measured diagonal profile is absent. The six-face matrix solver remains available to historical benchmarks and calibration unit tests.

## Apply and confirm the mapping

Edit only `kMountingX`, `kMountingY` and `kMountingZ` in [Config.h](../Node/src/Imu/Config.h) once the fixture readings agree. Each entry names the signed Sensor axis used by the corresponding Node axis. For example, `{+2,+3,+1}` means Node X = Sensor +Y, Node Y = Sensor +Z, and Node Z = Sensor +X. This example describes a perpendicular mounting on a fixture.

Build and load the verified configuration on the assembled Node. Check these cases using the same fixture.

| Test position | Expected log |
|---|---|
| Upright and stationary | `A[g] n=` near `0/0/+1`, and record the residual roll, pitch and spatial tilt at the fixture reference |
| Positive rotation about X | Positive dominant Node gyro X during motion and positive roll at rest, with pitch near its original value |
| Positive rotation about Y | Positive dominant Node gyro Y during motion and positive pitch at rest, with roll near its original value |
| Negative single-axis rotations | Corresponding gyro and angle signs reversed |
| Known roll and pitch together | Spatial tilt consistent with `acos(cos(roll) Ã— cos(pitch))`, with angles converted to radians for the calculation |

After the signed-axis checks pass, confirm the assembled Node baseline and transfer its Roll and Legacy Pitch to the authorized Google Apps Script properties. A mounting or accelerometer profile change requires establishing a new reference.

If an upright fixture still gives a repeatable off-axis residual after verifying the signed axes and sensor coefficients, record the measured residual and the fixture reference. It can reveal non-orthogonal mechanical alignment that needs separate assessment.

See the [benchmark report](../tests/BENCHMARK_REPORT.md) for software verification.
