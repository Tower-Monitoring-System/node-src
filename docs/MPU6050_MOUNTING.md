# Verify the MPU6050 mounting on the assembled Node

## Coordinate frames

- **Sensor** is the MPU6050 chip's original X/Y/Z. Accelerometer offset and scale and gyroscope bias are applied in these axes.
- **Node** stays fixed to the enclosure. Mark +Z along the intended upward longitudinal direction of the upright Tower. Choose and mark +X along a reproducible transverse feature of the enclosure. Mark +Y using **+Y = +Z Ã— +X**. Positive rotations use the right-hand rule.
- **World** has +Z pointing up, opposite gravity. An accelerometer at rest measures specific force toward World +Z. As the enclosure tilts, the World vertical has changing components in the Node frame.

The sensor's angle to the PCB describes only part of the mechanical assembly. Use the whole enclosure in the orientation it will have on the Tower, or a controlled fixture that reproduces that orientation. The configured mapping `{+1,+2,+3}` is the existing setting awaiting physical confirmation.

## Collect the signed axes

1. Use a level or plumb reference to seat the **fully assembled enclosure** upright on the fixture. Let the gyro confirm its stationary bias. Open Serial Monitor at **115200 baud** with newline termination. Send `IMU STATUS`, then `IMU MOUNT ON`.
2. With the enclosure stationary, identify the dominant component of **`A[g] c=`**, the calibrated accelerometer in Sensor axes. Its signed axis is the candidate `kMountingZ`. Its magnitude should be near 1 g. Sustained transverse components can reflect fixture alignment, sensor calibration or a mounting offset that an orthogonal mapping cannot correct.
3. Starting upright, rotate the fixture slowly in the positive right-hand direction around the marked **Node X**. Read **`G[dps] c=`** while the fixture is moving. The dominant signed Sensor axis is the candidate `kMountingX`. Repeat in the negative direction and verify the same component reverses sign. Return upright and repeat both directions around the marked **Node Y** to identify `kMountingY`. Label each log section before sharing it. Send `IMU MOUNT OFF` when finished.
4. Use three different Sensor axes and check that their signed directions form a right-handed frame. The firmware requires determinant **+1** at compile time. If the trial results imply reflection, repeated axes or ambiguous signs, repeat the controlled motions and check the axis labels. A stationary reading establishes one vertical axis. The gyro motions establish the transverse directions.

The diagnostic emits up to ten sample groups per second. Each group has a sequence and monotonic timestamp plus the configured signed mapping. In each vector row, `r` is raw Sensor, `c` is calibrated Sensor, and `n` is calibrated Node. `deg` lists **roll / pitch / spatial tilt** for absolute and relative measurements from the selected stage. The header includes `ac` and `gc` for confirmed accelerometer and gyro calibration, and `base` for a usable commissioned baseline. For physical mapping, use samples with `st=5` (valid), `ac=1` and `gc=1`. Unavailable fields appear as `nan`. The angles in this log use structural conventions. LoRa v1 Z carries gyro-relative yaw.

## Apply and confirm the mapping

Edit only `kMountingX`, `kMountingY` and `kMountingZ` in [Config.h](../Node/src/Imu/Config.h) once the fixture readings agree. Each entry names the signed Sensor axis used by the corresponding Node axis. For example, `{+2,+3,+1}` means Node X = Sensor +Y, Node Y = Sensor +Z, and Node Z = Sensor +X. This example describes a perpendicular mounting on a fixture.

Build and load the verified configuration on the assembled Node. Check these cases using the same fixture.

| Test position | Expected log |
|---|---|
| Upright and stationary | `A[g] n=` near `0/0/+1`, and absolute roll, pitch and spatial tilt near zero |
| Positive rotation about X | Positive dominant Node gyro X during motion and positive roll at rest, with pitch near its original value |
| Positive rotation about Y | Positive dominant Node gyro Y during motion and positive pitch at rest, with roll near its original value |
| Negative single-axis rotations | Corresponding gyro and angle signs reversed |
| Known roll and pitch together | Spatial tilt consistent with `acos(cos(roll) Ã— cos(pitch))`, with angles converted to radians for the calculation |

Keep the existing six-face coefficients for the same physical MPU6050. The baseline store rejects a baseline commissioned with a different mapping while preserving the sensor calibration. Once the absolute and signed-axis checks pass, put the enclosure in the intended initial monitored pose and run `IMU BASELINE`. Wait for `saved`, then verify the relative angles are near zero at that pose. Commissioning defines the relative origin. Absolute tilt remains measured against the intended upright axis.

If an upright fixture still gives a repeatable off-axis residual after verifying the signed axes and sensor coefficients, record the measured residual and the fixture reference. It can reveal non-orthogonal mechanical alignment that needs separate assessment.


## Software verification

The host suite enumerates all 343 triplets over −3 through +3 and accepts the 24 right-handed permutations. For each valid mapping it compares all seven filter stages with the same simulated motion in the identity frame, including commissioned-baseline changes, both signs of single-axis motion, and combined tilt. The Node adapter is also built for perpendicular and inverted fixtures to exercise vibration, alarm hysteresis, relative yaw and the LoRa v1 layout. The NVS test presents an intact record from another mounting and verifies it is rejected while the sensor calibration remains readable.

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA.** The independent Node/reference benchmark matched 73,095 frames with a maximum exported angle difference of 0° at a 0.000001° tolerance. ESP32 Dev Module build with warnings enabled used 394,644 bytes of flash and 33,756 bytes of static RAM. Without a trace request the sampling task only checks the request flag. It copies a frame on request, with diagnostic vector calculations and UART formatting in the Node loop. Fixture measurements for this specific enclosure are pending.
