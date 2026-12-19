# MPU6050 coordinate conventions

The installed mapping is **Node X = Sensor X, Node Y = −Sensor Y, Node Z = −Sensor Z**. Its determinant is +1, preserving handedness for gyro integration. Sensor correction precedes remapping. Node +Z is the enclosure's intended upright axis. A stationary accelerometer measures specific force toward world vertical.

For filtered unit gravity direction **g = (gx, gy, gz)**, roll is `atan2(gy, gz)` and internal pitch is `atan2(−gx, hypot(gy, gz))`. Legacy pitch starts as `p = −internalPitch`. For `gz < 0`, it becomes `180° − p` if `p > 0` and `−180° − p` otherwise. Absolute spatial tilt Z is `atan2(hypot(gx, gy), gz)`, spanning 0°–180°. Relative inclination is `atan2(|g₀ × g|, g₀ · g)`.

| Reference observation | Expected response |
|---|---|
| Upright hold | Dominant acceleration on Node +Z |
| Positive rotation about Node X or Y | Positive corresponding mounted gyro component |
| Reversed rotation | Corresponding gyro sign reverses |
| Combined X/Y tilt | Spatial tilt equals the gravity-vector angle to Node +Z |

Residual mechanical alignment and accelerometer bias contribute separately to absolute-angle error.
