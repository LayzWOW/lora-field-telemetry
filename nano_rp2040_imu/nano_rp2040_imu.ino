#include <Arduino_LSM6DSOX.h>
#include <math.h>

// -----------------------------------------------------------------------
// Arduino Nano RP2040 Connect - Dedicated IMU Streamer with Sensor Fusion
// -----------------------------------------------------------------------
// Reads onboard LSM6DSOX 6-axis IMU (Accelerometer + Gyroscope), applies
// complementary filtering for Pitch/Roll, Euclidean vector norm for shock,
// and streams live CSV packets over Hardware Serial1 (Pin TX).
// Pin TX on Nano RP2040 Connect connects directly to Pin A3 on MKR 1310.
// -----------------------------------------------------------------------

#define IMU_BAUD 115200

// Complementary filter state & constants
// alpha: 0.96 weight on gyroscope integration, 0.04 weight on accelerometer gravity vector
const float ALPHA = 0.96f;
const float DT = 0.025f; // 25ms loop ~ 40Hz
float pitch = 0.0f;
float roll  = 0.0f;
unsigned long lastFilterTime = 0;

void setup() {
  // Initialize USB Serial (optional monitor) and Hardware Serial1 (Pins TX/RX)
  Serial.begin(115200);
  Serial1.begin(IMU_BAUD);

  // Initialize built-in LSM6DSOX IMU
  if (!IMU.begin()) {
    Serial.println("[ERROR] Failed to initialize LSM6DSOX IMU on Nano RP2040!");
  } else {
    Serial.println("[SUCCESS] LSM6DSOX IMU initialized successfully.");
  }
  lastFilterTime = millis();
}

void loop() {
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;

  bool hasAcc = IMU.accelerationAvailable();
  bool hasGyr = IMU.gyroscopeAvailable();

  if (hasAcc) {
    IMU.readAcceleration(ax, ay, az);
  }
  if (hasGyr) {
    IMU.readGyroscope(gx, gy, gz);
  }

  if (hasAcc || hasGyr) {
    unsigned long now = millis();
    float dt = (now - lastFilterTime) / 1000.0f;
    if (dt <= 0.0f || dt > 0.5f) dt = DT;
    lastFilterTime = now;

    // 1. Euclidean Vector Norm (Magnitude of total acceleration in g)
    // |a| = sqrt(ax^2 + ay^2 + az^2)
    float aMag = sqrt(ax * ax + ay * ay + az * az);

    // 2. Accelerometer-derived tilt angles (Trigonometric projection of Earth gravity)
    // Pitch: rotation around Y-axis, Roll: rotation around X-axis
    float pitchAcc = atan2(-ax, sqrt(ay * ay + az * az)) * (180.0f / M_PI);
    float rollAcc  = atan2(ay, az) * (180.0f / M_PI);

    // 3. Mathematical Complementary Filter:
    // Angle = ALPHA * (Angle + Gyro_rate * dt) + (1 - ALPHA) * Acc_Angle
    pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * pitchAcc;
    roll  = ALPHA * (roll  + gx * dt) + (1.0f - ALPHA) * rollAcc;

    // Format: "IMU:ax,ay,az,gx,gy,gz" (preserves exact backward compatibility with sender parser)
    Serial1.print("IMU:");
    Serial1.print(ax, 3); Serial1.print(",");
    Serial1.print(ay, 3); Serial1.print(",");
    Serial1.print(az, 3); Serial1.print(",");
    Serial1.print(gx, 2); Serial1.print(",");
    Serial1.print(gy, 2); Serial1.print(",");
    Serial1.println(gz, 2);

    // Optional debug output on USB Serial monitor showing fused math
    #if 0
    Serial.print("MAG:"); Serial.print(aMag, 2);
    Serial.print(" PITCH:"); Serial.print(pitch, 1);
    Serial.print(" ROLL:"); Serial.println(roll, 1);
    #endif
  }

  delay(25); // ~40 Hz refresh rate
}
