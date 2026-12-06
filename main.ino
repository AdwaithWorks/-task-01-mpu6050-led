#include <Wire.h>
#include <math.h>

// Pin definitions matching your Wokwi wiring
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int LED_PIN = 18;

// MPU6050 I2C address and key registers
constexpr uint8_t MPU6050_ADDR = 0x68;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

// Sampling interval and tilt threshold (degrees)
constexpr unsigned long SAMPLE_INTERVAL_MS = 250;
constexpr float TILT_THRESHOLD_DEG = 25.0f;

unsigned long lastSampleMs = 0;
bool mpuReady = false;

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool readAccelRaw(int16_t &ax, int16_t &ay, int16_t &az) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  size_t requested = Wire.requestFrom(MPU6050_ADDR, static_cast<size_t>(6), true);
  if (requested != 6) {
    return false;
  }

  ax = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  ay = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  az = static_cast<int16_t>((Wire.read() << 8) | Wire.read());
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);

  // Wake up MPU6050 (clears sleep bit in PWR_MGMT_1)
  writeRegister(REG_PWR_MGMT_1, 0x00);
  delay(50);

  Wire.beginTransmission(MPU6050_ADDR);
  mpuReady = (Wire.endTransmission() == 0);

  if (mpuReady) {
    Serial.println("MPU6050 initialized at 0x68.");
  } else {
    Serial.println("MPU6050 not detected. Check 3V3, GND, SDA(21), SCL(22).");
  }
}

void loop() {
  unsigned long now = millis();
  if (now - lastSampleMs < SAMPLE_INTERVAL_MS) {
    return;
  }
  lastSampleMs = now;

  if (!mpuReady) {
    digitalWrite(LED_PIN, LOW);
    return;
  }

  int16_t rawAx = 0, rawAy = 0, rawAz = 0;
  if (!readAccelRaw(rawAx, rawAy, rawAz)) {
    Serial.println("Failed to read accelerometer data.");
    return;
  }

  // Default +/-2g range => 16384 LSB/g
  constexpr float ACCEL_SCALE_G = 16384.0f;
  float axG = rawAx / ACCEL_SCALE_G;
  float ayG = rawAy / ACCEL_SCALE_G;
  float azG = rawAz / ACCEL_SCALE_G;

  // Calculate pitch/tilt angle in degrees from gravity vector
  float tiltDeg = atan2(axG, sqrt(ayG * ayG + azG * azG)) * 180.0f / PI;
  bool alert = (fabs(tiltDeg) >= TILT_THRESHOLD_DEG);

  digitalWrite(LED_PIN, alert ? HIGH : LOW);

  Serial.print("aX: ");
  Serial.print(axG, 2);
  Serial.print(" g | aY: ");
  Serial.print(ayG, 2);
  Serial.print(" g | aZ: ");
  Serial.print(azG, 2);
  Serial.print(" g | Tilt: ");
  Serial.print(tiltDeg, 1);
  Serial.print(" deg | LED: ");
  Serial.println(alert ? "ON (ALERT)" : "OFF");
}