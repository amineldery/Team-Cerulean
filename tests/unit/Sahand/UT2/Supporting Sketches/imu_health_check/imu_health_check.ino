// Arduino Due Programming Port, 115200 baud. Keep Cytron power off.
// MinIMU-9 v5: VIN -> 3.3V, GND -> GND, SDA -> D20, SCL -> D21.

#include <Wire.h>

constexpr uint8_t identityRegister = 0x0F;
constexpr float gyroScale = 0.00875f;
constexpr float accelScale = 0.000061f;
uint8_t imuAddress = 0;
uint32_t goodReads = 0;
uint32_t readErrors = 0;

bool readRegisters(uint8_t address, uint8_t firstRegister, uint8_t* bytes, uint8_t length) {
  Wire.beginTransmission(address);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, length) != length) return false;
  for (uint8_t i = 0; i < length; ++i) {
    bytes[i] = Wire.read();
  }
  return true;
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

uint8_t findChip(uint8_t firstAddress, uint8_t secondAddress, uint8_t expectedId) {
  const uint8_t addresses[] = {firstAddress, secondAddress};
  for (uint8_t address : addresses) {
    uint8_t id;
    if (readRegisters(address, identityRegister, &id, 1) && id == expectedId) {
      return address;
    }
  }
  return 0;
}

bool startIMU() {
  const uint8_t address = findChip(0x6B, 0x6A, 0x69);
  if (address == 0) {
    Serial.println("LSM6DS33 not detected. Check 3.3V, GND, SDA and SCL.");
    return false;
  }
  if (!writeRegister(address, 0x12, 0x44) ||  // BDU and register auto-increment
      !writeRegister(address, 0x10, 0x40) ||  // Accelerometer, 104 Hz, +/-2 g
      !writeRegister(address, 0x11, 0x40)) {  // Gyro, 104 Hz, +/-245 deg/s
    Serial.println("LSM6DS33 answered, but configuration failed.");
    return false;
  }

  imuAddress = address;
  Serial.print("LSM6DS33 detected at 0x");
  Serial.println(address, HEX);
  const uint8_t compass = findChip(0x1E, 0x1C, 0x3D);
  if (compass != 0) {
    Serial.print("LIS3MDL compass identity verified at 0x");
    Serial.println(compass, HEX);
  } else {
    Serial.println("LIS3MDL compass did not answer its ID check.");
  }
  return true;
}

float axisValue(const uint8_t* bytes, float scale) {
  const uint16_t raw = (static_cast<uint16_t>(bytes[1]) << 8) | bytes[0];
  return static_cast<int16_t>(raw) * scale;
}

void setup() {
  Serial.begin(115200);
  pinMode(SDA, INPUT);
  pinMode(SCL, INPUT);
  Serial.print("I2C at startup: SDA ");
  Serial.print(digitalRead(SDA) ? "HIGH" : "LOW");
  Serial.print(" | SCL ");
  Serial.println(digitalRead(SCL) ? "HIGH" : "LOW");
  Wire.begin();
  Wire.setClock(100000);
}

void loop() {
  if (imuAddress == 0) {
    if (!startIMU()) {
      delay(1000);
      return;
    }
    delay(100);
  }

  uint8_t data[12];
  if (!readRegisters(imuAddress, 0x22, data, sizeof(data))) {
    ++readErrors;
    Serial.print("I2C read error. Total: ");
    Serial.println(readErrors);
    imuAddress = 0;
    delay(500);
    return;
  }

  const float ax = axisValue(data + 6, accelScale);
  const float ay = axisValue(data + 8, accelScale);
  const float az = axisValue(data + 10, accelScale);
  Serial.print("IMU_OK | gyro XYZ (deg/s): ");
  Serial.print(axisValue(data, gyroScale), 2);
  Serial.print(", "); Serial.print(axisValue(data + 2, gyroScale), 2);
  Serial.print(", "); Serial.print(axisValue(data + 4, gyroScale), 2);
  Serial.print(" | accel: "); Serial.print(sqrt(ax * ax + ay * ay + az * az), 2);
  Serial.print(" g | reads/errors: "); Serial.print(++goodReads);
  Serial.print('/'); Serial.println(readErrors);
  delay(200);
}
