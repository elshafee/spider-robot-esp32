/*
  Holds all 8 spider servos at the home position so the legs can be fitted.
  ESP32 Dev Module + PCA9685. No extra libraries needed.
  Wiring: SDA=GPIO21, SCL=GPIO22, VCC=3V3, GND=GND, V+ = separate 5-6V supply

  WARNING: servos start moving 3 seconds after power-up, one at a time.
  Take the legs/arms off the servo shafts first.
*/
#include <Wire.h>

const int HOME_ANGLE = 90;     // 90 = middle = "Stand" in the phone-control sketch
const int SERVO_COUNT = 8;     // channels 0-3 hips, 4-7 knees

const int SDA_PIN = 21, SCL_PIN = 22;
const uint8_t PCA = 0x40;
const uint8_t PRESCALE = 131;                  // same calibration as the robot code
const int MIN_PULSE = 120, MAX_PULSE = 500;
const bool REVERSED[SERVO_COUNT] = {0, 0, 1, 1, 0, 0, 1, 1};

bool holding = false;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int readReg(uint8_t reg) {
  Wire.beginTransmission(PCA);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)PCA, 1) != 1) return -1;
  return Wire.read();
}

bool driverReady() { return readReg(0x00) == 0x20 && readReg(0xFE) == PRESCALE; }

bool initDriver() {
  writeReg(0xFD, 0x10);          // all outputs off
  writeReg(0x00, 0x10);
  writeReg(0xFE, PRESCALE);      // about 50 Hz
  writeReg(0x01, 0x04);
  writeReg(0x00, 0x20);
  delay(5);
  return driverReady();
}

bool writeServo(int ch, int angle) {
  angle = constrain(angle, 5, 175);
  if (REVERSED[ch]) angle = 180 - angle;
  uint16_t off = map(angle, 0, 180, MIN_PULSE, MAX_PULSE);
  Wire.beginTransmission(PCA);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  return Wire.endTransmission() == 0;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(20);
  initDriver();                  // switches every output off
  Serial.println("\nServo home position - moving in 3 seconds");
  delay(3000);
}

void loop() {
  if (!holding) {
    if (!initDriver()) {
      Serial.println("PCA9685 NOT FOUND - check wiring");
      delay(2000);
      return;
    }
    for (int ch = 0; ch < SERVO_COUNT; ch++) {
      bool ok = writeServo(ch, HOME_ANGLE);
      Serial.printf("Channel %d -> %d degrees %s\n", ch, HOME_ANGLE, ok ? "" : "ERROR");
      delay(500);
    }
    holding = true;
    Serial.println("Holding. Fit the legs now, then switch the power off.");
  }
  delay(1000);
  if (!driverReady()) {
    Serial.println("PCA9685 lost or reset - restarting in 3 seconds");
    writeReg(0xFD, 0x10);
    holding = false;
    delay(3000);
  }
}
