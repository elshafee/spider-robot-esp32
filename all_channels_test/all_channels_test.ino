/*
  PCA9685 16-channel servo test (ESP32 Dev Module, no extra libraries)
  Wiring: SDA=GPIO21, SCL=GPIO22, VCC=3V3, GND=GND, V+ = separate 5-6V supply

  Open Serial Monitor at 115200 and send:
    a      test channels 0-15, one at a time
    0..15  test one channel
    x      stop now, all outputs off
  Nothing moves until you send a command.
*/
#include <Wire.h>

const int SDA_PIN = 21, SCL_PIN = 22;
const uint8_t ADDR = 0x40;

// Pulse widths in microseconds. Widen in small steps if the servo is attached.
const int CENTER_US = 1500;
const int MIN_US    = 1400;
const int MAX_US    = 1600;
const int HOLD_MS   = 700;    // time at each position
const int GAP_MS    = 1500;   // pause between channels

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool writeChannel(int ch, uint16_t off) {
  Wire.beginTransmission(ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(off & 0xFF);
  Wire.write(off >> 8);
  return Wire.endTransmission() == 0;
}

bool servoUs(int ch, int us) { return writeChannel(ch, (uint32_t)us * 4096 / 20000); }
bool servoOff(int ch)        { return writeChannel(ch, 0x1000); }
bool allOff()                { return writeReg(0xFD, 0x10); }

bool initPCA9685() {
  bool ok = allOff();
  ok &= writeReg(0x00, 0x10);   // sleep, needed to set the frequency
  ok &= writeReg(0xFE, 121);    // 50 Hz
  ok &= writeReg(0x01, 0x04);   // normal push-pull outputs
  ok &= writeReg(0x00, 0x20);   // wake up, auto-increment on
  delay(5);
  return ok;
}

// Waits, but returns false as soon as 'x' is received.
bool waitOrStop(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == 'x' || c == 'X') return false;
    }
    delay(5);
  }
  return true;
}

bool stopAll(const char *why) {
  bool ok = allOff();
  Serial.printf("%s - %s\n", why, ok ? "all outputs off" : "COULD NOT SWITCH OFF, cut servo power!");
  return false;
}

bool testChannel(int ch) {
  Serial.printf("Channel %d: ", ch);

  // Short bursts to centre, so a blocked servo is not pushed for long
  for (int i = 0; i < 5; i++) {
    if (!servoUs(ch, CENTER_US)) return stopAll("I2C error");
    if (!waitOrStop(80)) return stopAll("Stopped");
    if (!servoOff(ch)) return stopAll("I2C error");
    if (!waitOrStop(400)) return stopAll("Stopped");
  }

  const int steps[] = {CENTER_US, MIN_US, CENTER_US, MAX_US, CENTER_US};
  for (int us : steps) {
    Serial.printf("%d ", us);
    if (!servoUs(ch, us)) return stopAll("I2C error");
    if (!waitOrStop(HOLD_MS)) return stopAll("Stopped");
  }
  if (!servoOff(ch)) return stopAll("I2C error");
  Serial.println("done");
  return true;
}

void menu() {
  Serial.println("Send: a = all channels, 0-15 = one channel, x = stop");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(20);
  delay(200);
  Serial.println("\nPCA9685 16-channel servo test");
  Serial.println(initPCA9685() ? "PCA9685 OK, all outputs off" : "PCA9685 NOT FOUND - check wiring");
  menu();
}

void loop() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd.equalsIgnoreCase("x")) { stopAll("Stopped"); return; }

  bool all = cmd.equalsIgnoreCase("a");
  bool number = cmd.length() <= 2;
  for (char c : cmd) if (!isDigit(c)) number = false;
  int ch = cmd.toInt();
  if (!all && !(number && ch <= 15)) { Serial.println("Unknown command"); menu(); return; }

  if (!initPCA9685()) { stopAll("PCA9685 not responding"); return; }

  if (all) {
    for (int c = 0; c < 16; c++) {
      if (!testChannel(c)) { menu(); return; }
      if (!waitOrStop(GAP_MS)) { stopAll("Stopped"); menu(); return; }
    }
    Serial.println("All 16 channels finished");
  } else {
    testChannel(ch);
  }
  menu();
}
