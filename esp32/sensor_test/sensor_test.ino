/*
  Finds wiring problems of the encoders, the MPU6050 and the ultrasonic. The motors stay off.
  Encoders: left C1 18, C2 19    right C1 16, C2 17
  MPU6050: SDA 21, SCL 22        Ultrasonic: Trig 23, Echo 34        VCC of both: 3V3
*/
#include <Wire.h>

const int SDA_PIN = 21, SCL_PIN = 22, TRIG = 23, ECHO = 34;

// The MPU6050 board pulls both wires HIGH when it has power. Our weak pull-down cannot beat that.
bool pulledHigh(int pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delay(5);
  return digitalRead(pin);
}

int findDevice(int sda, int scl) {            // returns the I2C address, or 0
  int found = 0;
  Wire.begin(sda, scl, 100000);
  Wire.setTimeOut(20);
  for (int address = 1; address < 127 && !found; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) found = address;
  }
  Wire.end();
  return found;
}

void testImu() {
  bool sda = pulledHigh(SDA_PIN), scl = pulledHigh(SCL_PIN);
  Serial.printf("MPU6050: SDA wire %s, SCL wire %s\n", sda ? "OK" : "LOW", scl ? "OK" : "LOW");
  if (!sda && !scl) { Serial.println("  -> no power (VCC, GND) or both wires are loose"); return; }
  if (!sda || !scl) { Serial.println("  -> the LOW wire is loose or on the wrong pin"); return; }
  int address = findDevice(SDA_PIN, SCL_PIN);
  if (address == 0x68) Serial.println("  -> WORKS");
  else if (address) Serial.printf("  -> answers at address 0x%02X, not 0x68. Send me this\n", address);
  else if (findDevice(SCL_PIN, SDA_PIN)) Serial.println("  -> SDA and SCL are swapped");
  else Serial.println("  -> wires have power but no answer. Check GND and the soldering");
}

void testUltrasonic() {
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  delay(5);
  bool highBefore = digitalRead(ECHO);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(20);
  digitalWrite(TRIG, LOW);
  unsigned long echo = pulseIn(ECHO, HIGH, 300000);     // us
  Serial.printf("ULTRASONIC: echo before pulse %s, echo time %lu us\n", highBefore ? "HIGH" : "low", echo);
  if (highBefore) Serial.println("  -> Echo is always HIGH: wrong pin or loose wire");
  else if (echo == 0) Serial.println("  -> no answer at all: check VCC, GND, Trig 23, Echo 34");
  else if (echo > 23300) Serial.println("  -> the sensor answers but hears nothing: hold a flat box at 30 cm");
  else Serial.printf("  -> WORKS: %.1f cm\n", echo * 0.0343f / 2);
}

// Counts how often each encoder wire changes. Turn the wheels by hand: all 4 numbers must grow.
const int ENCODER[4] = {18, 19, 16, 17};
const char *ENCODER_NAME[4] = {"LEFT  C1 (18)", "LEFT  C2 (19)", "RIGHT C1 (16)", "RIGHT C2 (17)"};
volatile long changes[4];
void IRAM_ATTR change0() { changes[0] = changes[0] + 1; }
void IRAM_ATTR change1() { changes[1] = changes[1] + 1; }
void IRAM_ATTR change2() { changes[2] = changes[2] + 1; }
void IRAM_ATTR change3() { changes[3] = changes[3] + 1; }

void testEncoders() {
  for (int i = 0; i < 4; i++)
    Serial.printf("ENCODER %s: %ld changes, now %s\n", ENCODER_NAME[i], changes[i], digitalRead(ENCODER[i]) ? "HIGH" : "low");
}

void setup() {
  for (int pin : {25, 26, 27, 32, 33, 13}) {            // motors off
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pinMode(ECHO, INPUT);
  void (*handlers[4])() = {change0, change1, change2, change3};
  for (int i = 0; i < 4; i++) {
    pinMode(ENCODER[i], INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER[i]), handlers[i], CHANGE);
  }
  Serial.begin(115200);
}

void loop() {
  Serial.println("------------------------------");
  testEncoders();
  testImu();
  testUltrasonic();
  delay(1000);
}
