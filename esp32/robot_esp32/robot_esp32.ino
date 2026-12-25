/*
  Main ESP32 program of the robot
  Board: ESP32 (38 pins), core 2.0.17   Driver: L298N   Motors: JGA25-370, 12 V
  Sensors: 2 wheel encoders, MPU6050, one HC-SR04 (front)

  The Raspberry Pi decides where to go. This program keeps each wheel at the wanted speed
  and sends the sensor values back. They talk with text lines over USB, 115200 baud.

  From the Pi:   V <left RPM> <right RPM>             wanted wheel speeds, for example  V 60 60
  To the Pi:     D,<time ms>,<left ticks>,<right ticks>,<turn rate rad/s>    50 times per second
                 U,<distance cm>                      about 16 times per second, -1 = no echo
                 I,<text>  information      E,<text>  problem
  Turn rate is positive when the robot turns left. It is "nan" if the MPU6050 does not answer.
  Keep the robot still for 2 s after the start, until "I,READY".

  The motors stop by themselves if:
    - no V line arrives for 0.3 s (program stopped, cable unplugged)
    - a wheel should turn but its encoder does not count for 1 s. Send V 0 0 to allow driving again
*/
#include <Wire.h>

// ---------- MEASURED VALUES (motor_pid_tuning, 2026-12-24) ----------
const float TICKS_PER_TURN = 1557.0;
const int LEFT_MOTOR_SIGN = 1,    RIGHT_MOTOR_SIGN = 1;
const int LEFT_ENCODER_SIGN = -1, RIGHT_ENCODER_SIGN = 1;
const float LEFT_KP  = 0.988, LEFT_KI  = 13.135;     // units: RPM, seconds, PWM 0 to 255
const float RIGHT_KP = 1.318, RIGHT_KI = 15.492;
const float MAX_RPM = 158;                           // highest safe target

// The right encoder's C2 gives no signal (2026-12-24). With false, only C1 is counted: each change
// is 2 ticks, and the direction is taken from the motor command. Set to true after a repair.
const bool RIGHT_C2_WORKS = false;

// ---------- SETTINGS ----------
const int PWM_FREQUENCY = 1000, PWM_BITS = 8;
const unsigned long LOOP_US = 20000;          // PID and D line every 20 ms
const unsigned long COMMAND_TIMEOUT = 300;    // ms without a V line, then stop
const unsigned long STUCK_TIME = 1000;        // ms without encoder counts, then stop
const unsigned long SONAR_PERIOD = 60;        // ms between two pulses (datasheet)
const unsigned long MAX_ECHO = 23300;         // us, 4 m
const int TRIG = 23, ECHO = 34, SDA_PIN = 21, SCL_PIN = 22;
const int MPU = 0x68;                         // I2C address of the MPU6050

struct Motor {
  int channel, en, in1, in2;                  // PWM channel and L298N pins
  int c1, c2;                                 // encoder pins
  int motorSign, encoderSign;
  float kp, ki;
  volatile long count;                        // raw encoder ticks
  long lastTicks;
  float target, rpm, integral;
  unsigned long lastGood;                     // last time the wheel turned as wanted, ms
};

Motor leftM  = {0, 25, 26, 27, 18, 19, LEFT_MOTOR_SIGN,  LEFT_ENCODER_SIGN,  LEFT_KP,  LEFT_KI,  0, 0, 0, 0, 0, 0};
Motor rightM = {1, 13, 32, 33, 16, 17, RIGHT_MOTOR_SIGN, RIGHT_ENCODER_SIGN, RIGHT_KP, RIGHT_KI, 0, 0, 0, 0, 0, 0};

unsigned long lastCommand = 0;                // time of the last V line, ms
bool locked = false;                          // true after a stuck wheel
char line[32];                                // text arriving from the Pi
int lineLength = 0;
bool imuOk = false;
float gyroZero = NAN;                         // gyro reading when the robot is still, measured at the start
unsigned long lastImuTry = 0;
volatile unsigned long echoStart = 0, echoTime = 0;
volatile bool echoDone = false;
bool sonarWaiting = false;
unsigned long lastPulse = 0;

// ---------- ENCODERS: every change of C1 or C2 is one tick ----------
void IRAM_ATTR leftC1()  { if (digitalRead(18) != digitalRead(19)) leftM.count = leftM.count + 1;  else leftM.count = leftM.count - 1; }
void IRAM_ATTR leftC2()  { if (digitalRead(18) == digitalRead(19)) leftM.count = leftM.count + 1;  else leftM.count = leftM.count - 1; }
void IRAM_ATTR rightC1() { if (digitalRead(16) != digitalRead(17)) rightM.count = rightM.count + 1; else rightM.count = rightM.count - 1; }
volatile int rightDirection = 1;                      // 1 forward, -1 backward, from the last command
void IRAM_ATTR rightC1Only() { rightM.count = rightM.count + 2 * rightDirection; }
void IRAM_ATTR rightC2() { if (digitalRead(16) == digitalRead(17)) rightM.count = rightM.count + 1; else rightM.count = rightM.count - 1; }

long getTicks(Motor &m) { return m.count * m.encoderSign; }

// ---------- MOTORS ----------
void setMotor(Motor &m, float pwm) {          // -255 to 255, negative = backward
  int value = (int)(fabs(constrain(pwm, -255.0f, 255.0f)) + 0.5f);
  bool forward = (pwm * m.motorSign > 0);
  digitalWrite(m.in1, (value > 0 && forward) ? HIGH : LOW);
  digitalWrite(m.in2, (value > 0 && !forward) ? HIGH : LOW);
  ledcWrite(m.channel, value);
}

void setupMotor(Motor &m) {
  pinMode(m.in1, OUTPUT);
  pinMode(m.in2, OUTPUT);
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
  ledcSetup(m.channel, PWM_FREQUENCY, PWM_BITS);
  ledcAttachPin(m.en, m.channel);
  ledcWrite(m.channel, 0);
  pinMode(m.c1, INPUT_PULLUP);
  pinMode(m.c2, INPUT_PULLUP);
}

void setTarget(Motor &m, float rpm) {
  if (rpm * m.target <= 0) {                  // starting, stopping or changing direction
    m.integral = 0;
    m.lastGood = millis();
  }
  m.target = rpm;
  if (&m == &rightM && rpm != 0) rightDirection = (rpm > 0 ? 1 : -1) * m.encoderSign;
}

// One PID step for one wheel. Kd is 0, so there is no D part.
void controlWheel(Motor &m, float dt) {
  long ticks = getTicks(m);
  float newRpm = (ticks - m.lastTicks) / TICKS_PER_TURN / dt * 60.0f;
  m.lastTicks = ticks;
  m.rpm = 0.5f * m.rpm + 0.5f * newRpm;       // small filter, same as in the tuning program

  if (m.target == 0) { setMotor(m, 0); return; }

  float error = m.target - m.rpm;
  float newIntegral = m.integral + m.ki * error * dt;
  float pwm = m.kp * error + newIntegral;
  float low  = (m.target > 0) ? 0 : -255;     // never push against the wanted direction
  float high = (m.target > 0) ? 255 : 0;
  // Do not let the integral grow while the PWM is already at its limit
  if (!(pwm > high && error > 0) && !(pwm < low && error < 0)) m.integral = newIntegral;
  setMotor(m, constrain(pwm, low, high));

  bool turning = m.rpm * (m.target > 0 ? 1 : -1) > 2;
  if (turning || fabs(m.target) < 5) m.lastGood = millis();   // below 5 RPM there are too few ticks to judge
}

// ---------- LINES FROM THE PI ----------
void readLine() {
  float left, right;
  char extra;
  if (sscanf(line, "V %f %f %c", &left, &right, &extra) != 2) return;   // damaged line
  if (!isfinite(left) || !isfinite(right)) return;
  lastCommand = millis();
  if (left == 0 && right == 0) locked = false;
  if (locked) return;
  // Too fast: slow both wheels by the same part, so the robot keeps the same curve
  float fastest = max(fabs(left), fabs(right));
  float scale = (fastest > MAX_RPM) ? MAX_RPM / fastest : 1.0f;
  setTarget(leftM, left * scale);
  setTarget(rightM, right * scale);
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[min(lineLength, 31)] = 0;
      if (lineLength > 0 && lineLength < 31) readLine();
      lineLength = 0;
    } else {
      if (lineLength < 31) line[lineLength++] = c;     // a line that is too long is ignored
    }
  }
}

void safetyChecks() {
  if (millis() - lastCommand > COMMAND_TIMEOUT) {
    setTarget(leftM, 0);
    setTarget(rightM, 0);
  }
  bool leftStuck  = leftM.target != 0  && millis() - leftM.lastGood > STUCK_TIME;
  bool rightStuck = rightM.target != 0 && millis() - rightM.lastGood > STUCK_TIME;
  if (leftStuck || rightStuck) {
    setTarget(leftM, 0);
    setTarget(rightM, 0);
    locked = true;
    Serial.println(leftStuck ? "E,left wheel does not turn" : "E,right wheel does not turn");
  }
}

// ---------- MPU6050 ----------
bool writeImu(int address, int value) {
  Wire.beginTransmission(MPU);
  Wire.write(address);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool startImu() {
  return writeImu(0x6B, 1)                    // wake up, use the gyro clock
      && writeImu(0x1A, 3)                    // filter, about 42 Hz
      && writeImu(0x1B, 0x08);                // range 500 degrees per second
}

float readGyro() {                            // turn rate around the vertical axis, rad/s
  Wire.beginTransmission(MPU);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU, 2) != 2) return NAN;
  int high = Wire.read();
  int low = Wire.read();
  int16_t raw = (int16_t)((high << 8) | low);
  return raw / 65.5f * DEG_TO_RAD;
}

// The robot must stand still. A still gyro does not read exactly 0, so measure that value.
void findGyroZero() {
  while (true) {
    float sum = 0, lowest = 1000, highest = -1000;
    for (int i = 0; i < 200; i++) {
      float g = readGyro();
      if (isnan(g)) { imuOk = false; return; }
      sum += g;
      lowest = min(lowest, g);
      highest = max(highest, g);
      delay(5);
    }
    if (highest - lowest < 0.05f) { gyroZero = sum / 200; return; }   // about 3 degrees per second
    Serial.println("I,keep the robot still");
  }
}

float turnRate() {
  if (!imuOk) {
    if (millis() - lastImuTry < 1000) return NAN;      // try again once per second
    lastImuTry = millis();
    imuOk = startImu();
    return NAN;
  }
  float g = readGyro();                       // stays nan if the zero was never measured
  if (isnan(g)) { imuOk = false; lastImuTry = millis(); return NAN; }
  return g - gyroZero;
}

// ---------- ULTRASONIC ----------
// The echo pin is HIGH while the sound travels. An interrupt measures it, so the PID never waits.
void IRAM_ATTR echoChanged() {
  if (digitalRead(ECHO)) echoStart = micros();
  else if (echoStart != 0) { echoTime = micros() - echoStart; echoStart = 0; echoDone = true; }
}

void ultrasonic() {
  if (sonarWaiting && echoDone) {
    sonarWaiting = false;
    Serial.print("U,");
    if (echoTime > MAX_ECHO) Serial.println("-1");
    else Serial.println(echoTime * 0.0343f / 2, 1);    // sound goes there and back
  }
  if (millis() - lastPulse < SONAR_PERIOD) return;
  lastPulse = millis();
  if (sonarWaiting) Serial.println("U,-1");            // no answer to the last pulse
  sonarWaiting = true;
  if (digitalRead(ECHO)) return;                       // still busy with the last pulse
  echoStart = 0;
  echoDone = false;
  digitalWrite(TRIG, HIGH);                            // a 10 us pulse starts one measurement
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
}

// ---------- START ----------
void setup() {
  setupMotor(leftM);                                   // first of all: motors off
  setupMotor(rightM);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(leftM.c1), leftC1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(leftM.c2), leftC2, CHANGE);
  if (RIGHT_C2_WORKS) {
    attachInterrupt(digitalPinToInterrupt(rightM.c1), rightC1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(rightM.c2), rightC2, CHANGE);
  } else {
    attachInterrupt(digitalPinToInterrupt(rightM.c1), rightC1Only, CHANGE);
  }
  attachInterrupt(digitalPinToInterrupt(ECHO), echoChanged, CHANGE);
  Serial.setTxBufferSize(512);
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Wire.setTimeOut(5);                                  // ms, a broken wire must not delay the PID
  delay(200);
  imuOk = startImu();
  delay(100);
  if (imuOk) findGyroZero();
  if (!imuOk) Serial.println("E,MPU6050 does not answer");
  Serial.println("I,READY");
}

void loop() {
  static unsigned long last = micros();
  readSerial();
  safetyChecks();
  ultrasonic();

  unsigned long now = micros();
  if (now - last < LOOP_US) return;
  float dt = (now - last) / 1000000.0f;
  last = now;
  controlWheel(leftM, dt);
  controlWheel(rightM, dt);

  Serial.print("D,");  Serial.print(millis());
  Serial.print(",");   Serial.print(getTicks(leftM));
  Serial.print(",");   Serial.print(getTicks(rightM));
  Serial.print(",");   Serial.println(turnRate(), 4);
}
