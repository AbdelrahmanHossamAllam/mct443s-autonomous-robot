/*
  Motor PID tuning for 2 DC motors with encoders
  Board: ESP32 (38 pins)   Driver: L298N   Motors: JGA25-370, 12 V

  WHEELS MUST BE IN THE AIR. Serial Monitor speed: 115200.

  Send one character:
    1 = check motor and encoder directions
    2 = measure encoder ticks per wheel turn (turn the wheels by hand)
    3 = AUTO TUNE: measure both motors and calculate their PID values
    4 = run both motors at the same RPM with PID (10 seconds)
    5 = run both motors with the same PWM, without PID (to see the difference)
    6 = show the distance measured by the ultrasonic
    + = target RPM up by 10        - = target RPM down by 10
    0 = STOP
*/

// ---------- VALUES YOU MAY CHANGE ----------
float TICKS_PER_TURN = 1557.0;     // measured with test 2 (left 1554.0, right 1559.6)

const int LEFT_MOTOR_SIGN    = 1;  // change to -1 if the wheel turns backward in test 1
const int RIGHT_MOTOR_SIGN   = 1;
const int LEFT_ENCODER_SIGN  = -1;  // change to -1 if the ticks are negative in test 1
const int RIGHT_ENCODER_SIGN = 1;

// Copy the 2 lines printed by test 3 over these 2 lines.
// Order: Kp, Ki, Kd, start PWM
float LEFT_PID[4]  = {0.988, 13.135, 0.000, 0.0};   // measured 2026-12-24
float RIGHT_PID[4] = {1.318, 15.492, 0.000, 0.0};

float targetRpm = 100;             // wheel speed used by test 4
// -------------------------------------------

const int PWM_FREQUENCY = 1000;    // Hz
const int PWM_BITS = 8;            // PWM goes from 0 to 255
const int PWM_LOW  = 110;          // the two PWM levels used by auto tune
const int PWM_HIGH = 200;
const unsigned long LOOP_US = 20000;   // PID runs every 20 ms (50 times per second)
const float RESPONSE_TIME = 0.15;      // s, wanted reaction time. Bigger = softer
const int TRIG = 23, ECHO = 34;        // ultrasonic pins

struct Motor {
  const char *name;
  int en, in1, in2;                // L298N pins
  int c1, c2;                      // encoder pins
  int motorSign, encoderSign;
  float *pid;                      // Kp, Ki, Kd, start PWM
  volatile long count;             // raw encoder ticks
  long lastTicks;
  float rpm, lastRpm, integral;
};

//                name    EN  IN1 IN2 C1  C2
Motor leftM  = {"LEFT",  25, 26, 27, 18, 19, LEFT_MOTOR_SIGN,  LEFT_ENCODER_SIGN,  LEFT_PID,  0, 0, 0, 0, 0};
Motor rightM = {"RIGHT", 13, 32, 33, 16, 17, RIGHT_MOTOR_SIGN, RIGHT_ENCODER_SIGN, RIGHT_PID, 0, 0, 0, 0, 0};

// ---------- ENCODERS: every change of C1 or C2 is one tick ----------
void IRAM_ATTR leftC1()  { if (digitalRead(18) != digitalRead(19)) leftM.count = leftM.count + 1;  else leftM.count = leftM.count - 1; }
void IRAM_ATTR leftC2()  { if (digitalRead(18) == digitalRead(19)) leftM.count = leftM.count + 1;  else leftM.count = leftM.count - 1; }
void IRAM_ATTR rightC1() { if (digitalRead(16) != digitalRead(17)) rightM.count = rightM.count + 1; else rightM.count = rightM.count - 1; }
void IRAM_ATTR rightC2() { if (digitalRead(16) == digitalRead(17)) rightM.count = rightM.count + 1; else rightM.count = rightM.count - 1; }

long getTicks(Motor &m) { return m.count * m.encoderSign; }

// ---------- MOTORS ----------
void setMotor(Motor &m, float pwm) {          // pwm: 0 to 255, always forward
  int value = (int)(constrain(pwm, 0.0f, 255.0f) + 0.5f);
  bool forward = (m.motorSign > 0);
  digitalWrite(m.in1, (value > 0 && forward) ? HIGH : LOW);
  digitalWrite(m.in2, (value > 0 && !forward) ? HIGH : LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.en, value);
#else
  ledcWrite(&m == &leftM ? 0 : 1, value);
#endif
}

void stopMotors() {
  setMotor(leftM, 0);
  setMotor(rightM, 0);
}

void setupMotor(Motor &m) {
  pinMode(m.in1, OUTPUT);
  pinMode(m.in2, OUTPUT);
  digitalWrite(m.in1, LOW);
  digitalWrite(m.in2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(m.en, PWM_FREQUENCY, PWM_BITS);
#else
  int channel = (&m == &leftM) ? 0 : 1;
  ledcSetup(channel, PWM_FREQUENCY, PWM_BITS);
  ledcAttachPin(m.en, channel);
#endif
  pinMode(m.c1, INPUT_PULLUP);
  pinMode(m.c2, INPUT_PULLUP);
}

// ---------- SMALL HELPERS ----------
bool stopPressed() {
  while (Serial.available()) {
    if (Serial.read() == '0') return true;
  }
  return false;
}

// Waits. Returns false if the user sent 0.
bool waitMs(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (stopPressed()) return false;
    delay(1);
  }
  return true;
}

// Average RPM during the next ms milliseconds. Sets ok to false if the user sent 0.
float measureRpm(Motor &m, unsigned long ms, bool &ok) {
  long ticks = getTicks(m);
  unsigned long start = micros();
  if (!waitMs(ms)) ok = false;
  float seconds = (micros() - start) / 1000000.0f;
  return (getTicks(m) - ticks) / TICKS_PER_TURN / seconds * 60.0f;
}

void printMenu() {
  Serial.println();
  Serial.println("1=directions  2=ticks per turn  3=AUTO TUNE  4=run with PID  5=run without PID  6=ultrasonic");
  Serial.print("+/- = change target RPM (now ");
  Serial.print(targetRpm, 0);
  Serial.println(")   0=STOP");
}

// ---------- TEST 1 ----------
void testDirections() {
  Motor *motors[2] = {&leftM, &rightM};
  for (int i = 0; i < 2; i++) {
    Motor &m = *motors[i];
    Serial.print(m.name);
    Serial.println(" wheel: it must turn FORWARD now");
    long before = getTicks(m);
    setMotor(m, 150);
    bool ok = waitMs(2000);
    setMotor(m, 0);
    if (!ok) { Serial.println("Stopped."); return; }
    waitMs(700);
    long ticks = getTicks(m) - before;
    Serial.print("  ticks = ");
    Serial.print(ticks);
    if (ticks > 200) Serial.println("  -> encoder OK");
    else if (ticks < -200) Serial.println("  -> negative. First correct the wheel direction, then the encoder sign");
    else Serial.println("  -> PROBLEM: almost no ticks. Check encoder VCC, GND, C1 and C2");
  }
}

// ---------- TEST 2 ----------
void testTicksPerTurn() {
  Serial.println("Turn each wheel FORWARD by hand exactly 10 full turns. Then send 0.");
  long left = getTicks(leftM), right = getTicks(rightM);
  while (waitMs(1000)) {
    Serial.print("LEFT ticks/10 = ");
    Serial.print((getTicks(leftM) - left) / 10.0f, 1);
    Serial.print("   RIGHT ticks/10 = ");
    Serial.println((getTicks(rightM) - right) / 10.0f, 1);
  }
  Serial.println("Write the last value in TICKS_PER_TURN.");
}

// ---------- TEST 3: AUTO TUNE ----------
// Measures one motor and calculates its PID values. Returns false if something is wrong.
bool tuneMotor(Motor &m, float &maxRpm) {
  const int REPEATS = 3;
  const float STEP_TIME = 0.6;                // s
  float lowSum = 0, highSum = 0, delaySum = 0;
  bool ok = true;
  Serial.print("Measuring ");
  Serial.print(m.name);
  Serial.println(" motor, about 12 seconds ...");

  for (int i = 0; i < REPEATS && ok; i++) {
    // steady speed at the low PWM
    setMotor(m, PWM_LOW);
    if (!waitMs(1200)) ok = false;
    float low = measureRpm(m, 800, ok);

    // jump to the high PWM and count the ticks while the motor speeds up
    long before = getTicks(m);
    unsigned long start = micros();
    setMotor(m, PWM_HIGH);
    if (!waitMs((unsigned long)(STEP_TIME * 1000))) ok = false;
    float seconds = (micros() - start) / 1000000.0f;
    float turns = (getTicks(m) - before) / TICKS_PER_TURN;

    // steady speed at the high PWM
    float high = measureRpm(m, 800, ok);
    if (!ok) break;
    if (low < 5 || high - low < 10) {
      setMotor(m, 0);
      Serial.print("  PROBLEM: RPM at low PWM = ");
      Serial.print(low);
      Serial.print(", RPM at high PWM = ");
      Serial.println(high);
      Serial.println("  Run test 1 again. Check the battery, the encoder wires and the signs.");
      return false;
    }
    // An instant motor would make high * seconds. The missing part gives the reaction time.
    float missingTurns = high / 60.0f * seconds - turns;
    delaySum += missingTurns / ((high - low) / 60.0f);
    lowSum += low;
    highSum += high;
  }

  if (ok) {
    setMotor(m, 255);
    ok = waitMs(800);
    maxRpm = measureRpm(m, 500, ok);
  }
  setMotor(m, 0);
  if (!ok) { Serial.println("Stopped."); return false; }

  float low = lowSum / REPEATS, high = highSum / REPEATS;
  float gain = (high - low) / (PWM_HIGH - PWM_LOW);                 // RPM per PWM step
  float tau = constrain(delaySum / REPEATS, 0.02f, 0.5f);           // motor reaction time, s
  float wanted = max(tau, RESPONSE_TIME);

  m.pid[0] = tau / (gain * wanted);                                 // Kp
  m.pid[1] = 1.0f / (gain * wanted);                                // Ki
  m.pid[2] = 0;                                                     // Kd
  m.pid[3] = constrain(PWM_LOW - low / gain, 0.0f, 100.0f);         // start PWM

  Serial.print("  RPM at PWM ");  Serial.print(PWM_LOW);   Serial.print(" = "); Serial.println(low, 1);
  Serial.print("  RPM at PWM ");  Serial.print(PWM_HIGH);  Serial.print(" = "); Serial.println(high, 1);
  Serial.print("  Maximum RPM = ");      Serial.println(maxRpm, 1);
  Serial.print("  Gain (RPM per PWM) = "); Serial.println(gain, 3);
  Serial.print("  Reaction time (s) = "); Serial.println(tau, 3);
  return true;
}

void printPid(const char *name, float *pid) {
  Serial.print("float ");
  Serial.print(name);
  Serial.print("[4] = {");
  Serial.print(pid[0], 3); Serial.print(", ");
  Serial.print(pid[1], 3); Serial.print(", ");
  Serial.print(pid[2], 3); Serial.print(", ");
  Serial.print(pid[3], 1); Serial.println("};");
}

void autoTune() {
  float leftMax = 0, rightMax = 0;
  if (!tuneMotor(leftM, leftMax)) return;
  if (!waitMs(500)) { Serial.println("Stopped."); return; }
  if (!tuneMotor(rightM, rightMax)) return;
  Serial.println();
  Serial.println("===== COPY THESE 2 LINES INTO THE CODE =====");
  printPid("LEFT_PID", LEFT_PID);
  printPid("RIGHT_PID", RIGHT_PID);
  Serial.println("============================================");
  Serial.print("Highest safe target for BOTH motors = ");
  Serial.print(0.85f * min(leftMax, rightMax), 0);
  Serial.println(" RPM");
  Serial.println("The values are already active until reset. Send 4 to test them.");
}

// ---------- PID ----------
void resetPid(Motor &m) {
  m.lastTicks = getTicks(m);
  m.rpm = 0;
  m.lastRpm = 0;
  m.integral = 0;
}

void updateRpm(Motor &m, float dt) {
  long ticks = getTicks(m);
  float newRpm = (ticks - m.lastTicks) / TICKS_PER_TURN / dt * 60.0f;
  m.lastTicks = ticks;
  m.lastRpm = m.rpm;
  m.rpm = 0.5f * m.rpm + 0.5f * newRpm;       // small filter
}

float pidStep(Motor &m, float target, float dt) {
  float error = target - m.rpm;
  float newIntegral = m.integral + m.pid[1] * error * dt;
  float change = (m.rpm - m.lastRpm) / dt;
  float pwm = m.pid[3] + m.pid[0] * error + newIntegral - m.pid[2] * change;
  // Do not let the integral grow while the PWM is already at its limit
  bool stuckHigh = (pwm > 255 && error > 0);
  bool stuckLow  = (pwm < 0 && error < 0);
  if (!stuckHigh && !stuckLow) m.integral = newIntegral;
  return constrain(pwm, 0.0f, 255.0f);
}

// ---------- TESTS 4 AND 5 ----------
void runBoth(bool usePid) {
  if (usePid && (LEFT_PID[1] <= 0 || RIGHT_PID[1] <= 0)) {
    Serial.println("There are no PID values yet. Send 3 first.");
    return;
  }
  const float RUN_TIME = 10, SETTLE_TIME = 3;   // s
  float leftSum = 0, rightSum = 0, leftPeak = 0, rightPeak = 0;
  float leftPwm = 150, rightPwm = 150;
  int samples = 0, loops = 0;
  bool finished = true;

  stopMotors();
  if (!waitMs(1500)) { Serial.println("Stopped."); return; }   // start from standstill
  resetPid(leftM);
  resetPid(rightM);
  if (!usePid) { setMotor(leftM, 150); setMotor(rightM, 150); }
  unsigned long start = micros(), last = start;

  while (micros() - start < RUN_TIME * 1000000.0f) {
    if (stopPressed()) { finished = false; break; }
    unsigned long now = micros();
    if (now - last < LOOP_US) continue;
    float dt = (now - last) / 1000000.0f;
    last = now;
    float t = (now - start) / 1000000.0f;

    updateRpm(leftM, dt);
    updateRpm(rightM, dt);
    if (usePid) {
      leftPwm = pidStep(leftM, targetRpm, dt);
      rightPwm = pidStep(rightM, targetRpm, dt);
      setMotor(leftM, leftPwm);
      setMotor(rightM, rightPwm);
    }

    // Safety: after 1 second both encoders must count forward
    if (t > 1.0f && (leftM.rpm < 2 || rightM.rpm < 2)) {
      stopMotors();
      Serial.println("STOPPED: a wheel is not turning, or its encoder counts wrong. Run test 1.");
      return;
    }

    leftPeak = max(leftPeak, leftM.rpm);
    rightPeak = max(rightPeak, rightM.rpm);
    if (t > SETTLE_TIME) { leftSum += leftM.rpm; rightSum += rightM.rpm; samples++; }
    if (++loops % 5 == 0) {                     // print 10 times per second
      if (usePid) { Serial.print("Target:"); Serial.print(targetRpm, 0); Serial.print(","); }
      Serial.print("Left:");   Serial.print(leftM.rpm, 1);
      Serial.print(",Right:"); Serial.println(rightM.rpm, 1);
    }
  }
  stopMotors();
  if (!finished || samples == 0) { Serial.println("Stopped."); return; }

  float left = leftSum / samples, right = rightSum / samples;
  Serial.println("----- RESULT -----");
  Serial.print("Average LEFT = ");   Serial.print(left, 1);  Serial.print(" RPM, highest = "); Serial.println(leftPeak, 1);
  Serial.print("Average RIGHT = ");  Serial.print(right, 1); Serial.print(" RPM, highest = "); Serial.println(rightPeak, 1);
  Serial.print("Difference = ");     Serial.print(fabs(left - right), 1); Serial.println(" RPM");
  if (usePid) {
    Serial.print("Last PWM: LEFT ");  Serial.print(leftPwm, 0);
    Serial.print(", RIGHT ");         Serial.println(rightPwm, 0);
    bool good = fabs(left - targetRpm) < 0.03f * targetRpm && fabs(right - targetRpm) < 0.03f * targetRpm;
    if (good) Serial.println("PASS: both motors are within 3% of the target");
    else if (leftPwm > 250 || rightPwm > 250) Serial.println("NOT YET: a motor is at full power. Use a lower target RPM");
    else Serial.println("NOT YET: see the guide");
  }
}

// ---------- TEST 6: ULTRASONIC ----------
void testUltrasonic() {
  Serial.println("Distance in cm. Send 0 to finish.");
  while (waitMs(200)) {
    digitalWrite(TRIG, HIGH);                   // a 10 us pulse starts one measurement
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);
    unsigned long echo = pulseIn(ECHO, HIGH, 25000);   // us, 0 = no echo within about 4 m
    if (echo == 0) Serial.println("no echo");
    else Serial.println(echo * 0.0343f / 2, 1);        // sound goes there and back
  }
}

// ---------- START ----------
void setup() {
  setupMotor(leftM);
  setupMotor(rightM);
  stopMotors();
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(leftM.c1), leftC1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(leftM.c2), leftC2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rightM.c1), rightC1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(rightM.c2), rightC2, CHANGE);
  Serial.begin(115200);
  delay(500);
  Serial.println("\nMotor PID tuning. WHEELS MUST BE IN THE AIR.");
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '1') testDirections();
  else if (c == '2') testTicksPerTurn();
  else if (c == '3') autoTune();
  else if (c == '4') runBoth(true);
  else if (c == '5') runBoth(false);
  else if (c == '6') testUltrasonic();
  else if (c == '+') targetRpm = min(targetRpm + 10, 200.0f);
  else if (c == '-') targetRpm = max(targetRpm - 10, 30.0f);
  else if (c != '0') return;                    // ignore Enter and other characters
  stopMotors();
  printMenu();
}
