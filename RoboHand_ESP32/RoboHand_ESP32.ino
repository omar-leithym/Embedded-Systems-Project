// RoboHand - flex-sensor glove controls a robotic hand (ESP32)
// Based on the Arduino "Flex Sensor controlled Robo Hand" by Viral Science
// (https://www.youtube.com/watch?v=Fvg-v8FPcjg)
//
// Each glove finger has a flex sensor. The ESP32 reads it, smooths it, turns it
// into a "closure" value (0 = open, 1 = fist) and moves that finger's servo.
//
// Optional fingertip pressure sensors (FSRs): when a robot fingertip presses on
// something, that finger stops closing so it doesn't crush the object.
// Turn on with USE_PRESURE once the FSRs are wired.
//
// Required library: "ESP32Servo" by Kevin Harrington (Arduino Library Manager)
// Serial Monitor: 115200 baud.

#include <ESP32Servo.h>

const int NUM_FINGERS = 5;
const char* FINGER_NAMES[NUM_FINGERS] = {"Thumb", "Index", "Middle", "Ring", "Pinky"};

// ---------------- Pins ----------------
const int FLEX_PINS[NUM_FINGERS]     = {36, 39, 34, 35, 32};  // ADC1
const int PRESSURE_PINS[NUM_FINGERS] = {33, 25, 26, 27, 14};  // 25/26/27/14 are ADC2: no WiFi!
const int SERVO_PINS[NUM_FINGERS]    = {18, 19, 21, 22, 23};

// ---------------- Finger on/off ----------------
// Ring flex sensor is not working yet, so the ring servo is held open.
// To make the robot ring finger copy the middle finger instead, set Ring to true
// AND change its FLEX_PINS entry to 34 and its calibration to the Middle values.
const bool FINGER_ENABLED[NUM_FINGERS] = {true, true, true, false, true};

// ---------------- Flex calibration ----------------
// From two FlexMotionTest runs (2026-11-28). With this wiring the reading goes UP
// when a finger bends. OPEN is set a little ABOVE the measured open value so the
// servo doesn't twitch while the hand is relaxed. CLOSED is set a little below the
// measured fist value so a normal fist reaches the fully closed position.
//                                 Thumb  Index  Middle  Ring  Pinky
// (OPEN raised again on 2026-11-28 because fingers twitched while the hand was idle.)
int FLEX_OPEN[NUM_FINGERS]   =   { 2950,  3150,  3320,  3050, 3990 };
int FLEX_CLOSED[NUM_FINGERS] =   { 3250,  3320,  3420,  3070, 4080 };
// Notes from the test:
//  * Middle: only ~100-200 counts of change and the open value moved 160 between
//    runs, so it will be the least precise finger. Check the sensor sits flat on
//    the glove and is taped down over the knuckle.
//  * Pinky: reads 4095 (the ADC maximum) as soon as it bends, so it acts almost
//    like on/off. A smaller resistor on that sensor would give it more range.
//  * Readings peak right after closing then sag ~10% while holding a fist
//    (normal for flex sensors). CLOSED values are set for the sagged value.

// ---------------- Servo calibration ----------------
// Angle for an open and a fully closed robot finger. Start with a small range
// (e.g. 0 -> 90), watch the finger, then widen it until the finger closes fully
// WITHOUT the string going tight against the end stop. Swap the two values for a
// servo that is mounted mirrored (moves the wrong way).
// Find the real values with ServoTest.ino. 0 and 180 are avoided on purpose: many
// SG90s hit their internal end stop there and buzz constantly.
//                                 Thumb  Index  Middle  Ring  Pinky
int SERVO_OPEN[NUM_FINGERS]   =  {   10,    10,    10,   10,    10 };
int SERVO_CLOSED[NUM_FINGERS] =  {  170,   170,   170,  170,   170 };

// ---------------- Pressure (FSR) settings ----------------
const bool USE_PRESSURE = false;  // keep false until FSRs are wired (floating pins give random values)
// Hysteresis: start "touching" above ON, stop only below OFF. This stops a noisy
// reading from flicking the finger closed. Tune with the printed FSR values.
int PRESSURE_ON[NUM_FINGERS]  = {1500, 1500, 1500, 1500, 1500};
int PRESSURE_OFF[NUM_FINGERS] = {1200, 1200, 1200, 1200, 1200};

// ---------------- Behaviour tuning ----------------
const int   LOOP_PERIOD_MS   = 20;    // 50 Hz control loop
// --- Sensitivity (raise MOVE_THRESHOLD / lower FLEX_SMOOTHING if fingers still twitch) ---
const float FLEX_SMOOTHING   = 0.15;  // 0..1, lower = smoother but slower (was 0.3)
const float MOVE_THRESHOLD   = 0.08;  // ignore changes smaller than 8% of the finger's travel
const float PRESS_SMOOTHING  = 0.5;
const float MAX_STEP         = 0.05;  // max closure change per loop (full close in ~0.4 s)
const int   SERVO_DEADBAND   = 4;     // degrees; ignore tiny changes so servos don't jitter
// Silence idle servos: when a finger has rested fully OPEN this long, its servo
// signal is switched off (no humming; the elastic keeps the finger open). It
// switches back on as soon as the finger needs to move. 0 = never release.
const int   IDLE_RELEASE_MS  = 1000;
const int   PRINT_PERIOD_MS  = 100;   // status line 10x per second
const bool  PRINT_STATUS     = true;

// ---------------- State ----------------
Servo servos[NUM_FINGERS];
float smoothedFlex[NUM_FINGERS];
float smoothedPress[NUM_FINGERS];
float closure[NUM_FINGERS];        // current commanded closure, 0 = open, 1 = fist
int   lastWrittenAngle[NUM_FINGERS];
bool  touching[NUM_FINGERS];
unsigned long openSince[NUM_FINGERS];  // when the finger last became fully open
bool  moving[NUM_FINGERS];             // dead zone state: following the glove or resting

void attachServo(int i) {
  servos[i].setPeriodHertz(50);
  servos[i].attach(SERVO_PINS[i], 500, 2400);  // SG90 / MG90S pulse range in us
}

// Spike-rejecting read: take 9 samples, sort them, throw away the 2 lowest and
// 2 highest, and average the middle 5. Short spikes (e.g. from servo motors
// switching on) are discarded instead of being averaged in.
int readAveraged(int pin) {
  const int N = 9, TRIM = 2;
  int s[N];
  for (int k = 0; k < N; k++) s[k] = analogRead(pin);
  for (int a = 1; a < N; a++) {           // insertion sort (tiny array)
    int v = s[a], b = a - 1;
    while (b >= 0 && s[b] > v) { s[b + 1] = s[b]; b--; }
    s[b + 1] = v;
  }
  long sum = 0;
  for (int k = TRIM; k < N - TRIM; k++) sum += s[k];
  return sum / (N - 2 * TRIM);
}

// Flex reading -> closure 0..1. Works whichever way the reading moves.
float flexToClosure(int i, float flex) {
  float range = FLEX_CLOSED[i] - FLEX_OPEN[i];
  if (fabs(range) < 1.0) return 0.0;  // bad calibration: avoid divide by zero
  return constrain((flex - FLEX_OPEN[i]) / range, 0.0f, 1.0f);
}

int closureToAngle(int i, float c) {
  return round(SERVO_OPEN[i] + c * (SERVO_CLOSED[i] - SERVO_OPEN[i]));
}

void writeServo(int i, bool force) {
  int angle = closureToAngle(i, closure[i]);

  // Idle release: switch the signal off while the finger rests fully open.
  if (closure[i] <= 0.0f) {
    if (openSince[i] == 0) openSince[i] = millis();
    if (IDLE_RELEASE_MS > 0 && !force && servos[i].attached() &&
        angle == lastWrittenAngle[i] && millis() - openSince[i] >= (unsigned long)IDLE_RELEASE_MS) {
      servos[i].detach();
      return;
    }
    if (!servos[i].attached() && !force) return;  // stay silent while open
  } else {
    openSince[i] = 0;
    if (!servos[i].attached()) {
      if (closure[i] < 0.05f) return;  // ignore sensor noise; wake only on a real bend
      attachServo(i);
      force = true;
    }
  }

  bool atEnd = (angle == SERVO_OPEN[i] || angle == SERVO_CLOSED[i]);
  if (force || abs(angle - lastWrittenAngle[i]) >= SERVO_DEADBAND ||
      (atEnd && angle != lastWrittenAngle[i])) {
    servos[i].write(angle);
    lastWrittenAngle[i] = angle;
  }
}

void updatePressure(int i) {
  if (!USE_PRESSURE) { touching[i] = false; return; }
  int raw = readAveraged(PRESSURE_PINS[i]);
  smoothedPress[i] = PRESS_SMOOTHING * raw + (1.0 - PRESS_SMOOTHING) * smoothedPress[i];
  if (!touching[i] && smoothedPress[i] > PRESSURE_ON[i])  touching[i] = true;
  if ( touching[i] && smoothedPress[i] < PRESSURE_OFF[i]) touching[i] = false;
}

void updateFinger(int i) {
  if (!FINGER_ENABLED[i]) {
    closure[i] = 0.0;  // hold disabled fingers open
    writeServo(i, false);
    return;
  }

  // 1. Read and smooth the flex sensor
  int raw = readAveraged(FLEX_PINS[i]);
  smoothedFlex[i] = FLEX_SMOOTHING * raw + (1.0 - FLEX_SMOOTHING) * smoothedFlex[i];
  float target = flexToClosure(i, smoothedFlex[i]);

  // Dead zone: while a finger is resting, small wobbles are ignored. It only starts
  // moving for a change bigger than MOVE_THRESHOLD (or to reach fully open/closed),
  // then follows the glove until it catches up and rests again.
  float error = fabs(target - closure[i]);
  bool toEnd = (target <= 0.0f || target >= 1.0f) && error > 0.0f;
  if (!moving[i] && (error >= MOVE_THRESHOLD || toEnd)) moving[i] = true;
  if (moving[i] && error < 0.01f) moving[i] = false;
  if (!moving[i]) target = closure[i];

  // 2. Pressure: while touching, the finger may open but not close further
  updatePressure(i);
  if (touching[i] && target > closure[i]) target = closure[i];

  // 3. Rate limit so fingers move smoothly and never snap shut
  float delta = constrain(target - closure[i], -MAX_STEP, MAX_STEP);
  closure[i] += delta;

  // 4. Drive the servo
  writeServo(i, false);
}

void printStatus() {
  // Format per finger:  Name flex>angle   (* = touching, "off" = disabled)
  for (int i = 0; i < NUM_FINGERS; i++) {
    Serial.print(FINGER_NAMES[i]);
    Serial.print(" ");
    if (!FINGER_ENABLED[i]) {
      Serial.print("off");
    } else {
      Serial.print((int)smoothedFlex[i]);
      Serial.print(">");
      Serial.print(lastWrittenAngle[i]);
      if (!servos[i].attached()) Serial.print("z");  // z = released (silent)
      if (USE_PRESSURE) { Serial.print(" p"); Serial.print((int)smoothedPress[i]); }
      if (touching[i]) Serial.print("*");
    }
    Serial.print(i < NUM_FINGERS - 1 ? " | " : "\n");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);        // 0-4095
  analogSetAttenuation(ADC_11db);  // full 0-3.3 V range

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (int i = 0; i < NUM_FINGERS; i++) {
    pinMode(FLEX_PINS[i], INPUT);
    pinMode(PRESSURE_PINS[i], INPUT);
    smoothedFlex[i]  = readAveraged(FLEX_PINS[i]);
    smoothedPress[i] = USE_PRESSURE ? readAveraged(PRESSURE_PINS[i]) : 0;
    touching[i] = false;
    closure[i] = 0.0;  // start open; the rate limit then moves gently to the glove position
    openSince[i] = 0;
    moving[i] = false;
  }

  // Start servos one at a time so their combined current spike doesn't brown out the ESP32.
  for (int i = 0; i < NUM_FINGERS; i++) {
    attachServo(i);
    writeServo(i, true);
    delay(300);
  }

  Serial.println("RoboHand ready");
}

void loop() {
  static unsigned long lastLoop = 0, lastPrint = 0;
  unsigned long now = millis();
  if (now - lastLoop < LOOP_PERIOD_MS) return;
  lastLoop = now;

  for (int i = 0; i < NUM_FINGERS; i++) updateFinger(i);

  if (PRINT_STATUS && now - lastPrint >= PRINT_PERIOD_MS) {
    lastPrint = now;
    printStatus();
  }
}
