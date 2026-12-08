#include <ESP32Servo.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

const bool ENABLE_STOP   = true;
const bool CALIBRATE_GRIP = true;

const int N = 5;
const int servoPin[N] = {18, 19, 21, 22, 23};
const int pressPin[N] = {34, 35, 32, 33, 39};
const char* name[N]   = {"index", "ring", "thumb", "middle", "pinky"};

const bool reverse[N] = {true, true, true, true, true};

const float STOP_FRAC    = 0.70;
const float RELEASE_FRAC = 0.40;
const int   MIN_PRESS    = 60;

const int LED_PIN  = 2;
const int BTN_PIN  = 0;
const int DEADBAND = 3;
const unsigned long LINK_TIMEOUT = 1000;

BluetoothSerial SerialBT;
Servo servo[N];
Preferences prefs;
int bend[N] = {0};
int curBend[N];
int heldBend[N];
bool blocked[N] = {false};
int restP[N], stopP[N], releaseP[N];
bool stopOn[N] = {false};
uint8_t frame[N + 1];
int got = -1;
unsigned long lastFrame = 0, lastPrint = 0;
int press[N];

int readAvg(int pin, int n = 8) {
  long s = 0;
  for (int i = 0; i < n; i++) s += analogRead(pin);
  return s / n;
}

void setBend(int i, int b) {
  b = constrain(b, 0, 180);
  servo[i].write(reverse[i] ? 180 - b : b);
  curBend[i] = b;
}

bool waitForGo(unsigned long timeoutMs = 0) {
  while (Serial.available()) Serial.read();
  unsigned long t0 = millis();
  bool go = false;
  while (!go) {
    digitalWrite(LED_PIN, (millis() / 500) % 2);
    if (digitalRead(BTN_PIN) == LOW) go = true;
    if (Serial.available()) { while (Serial.available()) Serial.read(); go = true; }
    if (!go && timeoutMs && millis() - t0 > timeoutMs) break;
    delay(10);
  }
  while (digitalRead(BTN_PIN) == LOW) delay(10);
  digitalWrite(LED_PIN, LOW);
  return go;
}

int restNoise[N];

int measurePress(int i) {
  int detect = restP[i] + max(MIN_PRESS, 3 * restNoise[i]);

  Serial.printf("  Press and HOLD now, as hard as the %s should grip (need > %d)...\n", name[i], detect);
  unsigned long t0 = millis(), lastShow = 0;
  bool seen = false;
  while (millis() - t0 < 10000) {
    int v = readAvg(pressPin[i]);
    digitalWrite(LED_PIN, (millis() / 150) % 2);
    if (millis() - lastShow > 300) { Serial.printf("    reading %d\n", v); lastShow = millis(); }
    if (v > detect) { seen = true; break; }
    delay(10);
  }
  if (!seen) { digitalWrite(LED_PIN, LOW); Serial.println("  No press detected."); return -1; }

  Serial.println("  Got it - keep holding...");
  digitalWrite(LED_PIN, HIGH);
  delay(1000);
  long sum = 0; int cnt = 0, low = 0;
  unsigned long t1 = millis();
  while (millis() - t1 < 2000) {
    int v = readAvg(pressPin[i]);
    sum += v; cnt++;
    if (v < detect) low++;
    delay(10);
  }
  digitalWrite(LED_PIN, LOW);
  if (low > cnt / 4) { Serial.println("  Pressure dropped while recording."); return -1; }
  return sum / cnt;
}

void saveGrip() {
  prefs.begin("gripcal", false);
  prefs.putBytes("rest", restP, sizeof(restP));
  prefs.putBytes("stop", stopP, sizeof(stopP));
  prefs.putBytes("rel",  releaseP, sizeof(releaseP));
  prefs.putBytes("on",   stopOn, sizeof(stopOn));
  prefs.end();
  Serial.println("Grip calibration saved to flash.");
}

bool loadGrip() {
  prefs.begin("gripcal", true);
  bool ok = prefs.getBytesLength("stop") == sizeof(stopP) && prefs.getBytesLength("on") == sizeof(stopOn);
  if (ok) {
    prefs.getBytes("rest", restP, sizeof(restP));
    prefs.getBytes("stop", stopP, sizeof(stopP));
    prefs.getBytes("rel",  releaseP, sizeof(releaseP));
    prefs.getBytes("on",   stopOn, sizeof(stopOn));
  }
  prefs.end();
  return ok;
}

void calibrateGrip() {
  Serial.println();
  Serial.println("=== GRIP CALIBRATION ===");
  Serial.println("Don't touch any sensor. Press BOOT (or Enter) to start (15 s, else skipped)...");
  if (!waitForGo(15000)) {
    Serial.println("No button pressed - grip calibration SKIPPED, grip stop is off.\n");
    return;
  }
  for (int i = 0; i < N; i++) {
    int lo = 4095, hi = 0; long s = 0;
    for (int k = 0; k < 50; k++) { int v = readAvg(pressPin[i]); s += v; lo = min(lo, v); hi = max(hi, v); delay(10); }
    restP[i] = s / 50; restNoise[i] = hi - lo;
    Serial.printf("  %s rest=%d (noise %d)\n", name[i], restP[i], restNoise[i]);
  }

  for (int i = 0; i < N; i++) {
    stopOn[i] = false;
    for (int attempt = 1; attempt <= 3 && !stopOn[i]; attempt++) {
      Serial.printf("\n[%d/%d] %s sensor (try %d/3). Put your thumb on it, then press BOOT (or Enter)...\n",
                    i + 1, N, name[i], attempt);
      waitForGo();
      int pressed = measurePress(i);
      if (pressed < 0) { Serial.println("  -> Let's try that again."); continue; }

      int range = pressed - restP[i];
      stopP[i]    = restP[i] + STOP_FRAC * range;
      releaseP[i] = restP[i] + RELEASE_FRAC * range;
      stopOn[i]   = true;
      Serial.printf("  %s: rest=%d press=%d -> stop at %d, release at %d  OK. You can let go.\n",
                    name[i], restP[i], pressed, stopP[i], releaseP[i]);
    }
    if (!stopOn[i])
      Serial.printf("  %s: no valid press after 3 tries - stop DISABLED for this finger (check wiring/resistor)\n", name[i]);
  }
  Serial.println("\n=== CALIBRATION DONE ===\n");
  saveGrip();
}

void updateFingers() {
  for (int i = 0; i < N; i++) {
    press[i] = readAvg(pressPin[i]);

    if (ENABLE_STOP && stopOn[i]) {
      if (!blocked[i] && press[i] >= stopP[i]) { blocked[i] = true;  heldBend[i] = curBend[i]; }
      else if (blocked[i] && press[i] < releaseP[i]) blocked[i] = false;
    }

    int target = bend[i];
    if (blocked[i] && target > heldBend[i]) target = heldBend[i];

    if (abs(target - curBend[i]) >= DEADBAND || target == 0 || target == 180) {
      if (target != curBend[i]) setBend(i, target);
    }
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);

  SerialBT.begin("FlexHand");
  Serial.println("Bluetooth started as FlexHand.");

  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < N; i++) {
    servo[i].setPeriodHertz(50);
    servo[i].attach(servoPin[i], 500, 2400);
    setBend(i, 0);
  }

  if (CALIBRATE_GRIP) {
    if (loadGrip()) {
      for (int i = 0; i < N; i++)
        Serial.printf("  %s: stop at %d, release at %d %s\n", name[i], stopP[i], releaseP[i],
                      stopOn[i] ? "" : "(disabled)");
      Serial.println("Loaded grip calibration from flash. Press BOOT (or Enter) within 5 s to redo it...");
      if (waitForGo(5000)) calibrateGrip();
      else Serial.println("Using saved grip calibration.");
    } else {
      Serial.println("No saved grip calibration yet.");
      calibrateGrip();
    }
  } else Serial.println("Grip calibration skipped - stop disabled.");

  while (SerialBT.available()) SerialBT.read();
  Serial.println("Running. Waiting for / following FlexGlove...");
}

void loop() {
  while (SerialBT.available()) {
    int c = SerialBT.read();
    if (c == 0xFF) { got = 0; continue; }
    if (got < 0) continue;
    frame[got++] = c;
    if (got == N + 1) {
      got = -1;
      bool ok = true;
      int sum = 0;
      for (int i = 0; i < N; i++) {
        if (frame[i] > 180) ok = false;
        sum += frame[i];
      }
      if (ok && frame[N] == sum % 251) {
        for (int i = 0; i < N; i++) bend[i] = frame[i];
        lastFrame = millis();
      }
    }
  }

  updateFingers();

  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    bool live = lastFrame && millis() - lastFrame < LINK_TIMEOUT;
    Serial.printf("BT:%s ", live ? "ok  " : "lost");
    for (int i = 0; i < N; i++)
      Serial.printf("%s:%3d%s p%4d  ", name[i], curBend[i], blocked[i] ? "*" : " ", press[i]);
    Serial.println();
  }
  delay(2);
}
