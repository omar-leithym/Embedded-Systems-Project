#include <BluetoothSerial.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

const bool PRINT_LIVE = true;

const bool FORCE_CAL = false;

const int N = 5;
const int flexPin[N]  = {33, 35, 32, 34, 36};
const char* name[N]   = {"index", "ring", "thumb", "middle", "pinky"};
const char* HAND_NAME = "FlexHand";

const int LED_PIN  = 2;
const int BTN_PIN = 0;

int flatVal[N] = {2280, 2083, 2552, 2200, 2200};
int bentVal[N] = { 300,  650,  850,  600,  600};

const int   MIN_RANGE   = 400;
const float SMOOTH      = 0.15;
const float FLAT_MARGIN = 0.20;

BluetoothSerial SerialBT;
Preferences prefs;
float filt[N];

int readAvg(int pin, int n = 8) {
  long s = 0;
  for (int i = 0; i < n; i++) s += analogRead(pin);
  return s / n;
}

void measureAll(int out[N], int ms, bool blinkFast) {
  long sum[N] = {0};
  int samples = ms / 20;
  for (int k = 0; k < samples; k++) {
    if (blinkFast) digitalWrite(LED_PIN, (k / 5) % 2);
    for (int i = 0; i < N; i++) sum[i] += readAvg(flexPin[i]);
    delay(20);
  }
  for (int i = 0; i < N; i++) out[i] = sum[i] / samples;
}

void calibrateFull() {
  int openV[N], fistV[N];

  Serial.println("CALIBRATION 1/2: hold hand OPEN and still (LED solid)");
  digitalWrite(LED_PIN, HIGH);
  delay(1500);
  measureAll(openV, 2000, false);

  Serial.println("CALIBRATION 2/2: make a tight FIST and hold (LED fast blink)");
  int dummy[N];
  measureAll(dummy, 2000, true);
  measureAll(fistV, 2000, true);
  digitalWrite(LED_PIN, LOW);

  for (int i = 0; i < N; i++) {
    if (openV[i] - fistV[i] >= MIN_RANGE) {
      flatVal[i] = openV[i];
      bentVal[i] = fistV[i];
      Serial.printf("%s: open=%d fist=%d  OK\n", name[i], openV[i], fistV[i]);
    } else {
      Serial.printf("%s: open=%d fist=%d  RANGE TOO SMALL - kept old values (check wiring)\n",
                    name[i], openV[i], fistV[i]);
    }
  }
  prefs.putBytes("flat", flatVal, sizeof(flatVal));
  prefs.putBytes("bent", bentVal, sizeof(bentVal));
  Serial.println("Calibration saved to flash.");
}

void calibrateOpenOnly() {
  int openV[N];
  Serial.println("Hold hand OPEN and still (LED solid)");
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  measureAll(openV, 2000, false);
  digitalWrite(LED_PIN, LOW);
  for (int i = 0; i < N; i++) {
    if (openV[i] - bentVal[i] >= MIN_RANGE) flatVal[i] = openV[i];
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  prefs.begin("flexcal", false);
  bool haveSaved = prefs.getBytesLength("bent") == sizeof(bentVal) &&
                   prefs.getBytesLength("flat") == sizeof(flatVal);
  if (haveSaved) {
    prefs.getBytes("flat", flatVal, sizeof(flatVal));
    prefs.getBytes("bent", bentVal, sizeof(bentVal));
    Serial.println("Loaded calibration from flash.");
  } else {
    Serial.println("No saved calibration - running full calibration.");
  }

  bool wantFull = !haveSaved || FORCE_CAL;
  if (!wantFull) {
    Serial.println("Press BOOT within 3 s to recalibrate (LED slow blink)...");
    for (int k = 0; k < 150 && !wantFull; k++) {
      digitalWrite(LED_PIN, (k / 25) % 2);
      if (digitalRead(BTN_PIN) == LOW) wantFull = true;
      delay(20);
    }
    digitalWrite(LED_PIN, LOW);
    delay(300);
  }

  if (wantFull) calibrateFull();
  else          calibrateOpenOnly();

  for (int i = 0; i < N; i++) {
    filt[i] = flatVal[i];
    flatVal[i] -= FLAT_MARGIN * (flatVal[i] - bentVal[i]);
    Serial.printf("%s: flat=%d bent=%d\n", name[i], flatVal[i], bentVal[i]);
  }

  prefs.end();
  delay(500);

  Serial.println("Starting Bluetooth...");
  SerialBT.begin("FlexGlove", true);
  Serial.printf("Connecting to %s...\n", HAND_NAME);
  if (SerialBT.connect(String(HAND_NAME))) Serial.println("Connected");
  else Serial.println("Hand not found, will keep trying");
}

void loop() {
  uint8_t bend[N];
  int sum = 0;
  for (int i = 0; i < N; i++) {
    int raw = readAvg(flexPin[i]);
    filt[i] += SMOOTH * (raw - filt[i]);
    bend[i] = constrain(map((int)filt[i], flatVal[i], bentVal[i], 0, 180), 0, 180);
    sum += bend[i];
    if (PRINT_LIVE) Serial.printf("%s:%4d->%3d  ", name[i], raw, bend[i]);
  }

  if (SerialBT.connected()) {
    uint8_t frame[N + 2];
    frame[0] = 0xFF;
    for (int i = 0; i < N; i++) frame[1 + i] = bend[i];
    frame[N + 1] = sum % 251;
    SerialBT.write(frame, sizeof(frame));
    if (PRINT_LIVE) Serial.println("BT:ok");
  } else {
    Serial.println("BT:lost, reconnecting...");
    SerialBT.connect(String(HAND_NAME));
  }
  delay(20);
}
