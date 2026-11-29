#include <ESP32Servo.h>

const int flexPin[3]  = {34, 35, 32};
const int servoPin[3] = {18, 19, 21};
const char* name[3]   = {"index", "ring", "thumb"};

int flatVal[3] = {1600, 1000, 1600};
int bentVal[3] = {2950, 2350, 2750};

const bool reverse[3] = {true, true, true};

const float SMOOTH   = 0.15;
const int   DEADBAND = 3;
const int   FLAT_MARGIN = 60;

Servo servo[3];
float filt[3];
int lastAngle[3] = {-1, -1, -1};

int readAvg(int pin, int n = 8) {
  long s = 0;
  for (int i = 0; i < n; i++) s += analogRead(pin);
  return s / n;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Serial.println("Hold hand OPEN and still...");
  delay(500);
  long sum[3] = {0, 0, 0};
  for (int k = 0; k < 100; k++) {
    for (int i = 0; i < 3; i++) sum[i] += readAvg(flexPin[i]);
    delay(20);
  }
  for (int i = 0; i < 3; i++) {
    int rest = sum[i] / 100;
    if (rest > 300 && rest < bentVal[i] - 600) flatVal[i] = rest + FLAT_MARGIN;
    filt[i] = rest;
    Serial.printf("%s: flat=%d bent=%d\n", name[i], flatVal[i], bentVal[i]);
  }

  for (int i = 0; i < 3; i++) {
    servo[i].setPeriodHertz(50);
    servo[i].attach(servoPin[i], 500, 2400);
  }
}

void loop() {
  for (int i = 0; i < 3; i++) {
    int raw = readAvg(flexPin[i]);
    filt[i] += SMOOTH * (raw - filt[i]);

    int angle = map((int)filt[i], flatVal[i], bentVal[i], 0, 180);
    angle = constrain(angle, 0, 180);
    if (reverse[i]) angle = 180 - angle;

    if (lastAngle[i] < 0 || abs(angle - lastAngle[i]) >= DEADBAND) {
      servo[i].write(angle);
      lastAngle[i] = angle;
    }
    Serial.printf("%s:%4d->%3d  ", name[i], raw, angle);
  }
  Serial.println();
  delay(20);
}
