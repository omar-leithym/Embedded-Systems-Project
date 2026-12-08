# Embedded-Systems-Project: Wireless ESP32 Robotic Hand with Grip Control

A robotic hand that mirrors the finger movements of a glove worn by the user. The
system is split across **two ESP32 boards** that talk over **Bluetooth Classic (SPP)**:

- **Glove (sensor node)**: reads five flex sensors, converts each to a bend value
  (0–180), and streams them to the hand.
- **Hand (actuator node)**: drives one servo per finger and reads a **FlexiForce**
  pressure sensor on each fingertip. When a fingertip presses on an object hard
  enough, that finger stops closing, so the hand can grip without crushing the
  object or stalling the servo.

This project is based on Viral Science's
[Flex Sensor controlled Robo Hand](https://www.youtube.com/watch?v=Fvg-v8FPcjg).
The original uses a single Arduino with the glove wired directly to the hand. This
version changes that in three ways:

1. **ESP32 instead of Arduino Uno/Nano**, with a 12-bit ADC and built-in Bluetooth.
2. **Wireless link**: the glove and hand are separate boards, so there is no cable
   between the user and the robot.
3. **Per-finger force feedback**: FlexiForce sensors on the fingertips enforce a
   calibrated grip limit for each finger.

## Repository layout

| Path | Board | Role |
|------|-------|------|
| [`flex_glove_bt/flex_glove_bt.ino`](flex_glove_bt/flex_glove_bt.ino) | Glove ESP32 | Flex sensing, calibration, Bluetooth master |
| [`flex_hand_bt/flex_hand_bt.ino`](flex_hand_bt/flex_hand_bt.ino) | Hand ESP32 | Servo control, grip stop, Bluetooth slave |

## System overview

```
 Glove ESP32 ("FlexGlove")                      Hand ESP32 ("FlexHand")
 ┌───────────────────────────┐   Bluetooth SPP   ┌────────────────────────────┐
 │ 5x flex sensor -> ADC1    │ ────────────────> │ frame parser + checksum    │
 │ avg + low-pass filter     │   7-byte frames   │ grip-stop state machine    │
 │ map to bend 0..180        │   every ~20 ms    │ 5x servo (PWM, 50 Hz)      │
 │ calibration in NVS flash  │                   │ 5x FlexiForce -> ADC1      │
 └───────────────────────────┘                   └────────────────────────────┘
```

The glove is the Bluetooth **master** and connects to the hand by name
(`FlexHand`). If the link drops, the hand holds the last position and the glove
keeps trying to reconnect.

## Hardware

| Part | Qty |
|------|-----|
| ESP32 DevKit (e.g. ESP32-WROOM-32) | 2 |
| Flex sensor (2.2" or 4.5") | 5 |
| FlexiForce pressure sensor | 5 |
| Servo (SG90 / MG90S) | 5 |
| 100 kΩ resistor (one per flex sensor) | 5 |
| 10 kΩ resistor (one per FlexiForce) | 5 |
| External 5 V supply for the servos (≥ 2 A) | 1 |

## Wiring

All analog inputs are on **ADC1** (GPIO 32–39). ADC2 cannot be read while the
Bluetooth/WiFi radio is active, so it is avoided on both boards.

### Glove

| Finger | Flex sensor |
|--------|-------------|
| Index  | GPIO 33 |
| Ring   | GPIO 35 |
| Thumb  | GPIO 32 |
| Middle | GPIO 34 |
| Pinky  | GPIO 36 (VP) |

Each flex sensor is a voltage divider `3.3V → flex sensor → GPIO → 100 kΩ → GND`.
Bending raises the sensor's resistance, so the reading **drops** as the finger
closes (open ≈ 2000–2500, fist ≈ 300–900 counts).

### Hand

| Finger | Servo signal | FlexiForce |
|--------|--------------|------------|
| Index  | GPIO 18 | GPIO 34 |
| Ring   | GPIO 19 | GPIO 35 |
| Thumb  | GPIO 21 | GPIO 32 |
| Middle | GPIO 22 | GPIO 33 |
| Pinky  | GPIO 23 | GPIO 39 (VN) |

Each FlexiForce is a divider `3.3V → FlexiForce → GPIO → 10 kΩ → GND`, so the
reading **rises** with force.

- **Use 3.3 V for all sensors, never 5 V.** ESP32 pins are not 5 V tolerant.
- Power the servos from the external 5 V supply, **not** the ESP32's 5V/3V3 pin,
  and connect the supply's GND to the ESP32 GND.
- The finger order must be the same on both boards: the n-th flex sensor drives
  the n-th servo.

## Software

- Arduino IDE with **esp32 by Espressif Systems** (core 3.x)
- **ESP32Servo** library by Kevin Harrington (hand only)
- Board: **ESP32 Dev Module**, Partition Scheme: **Huge APP (3MB No OTA)**. The
  Bluetooth Classic stack does not fit in the default partition.

Flash `flex_hand_bt` to the hand board first, then `flex_glove_bt` to the glove.
Both print status at **115200** baud.

## How it works

### Glove: signal processing

1. Each channel is read 8 times and averaged (12-bit ADC, 11 dB attenuation for
   the full 0–3.3 V range).
2. A first-order low-pass filter smooths the result:
   `filt += 0.15 * (raw - filt)`.
3. The filtered value is mapped linearly from `[flat, bent]` to `[0, 180]` and
   clamped. The flat point is moved 20% of the range toward bent
   (`FLAT_MARGIN`), which gives a dead zone near the open position. This hides
   the sensor creep that flex sensors show after being bent.

### Bluetooth frame format

Each loop (~20 ms, ≈ 50 Hz) the glove sends one 7-byte frame:

| Byte | Content |
|------|---------|
| 0 | `0xFF` header |
| 1–5 | bend for index, ring, thumb, middle, pinky (0–180) |
| 6 | checksum = sum of bends mod 251 |

Bend values (≤ 180) and the checksum (≤ 250) can never equal `0xFF`, so the header
byte always marks the start of a frame. The hand resyncs on every `0xFF`, rejects
frames with out-of-range values or a bad checksum, and treats the link as lost if
no valid frame arrives for 1 s.

### Hand: grip stop

The grip stop is a per-finger state machine with **hysteresis**:

- After calibration, each finger has a `rest` value and a `press` value (how hard
  you want that finger to grip).
- `stop = rest + 0.70 × (press − rest)`, `release = rest + 0.40 × (press − rest)`.
- When pressure reaches `stop`, the finger is **blocked** at its current angle. A
  blocked finger may still **open**, but cannot close past that angle.
- The block clears only once pressure falls below `release`. The gap between the
  two thresholds stops the finger from chattering at the contact point.

The pressure sensors are checked every loop, independently of incoming frames, so
a finger stops as soon as it makes contact. A 3-unit deadband on servo updates
prevents servo buzz from small changes.

### Power

Both sketches disable the ESP32 **brownout detector**. Servo inrush current and
Bluetooth TX bursts can briefly pull the supply low and would otherwise reset the
board. A properly sized supply is still required.

## Calibration

Both boards save their calibration in flash (NVS via `Preferences`), so it
survives power-off. Everything can be done without a laptop by watching the
onboard LED (GPIO 2) and pressing the **BOOT** button (GPIO 0).

### Glove (flex sensors)

On power-up the LED blinks slowly for 3 s.

- **Do nothing**: quick start. LED goes solid, hold your hand **open** for 2 s.
  The saved fist values are reused.
- **Press BOOT** (or first boot with nothing saved): full calibration.
  1. LED **solid**: hold hand **open** and still.
  2. LED **fast blink**: make a tight **fist** and hold it.
  3. LED **off**: values saved.

A finger whose open/fist difference is under 400 counts is rejected and keeps its
old values. This usually means a wiring problem. Set `FORCE_CAL = true` to force a
full calibration on every boot.

> Do not hold BOOT while powering on or pressing EN. That puts the ESP32 into
> flashing mode.

### Hand (grip pressure)

Bluetooth starts before calibration, so the glove can connect in the meantime.

1. If saved values exist, press BOOT (or Enter in Serial Monitor) within 5 s to
   redo them, otherwise they are used.
2. With nothing touching the sensors, press BOOT. The board measures each
   sensor's rest value and noise for 0.5 s.
3. For each finger: press BOOT, then press its sensor **as hard as that finger
   should grip** and hold. The press is recorded over 2 s once it rises clearly
   above rest. Each finger gets 3 tries. If all fail, the grip stop is disabled
   for that finger only.

## Configuration

| Setting | File | Default | Effect |
|---------|------|---------|--------|
| `PRINT_LIVE` | glove | `true` | Print raw/bend values every loop |
| `FORCE_CAL` | glove | `false` | Always run full flex calibration |
| `SMOOTH` | glove | `0.15` | Low-pass filter strength (lower = smoother, slower) |
| `FLAT_MARGIN` | glove | `0.20` | Size of the open-hand dead zone |
| `ENABLE_STOP` | hand | `true` | `false` = pressure is only printed |
| `CALIBRATE_GRIP` | hand | `true` | `false` = skip grip calibration |
| `STOP_FRAC` / `RELEASE_FRAC` | hand | `0.70` / `0.40` | Grip stop thresholds |
| `reverse[]` | hand | all `true` | Flip a servo that moves the wrong way |

## Serial output

The hand prints one status line every 200 ms:

```
BT:ok   index: 92  p 310  ring:120* p1480  thumb: 45  p 120  ...
```

Each finger shows its current bend, a `*` if it is blocked by the grip stop, and
the raw pressure reading.

## Credits

Original Arduino concept and code: [Viral Science](https://www.youtube.com/c/viralscience)
([Flex Sensor controlled Robo Hand](https://www.youtube.com/watch?v=Fvg-v8FPcjg)).
