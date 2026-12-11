# EJUST Robotics 2027

Arduino firmware for three robots built for the EJUST robotics workshop competition (**2nd place, December 2026**): an autonomous **maze solver**, a **line follower**, and a **Bluetooth-controlled football robot**.

All three run on an **Arduino Uno** with an **L298N** dual H-bridge motor driver and two DC motors, written in C++ (Arduino).

## Projects

| Robot | Sensors / Input | Main idea |
|---|---|---|
| [Maze Solver](#1-maze-solver) | 3× HC-SR04 ultrasonic | Right-hand wall following + Pledge island escape, PD wall-centering |
| [Line Follower](#2-line-follower) | 3× IR sensors | Rule-based steering with last-seen recovery and finish-square stop |
| [Football Robot](#3-bluetooth-football-robot) | HC-05/HC-06 Bluetooth | Non-blocking command parser, acceleration ramping, dynamic braking |

## Repository Structure

```
EJUST-ROBOTICS-2027/
├── maze/
│   └── maze.ino
├── line_follower/
│   └── final_IR1_v5.ino
├── football_robot/
│   └── football_v2_3_diagonals_fixed.ino
└── README.md
```

> The Arduino IDE requires each `.ino` file to sit inside a folder with the **same name** as the sketch. If the IDE complains, rename the folder to match the file (for example `maze/maze.ino`, `final_IR1_v5/final_IR1_v5.ino`).

## Hardware

- Arduino Uno
- L298N motor driver + 2 DC gear motors (2WD chassis)
- Battery pack (separate motor supply)
- Per robot: 3× HC-SR04 (maze), 3× IR line sensors (line follower), HC-05/HC-06 module (football)

---

## 1. Maze Solver

File: `maze/maze.ino`

An autonomous robot that navigates a 30 cm-wide corridor maze using three ultrasonic sensors (left, front, right).

**How it works**
- **Wall following:** right-hand rule (switchable to left-hand) combined with a **Pledge algorithm** turn counter to escape wall-free "islands" and avoid endless loops.
- **PD wall-centering:** corridor steering uses a proportional-derivative controller on the left/right distance error, with a capped correction.
- **Sensor filtering:** median-of-3 filter and hysteresis thresholds for stable wall detection.
- **Turning:** timed 90° pivots and a 3-step shift-and-spin U-turn for dead ends.
- **Safety:** snag watchdog that triggers an unstuck routine if sensor readings stop changing, and a post-turn commit window that prevents circling in open space.
- **Adaptive speed:** slows down near front walls.

**Pins**

| Function | Pin |
|---|---|
| Left sensor TRIG / ECHO | 2 / 3 |
| Front sensor TRIG / ECHO | 4 / 11 |
| Right sensor TRIG / ECHO | 13 / 12 |
| L298N ENA / ENB | 5 / 6 |
| L298N IN1–IN4 | 7, 8, 9, 10 |

**Configuration** (top of the file)
- `HARDWARE_TEST_MODE` – `1` tests wheels and prints sensor readings over Serial (9600 baud).
- `FOLLOW_RIGHT_WALL` – `1` right-hand, `0` left-hand.
- `FLIP_LEFT_MOTOR` / `FLIP_RIGHT_MOTOR` – fix reversed motor polarity in software.
- `TURN_90_MS` – adjust if 90° turns under- or overshoot.

---

## 2. Line Follower

File: `line_follower/final_IR1_v5.ino`

A fast line follower using three IR sensors (left, middle, right).

**How it works**
- Centered on the line: drive straight.
- Line on a side sensor: pivot toward it (handles 90° corners).
- Line lost: keep pivoting toward the **last seen side** until the line is found again.
- All three sensors on black for 40 ms: stop at the finish square.

**Pins**

| Function | Pin |
|---|---|
| Left / Middle / Right IR | 2 / 3 / 4 |
| Left motor IN1, IN2, EN | 6, 7, 5 |
| Right motor IN1, IN2, EN | 8, 9, 10 |

**Configuration**
- `TEST_MODE` – `1` runs a wheel and sensor self-test.
- `BLACK` – sensor logic level for black tape.
- `SPEED`, `TURN_FAST`, `TURN_BACK` – straight and turning speeds (0–255).

---

## 3. Bluetooth Football Robot

File: `football_robot/football_v2_3_diagonals_fixed.ino`

A Bluetooth-controlled robot designed to dribble and push a ball using front "horns".

**How it works**
- **Commands:** receives text packets from a Bluetooth controller app, such as `UP,200`, `LEFT,150`, `UP_LEFT,220`, or `STOP`. Single-character commands (`F`, `B`, `L`, `R`, `G`, `I`, `H`, `J`) are also supported.
- **Non-blocking parser:** fixed char buffer (no `String`, so no heap fragmentation) that ignores corrupted or noisy packets.
- **Smooth driving:** slew-rate acceleration ramp plus a minimum-PWM deadband lift to overcome L298N stiction.
- **Dynamic braking:** short electromagnetic brake on stop for clean, controlled stopping.
- **Ball control:** arc turns keep the inner wheel above the deadband so the ball stays between the front horns, and in-place pivot speed is capped for precise aiming.
- **Safety watchdog:** adaptive timeout that releases the robot if the app stops sending packets.

**Pins**

| Function | Pin |
|---|---|
| Bluetooth RX / TX | 2 / 3 (SoftwareSerial, 9600 baud) |
| Channel A: ENA, IN1, IN2 | 5, 6, 7 |
| Channel B: IN3, IN4, ENB | 8, 9, 10 |
| Status LED | 13 |

**Tuning knobs** (top of the file): `SWAP_LEFT_RIGHT`, `INVERT_LEFT_MOTOR`, `INVERT_RIGHT_MOTOR`, `LEFT_TRIM_PCT` / `RIGHT_TRIM_PCT`, `ARC_INNER_PCT`, `PIVOT_SPEED_PCT`, `BRAKE_DURATION_MS`.

---

## Getting Started

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Open the sketch you want and select **Board: Arduino Uno** and the correct port.
3. Wire the robot using the pin tables above.
4. Set the test-mode flag to `1` first and verify that each wheel rolls forward and the sensors read correctly. Fix any reversed motor with the `FLIP_*` / `INVERT_*` flags.
5. Set the test-mode flag back to `0` and upload.

## Tech Stack

C++ (Arduino) · Arduino Uno · L298N · HC-SR04 ultrasonic · IR line sensors · HC-05/HC-06 Bluetooth · PWM motor control · PD control

## Results

- 🥈 **2nd place** – EJUST robotics workshop competition (December 2026)

## Demo

_Add photos or video links of the robots here._

## Author

**Omar Mahmoud** – Computer Science student at Egypt-Japan University of Science and Technology (EJUST)
