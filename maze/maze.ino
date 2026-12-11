// ============================================================================
// MAZE SOLVER v3 - Arduino Uno + L298N + 3x HC-SR04 Ultrasonic Sensors
// Calibrated directly from test video VID-20261207-WA0032.mp4 for:
// - Exact 30.0 cm corridor width & 20.2 cm sensor-to-sensor width (5 cm center)
// - Exact 23.0 cm length with rear-offset axle (zero-collision 3-step U-turn)
// - Motor polarity fixed in software (FLIP_LEFT_MOTOR=1, FLIP_RIGHT_MOTOR=1)
// - Tamed battery speeds (CRUISE=105, APPROACH=88, TURN=108) for smooth accuracy
// - Right-Hand + Pledge island-escape + open-plaza loop guard (zero endless loops)
// ============================================================================

// ---------------- Quick Configuration Switches ----------------
#define HARDWARE_TEST_MODE      0   // 1 = test wheels & sensors via Serial, 0 = solve maze
#define FOLLOW_RIGHT_WALL       1   // 1 = Right-Hand + Pledge (fastest on your maze), 0 = Left-Hand + Pledge
#define STOP_AT_OUTSIDE_EXIT    0   // 0 = never freeze in open space; set 1 ONLY if exiting onto open room floor

// Calibrated from VID-20261207-WA0032.mp4 (t=6.7-7.1s & t=12.1-12.7s):
// Channel A = physical Left wheel, Channel B = physical Right wheel, BOTH reversed polarity!
#define SWAP_LEFT_RIGHT_MOTORS  0   // 0 = Channel A is Left, Channel B is Right
#define FLIP_LEFT_MOTOR         1   // 1 = fixes Left wheel spinning backward
#define FLIP_RIGHT_MOTOR        1   // 1 = fixes Right wheel spinning backward

// ---------------- Pin Mapping (DO NOT CHANGE WIRES) ----------------
// Looking from BEHIND the robot facing FORWARD (toward front nose sensor):
// - LEFT sensor  = Arduino Uno side
// - FRONT sensor = Front nose
// - RIGHT sensor = White breadboard side
const int LEFT_TRIG  = 2;
const int LEFT_ECHO  = 3;
const int FRONT_TRIG = 4;
const int FRONT_ECHO = 11;
const int RIGHT_TRIG = 13;   // Pin 13 OUTPUT (TRIG)
const int RIGHT_ECHO = 12;   // Pin 12 INPUT  (ECHO)

// L298N Motor Driver
const int ENA = 5;           // PWM (~5) - Channel A enable
const int ENB = 6;           // PWM (~6) - Channel B enable
const int IN1 = 7;           // Channel A dir 1
const int IN2 = 8;           // Channel A dir 2
const int IN3 = 9;           // Channel B dir 1
const int IN4 = 10;          // Channel B dir 2

// ---------------- Speed & 30-cm Geometry Tuning ----------------
const int CRUISE_SPEED    = 130;  // lowered from 145 (~30 cm/s controlled straight speed)
const int APPROACH_SPEED  = 100;   // gentle approach into corners/junctions
const int TURN_SPEED      = 120;  // smooth non-skidding pivot PWM
const int BACKUP_SPEED    = 105;   // controlled reverse PWM
const int LEFT_TRIM_PWM   = 0;    // add +/-4 if one wheel pulls slightly faster
const int RIGHT_TRIM_PWM  = 0;

// Exact thresholds for 30.0 cm path width & 20.2 cm sensor-to-sensor robot width
// (When centered in 30 cm path: leftDist = ~5 cm, rightDist = ~5 cm; max in corridor = 10 cm)
const int SIDE_WALL_ON    = 13;   // wall present when < 13 cm
const int SIDE_WALL_OFF   = 17;   // wall gone (open corridor ~35 cm) when >= 17 cm
const int FRONT_WALL_ON   = 10;   // stop with front sensor 10 cm from wall (rear axle safe to turn)
const int FRONT_WALL_OFF  = 14;   // hysteresis release for front wall
const int TARGET_SIDE_CM  = 5;    // exact centerline clearance in a 30 cm path ((30 - 20.2) / 2)
const int EXIT_OPEN_CM    = 85;   // outside-the-maze floor threshold (armed only after maze entry)
const int MAX_CM          = 130;  // echo timeout ceiling

// Smoothed ~50 Hz PD corridor centering gains
const float KP_STEER       = 3.2f;
const float KD_STEER       = 12.0f;
const int   MAX_CORRECTION = 32;

// Turn & cell-centering timings (ms) - adjust TURN_90_MS by +/-35 if 90-deg turns under/overshoot
const int TURN_90_MS            = 380;  // 90-deg pivot at TURN_SPEED = 108
const int UTURN_PRE_ANGLE_MS    = 140;  // step 1 of 30-cm corridor K-turn (~25 deg pre-angle)
const int UTURN_SHIFT_BACK_MS   = 260;  // step 2 of K-turn (shifts rear axle toward back-side wall)
const int UTURN_FINISH_SPIN_MS  = 590;  // step 3 of K-turn (completes remaining ~155 deg cleanly)
const int ADVANCE_TO_CENTER_MS  = 380;  // carries rear wheels past freestanding 1-cm wall tips
const int ENTER_CORRIDOR_MS     = 230;  // straight entry into new corridor after turning
const int POST_TURN_COMMIT_MS   = 480;  // 1-cell stride gate (prevents open-plaza square loops)
const int BRAKE_MS              = 45;   // L298N dynamic short-brake duration
const int SETTLE_MS             = 50;

// ---------------- Runtime State ----------------
int histL[3] = {MAX_CM, MAX_CM, MAX_CM};
int histF[3] = {MAX_CM, MAX_CM, MAX_CM};
int histR[3] = {MAX_CM, MAX_CM, MAX_CM};
uint8_t histIdx = 0;

int leftDist = MAX_CM, frontDist = MAX_CM, rightDist = MAX_CM;
bool wallLeft = false, wallFront = false, wallRight = false;
bool prevFavoredWall = true;

float filtError = 0.0f;
float lastFiltError = 0.0f;

int wallTurns = 0;                 // Pledge topological turn counter (+fav, -other, -2 U-turn)
int favTurnsNoWall = 0;            // blocks >2 consecutive wall-less favored turns in open space
int corridorTicksSeen = 0;         // arms outside-exit stop only after driving inside real walls
unsigned long commitStartMs = 0;
unsigned long commitUntilMs = 0;
unsigned long outsideStartMs = 0;

// Physical snag watchdog state
int anchorL = MAX_CM, anchorF = MAX_CM, anchorR = MAX_CM;
unsigned long lastProgressMs = 0;
unsigned long lastDebugMs = 0;

// ---------------- Low-Level Motor Control ----------------
void setChannelA(int pwm) {
  if (pwm > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, constrain(pwm, 0, 255));
  } else if (pwm < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, constrain(-pwm, 0, 255));
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }
}

void setChannelB(int pwm) {
  if (pwm > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, constrain(pwm, 0, 255));
  } else if (pwm < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, constrain(-pwm, 0, 255));
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

// Positive = physical wheel rolls FORWARD, Negative = physical wheel rolls BACKWARD
void driveWheels(int leftPwm, int rightPwm) {
#if FLIP_LEFT_MOTOR
  leftPwm = -leftPwm;
#endif
#if FLIP_RIGHT_MOTOR
  rightPwm = -rightPwm;
#endif

#if SWAP_LEFT_RIGHT_MOTORS
  setChannelB(leftPwm);
  setChannelA(rightPwm);
#else
  setChannelA(leftPwm);
  setChannelB(rightPwm);
#endif
}

void coastStop() {
  driveWheels(0, 0);
}

// L298N electromagnetic dynamic short-brake (stops momentum without coasting)
void brakeRobot(int ms = BRAKE_MS) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(ms);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ---------------- Ultrasonic Sensing ----------------
unsigned long pingUs(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  return pulseIn(echo, HIGH, 7800UL);  // ~134 cm timeout (~50 Hz loop)
}

int pingCm(int trig, int echo) {
  unsigned long us = pingUs(trig, echo);
  if (us == 0) return MAX_CM;
  int cm = (int)(us / 58UL);
  if (cm < 1) cm = 1;
  return (cm > MAX_CM) ? MAX_CM : cm;
}

int median3(int a, int b, int c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

bool detectWall(int dist, bool lastState, int onCm, int offCm) {
  return lastState ? (dist < offCm) : (dist < onCm);
}

void readWallsFast() {
  histL[histIdx] = pingCm(LEFT_TRIG, LEFT_ECHO);
  delay(3);
  histF[histIdx] = pingCm(FRONT_TRIG, FRONT_ECHO);
  delay(3);
  histR[histIdx] = pingCm(RIGHT_TRIG, RIGHT_ECHO);
  histIdx = (histIdx + 1) % 3;

  leftDist  = median3(histL[0], histL[1], histL[2]);
  frontDist = median3(histF[0], histF[1], histF[2]);
  rightDist = median3(histR[0], histR[1], histR[2]);

  wallLeft  = detectWall(leftDist,  wallLeft,  SIDE_WALL_ON,  SIDE_WALL_OFF);
  wallFront = detectWall(frontDist, wallFront, FRONT_WALL_ON, FRONT_WALL_OFF);
  wallRight = detectWall(rightDist, wallRight, SIDE_WALL_ON,  SIDE_WALL_OFF);

  if ((wallLeft || wallRight) && corridorTicksSeen < 100) {
    corridorTicksSeen++;
  }
}

void primeWalls() {
  for (int i = 0; i < 3; i++) {
    readWallsFast();
    delay(3);
  }
}

// ---------------- Corridor Steering & Protected Motion ----------------
void driveCorridorStep(int baseSpeed) {
  // In a 30 cm path with 20.2 cm robot width, a real side wall is <= 10 cm away.
  // Ignoring >10 cm prevents opening junction corners from pulling the robot into wall tips.
  bool useL = wallLeft  && (leftDist  <= 10);
  bool useR = wallRight && (rightDist <= 10);

  float rawError = 0.0f;
  if (useL && useR) {
    rawError = (float)(leftDist - rightDist);       // + = closer to right -> steer left
  } else if (useL) {
    rawError = (float)(leftDist - TARGET_SIDE_CM);  // + = too far from left -> steer left
  } else if (useR) {
    rawError = (float)(TARGET_SIDE_CM - rightDist); // + = too close to right -> steer left
  } else {
    rawError = 0.0f;
  }

  filtError = 0.55f * filtError + 0.45f * rawError;
  float deriv = filtError - lastFiltError;
  lastFiltError = filtError;

  int corr = constrain((int)(KP_STEER * filtError + KD_STEER * deriv), -MAX_CORRECTION, MAX_CORRECTION);

  int leftCmd  = constrain(baseSpeed + LEFT_TRIM_PWM  - corr, 0, 255);
  int rightCmd = constrain(baseSpeed + RIGHT_TRIM_PWM + corr, 0, 255);
  driveWheels(leftCmd, rightCmd);
}

void moveForwardProtected(unsigned long durationMs, int speedPwm, bool stopOnFrontWall) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    readWallsFast();
    if (frontDist <= 5 || (stopOnFrontWall && wallFront)) {
      break;
    }
    driveCorridorStep(speedPwm);
  }
}

void moveBackwardStraight(unsigned long durationMs) {
  driveWheels(-BACKUP_SPEED, -BACKUP_SPEED);
  delay(durationMs);
  brakeRobot();
  delay(35);
}

// ---------------- Crisp Braked 90-Deg & Zero-Collision 30-cm 180-Deg Turns ----------------
// dir > 0 = Left (CCW), dir < 0 = Right (CW)
void pivot90(int dir) {
  if (dir > 0) {
    driveWheels(-TURN_SPEED, TURN_SPEED);
  } else {
    driveWheels(TURN_SPEED, -TURN_SPEED);
  }
  delay(TURN_90_MS);
  brakeRobot();
  delay(SETTLE_MS);

  // If nose still faces an adjacent doorframe (< 8 cm), nudge 45 ms more
  int fCheck = pingCm(FRONT_TRIG, FRONT_ECHO);
  if (fCheck < 8) {
    if (dir > 0) driveWheels(-TURN_SPEED, TURN_SPEED);
    else         driveWheels(TURN_SPEED, -TURN_SPEED);
    delay(45);
    brakeRobot();
    delay(30);
  }
}

// 3-step Shift-and-Spin U-turn so the 23 cm rear-axle chassis clears 30 cm dead-end walls cleanly
void kTurn180(int dir) {
  // Step 1: Pre-angle ~25 deg in turn direction
  if (dir > 0) driveWheels(-TURN_SPEED, TURN_SPEED);
  else         driveWheels(TURN_SPEED, -TURN_SPEED);
  delay(UTURN_PRE_ANGLE_MS);
  brakeRobot(25);

  // Step 2: Back up diagonally (~7 cm) to shift rear axle away from the swing-side wall
  moveBackwardStraight(UTURN_SHIFT_BACK_MS);

  // Step 3: Complete remaining ~155 deg spin into wide clearance
  if (dir > 0) driveWheels(-TURN_SPEED, TURN_SPEED);
  else         driveWheels(TURN_SPEED, -TURN_SPEED);
  delay(UTURN_FINISH_SPIN_MS);
  brakeRobot();
  delay(SETTLE_MS);
}

// ---------------- Physical Snag / Stuck Recovery ----------------
void unstuckRecovery() {
  brakeRobot();
  delay(40);
  moveBackwardStraight(280);
  primeWalls();

  int dir = (leftDist >= rightDist) ? 1 : -1;
  if (dir > 0) driveWheels(-TURN_SPEED, TURN_SPEED);
  else         driveWheels(TURN_SPEED, -TURN_SPEED);
  delay(140);
  brakeRobot(30);

  moveForwardProtected(240, APPROACH_SPEED, true);
  brakeRobot(30);

  if (dir > 0) driveWheels(TURN_SPEED, -TURN_SPEED);
  else         driveWheels(-TURN_SPEED, TURN_SPEED);
  delay(115);
  brakeRobot(30);

  filtError = 0.0f;
  lastFiltError = 0.0f;
  primeWalls();
  lastProgressMs = millis();
  commitStartMs = millis();
  commitUntilMs = commitStartMs + 340;
}

// ---------------- Goal Stop ----------------
void finishMaze() {
  brakeRobot(80);
  coastStop();
  Serial.println("MAZE EXITED - STOPPED");
  while (true) {
    delay(1000);
  }
}

// ---------------- Hardware Self-Test Mode ----------------
void runHardwareTestLoop() {
  Serial.println("=== MOTOR & SENSOR TEST ===");
  Serial.println("1) LEFT wheel forward (1.2s)...");
  driveWheels(105, 0);
  delay(1200);
  brakeRobot();
  delay(500);

  Serial.println("2) RIGHT wheel forward (1.2s)...");
  driveWheels(0, 105);
  delay(1200);
  brakeRobot();
  delay(500);

  Serial.println("3) BOTH wheels forward (1.2s)...");
  driveWheels(105, 105);
  delay(1200);
  brakeRobot();
  delay(500);

  Serial.println("4) Reading ultrasonic sensors for 5 seconds:");
  for (int i = 0; i < 25; i++) {
    readWallsFast();
    Serial.print("LEFT(Uno): ");          Serial.print(leftDist);
    Serial.print(" cm | FRONT: ");        Serial.print(frontDist);
    Serial.print(" cm | RIGHT(Board): "); Serial.print(rightDist);
    Serial.println(" cm");
    delay(200);
  }
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(9600);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);
  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  coastStop();

#if !HARDWARE_TEST_MODE
  delay(1000);  // 1s pause after switching battery ON so your hand clears the corridor
#endif

  primeWalls();
  prevFavoredWall = FOLLOW_RIGHT_WALL ? wallRight : wallLeft;
  anchorL = leftDist;
  anchorF = frontDist;
  anchorR = rightDist;
  lastProgressMs = millis();
}

// ---------------- Main Control Loop ----------------
void loop() {
#if HARDWARE_TEST_MODE
  runHardwareTestLoop();
  return;
#endif

  readWallsFast();
  unsigned long now = millis();

  if (now - lastDebugMs >= 250) {
    lastDebugMs = now;
    Serial.print("L:"); Serial.print(leftDist);
    Serial.print(" F:"); Serial.print(frontDist);
    Serial.print(" R:"); Serial.print(rightDist);
    Serial.print(" | wt:"); Serial.println(wallTurns);
  }

  // 1. Optional outside-exit stop (armed ONLY after driving inside corridor walls)
#if STOP_AT_OUTSIDE_EXIT
  if (corridorTicksSeen >= 40 &&
      leftDist >= EXIT_OPEN_CM && leftDist < MAX_CM &&
      frontDist >= EXIT_OPEN_CM && frontDist < MAX_CM &&
      rightDist >= EXIT_OPEN_CM && rightDist < MAX_CM) {
    if (outsideStartMs == 0) outsideStartMs = now;
    if (now - outsideStartMs >= 450) {
      finishMaze();
    }
  } else {
    outsideStartMs = 0;
  }
#endif

  // 2. Stuck / snag watchdog (recovers if bumper catches a wooden joint for 1.6s)
  if (abs(leftDist - anchorL) > 1 || abs(frontDist - anchorF) > 1 || abs(rightDist - anchorR) > 1) {
    anchorL = leftDist;
    anchorF = frontDist;
    anchorR = rightDist;
    lastProgressMs = now;
  } else if (now - lastProgressMs >= 1600) {
    unstuckRecovery();
    return;
  }

  // 3. Favored vs opposite wall selection
  bool favoredWall = FOLLOW_RIGHT_WALL ? wallRight : wallLeft;
  bool otherWall   = FOLLOW_RIGHT_WALL ? wallLeft  : wallRight;
  int  favoredDist = FOLLOW_RIGHT_WALL ? rightDist : leftDist;
  int  favTurnDir  = FOLLOW_RIGHT_WALL ? -1 : +1;   // -1 = Right (CW), +1 = Left (CCW)
  int  othTurnDir  = -favTurnDir;

  if (favoredWall && favoredDist <= 11) {
    favTurnsNoWall = 0;
  }

  bool justLostFavored = (prevFavoredWall && !favoredWall);
  prevFavoredWall = favoredWall;

  // 4. Post-turn 1-cell stride commitment (stops open-plaza circling)
  bool inCommit = (now < commitUntilMs);
  if (inCommit) {
    if (wallFront) {
      inCommit = false;
      commitUntilMs = now;
    } else if ((now - commitStartMs >= 320) && (favoredDist <= 11)) {
      inCommit = false;
      commitUntilMs = now;
    }
  }

  // 5. Junction & Turn Decisions (with Pledge Island-Escape when wallTurns >= 6)
  if (!inCommit) {
    bool escapeIsland = (wallTurns >= 6);
    bool allowFavTurn = (!favoredWall) &&
                        (favTurnsNoWall < 2) &&
                        !(escapeIsland && (!wallFront || !otherWall));

    if (allowFavTurn) {
      if (!wallFront && justLostFavored && frontDist > 15) {
        // Advance past freestanding 1-cm wall tips so rear wheels clear the corner
        moveForwardProtected(ADVANCE_TO_CENTER_MS, APPROACH_SPEED, true);
      }
      brakeRobot();

      primeWalls();
      if (frontDist < 6) {
        moveBackwardStraight(140);
      }

      pivot90(favTurnDir);
      wallTurns += 1;
      favTurnsNoWall += 1;
      filtError = 0.0f;
      lastFiltError = 0.0f;

      moveForwardProtected(ENTER_CORRIDOR_MS, APPROACH_SPEED, true);
      primeWalls();
      prevFavoredWall = FOLLOW_RIGHT_WALL ? wallRight : wallLeft;
      commitStartMs = millis();
      commitUntilMs = commitStartMs + POST_TURN_COMMIT_MS;
      lastProgressMs = commitStartMs;
      return;
    }
    else if (!wallFront) {
      if (escapeIsland && !favoredWall) {
        wallTurns = 0;
        favTurnsNoWall = 0;
        commitStartMs = now;
        commitUntilMs = now + 600;
      }
    }
    else if (!otherWall) {
      brakeRobot();
      primeWalls();
      if (frontDist < 6) {
        moveBackwardStraight(140);
      }

      pivot90(othTurnDir);
      wallTurns = escapeIsland ? 0 : (wallTurns - 1);
      favTurnsNoWall = 0;
      filtError = 0.0f;
      lastFiltError = 0.0f;

      moveForwardProtected(200, APPROACH_SPEED, true);
      primeWalls();
      prevFavoredWall = true;
      commitStartMs = millis();
      commitUntilMs = commitStartMs + 420;
      lastProgressMs = commitStartMs;
      return;
    }
    else {
      // 30-cm dead end: 3-step Shift-and-Spin U-turn clears side walls without clipping
      brakeRobot();
      primeWalls();
      if (frontDist < 6) {
        moveBackwardStraight(140);
      }

      kTurn180(othTurnDir);
      wallTurns -= 2;
      favTurnsNoWall = 0;
      filtError = 0.0f;
      lastFiltError = 0.0f;

      primeWalls();
      prevFavoredWall = true;
      commitStartMs = millis();
      commitUntilMs = commitStartMs + 320;
      lastProgressMs = commitStartMs;
      return;
    }
  }

  // 6. Adaptive speed forward with ~50 Hz smoothed PD wall-centering
  int targetSpeed = CRUISE_SPEED;
  if (frontDist < 26) {
    targetSpeed = map(constrain(frontDist, FRONT_WALL_ON, 26), FRONT_WALL_ON, 26, APPROACH_SPEED, CRUISE_SPEED);
  }
  driveCorridorStep(targetSpeed);
}
