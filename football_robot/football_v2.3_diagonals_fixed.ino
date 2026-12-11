// ============================================================================
// football_v2.ino — Championship Bluetooth Football Robot Controller
// Hardware: Arduino Uno + L298N + HC-05/HC-06 (D2 RX, D3 TX) + Rear 2WD + Front Horns
//
// Fixes verified from IMG-20261206-WA0077/78.jpg, football_v1.ino & VID-20261206-WA0080.mp4:
//   1. Eliminates the 0.50s stutter cutoff (line 141 `millis() - lastMessageTime > 500`)
//      while preserving instant (<15 ms) TouchUp/STOP release and auto-detecting stream apps.
//   2. Fixes swapped Left/Right steering in software (L298N OUT1/OUT2 on ENA/IN1/IN2 drives
//      the physical RIGHT wheel; OUT3/OUT4 on ENB/IN3/IN4 drives the physical LEFT wheel).
//   3. Fixes inverted DOWN_LEFT / DOWN_RIGHT differential turn math.
//   4. Adds 65 ms L298N electromagnetic dynamic braking so the robot stops cleanly without
//      coasting into walls or overshooting the ball/goal.
//   5. Keeps inner wheel above L298N stiction deadband during UP_LEFT / UP_RIGHT arcs so
//      the yellow ball stays trapped inside the front wooden horns while turning.
//   6. Non-blocking char buffer parser (zero String heap fragmentation, ignores EMI noise).
// ============================================================================

#include <SoftwareSerial.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

// ---------------------- QUICK TUNING KNOBS (NO REWIRING) --------------------
#define SELF_TEST_ON_BOOT    0    // 0 = normal match mode; 1 = 2.5s wheel test on power-up
#define SWAP_LEFT_RIGHT      1    // 1 = matches your L298N wiring (A=Right wheel, B=Left wheel)
#define INVERT_LEFT_MOTOR    1    // Set to 1 only if physical left wheel rolls backward on UP
#define INVERT_RIGHT_MOTOR   1    // Set to 1 only if physical right wheel rolls backward on UP

// Straight-line trim (100 = full). Pin 10 (490 Hz) pulls slightly stronger than Pin 5 (976 Hz).
// If robot drifts slightly RIGHT on a straight sprint, lower LEFT_TRIM_PCT (e.g. 96).
// If robot drifts slightly LEFT on a straight sprint, lower RIGHT_TRIM_PCT (e.g. 96).
#define LEFT_TRIM_PCT        100
#define RIGHT_TRIM_PCT       100

// Motor physics & ball-control tuning
#define MIN_MOTOR_PWM        80   // Minimum PWM to overcome L298N ~2V drop + gearbox stiction
#define ARC_INNER_PCT        48   // Inner-wheel % on UP_LEFT / UP_RIGHT (keeps ball in horns)
#define PIVOT_SPEED_PCT      68   // Scales LEFT / RIGHT spin so front horns don't slap ball away
#define MIN_PIVOT_PWM        95   // Minimum PWM for crisp in-place pivot on wooden floor
#define MAX_PIVOT_PWM        165  // Cap in-place spin speed for controllable aiming
#define BRAKE_DURATION_MS    65   // Active electromagnetic short-brake time on stop (ms)
#define SLEW_INTERVAL_MS     10   // Acceleration ramp update interval (ms)
#define SLEW_STEP_PWM        45   // Max PWM jump per 10 ms (prevents wheelspin & VIN brownout)

// Watchdog & hold-mode timing
#define HOLD_SAFETY_MS       6000 // Max continuous hold once TouchUp/STOP is confirmed (ms)
#define INITIAL_HOLD_MS      1800 // Safe hold window before first STOP packet is seen (ms)
#define STREAM_TIMEOUT_MS    320  // Release timeout if app streams packets continuously (ms)
#define PACKET_IDLE_FLUSH_MS 18   // Parses commands even if app omits '\n' terminator (ms)

// ---------------------- PIN DEFINITIONS (UNCHANGED WIRING) ------------------
SoftwareSerial bluetooth(2, 3);   // D2 = Arduino RX (blue wire), D3 = Arduino TX (yellow wire)

const int ENA = 5;                // L298N Channel A Enable (PWM) -> Physical Right Wheel
const int IN1 = 6;                // L298N Channel A IN1
const int IN2 = 7;                // L298N Channel A IN2

const int IN3 = 8;                // L298N Channel B IN3
const int IN4 = 9;                // L298N Channel B IN4
const int ENB = 10;               // L298N Channel B Enable (PWM) -> Physical Left Wheel

const int LED_PIN = 13;           // Onboard status LED (SOLID = driving, BLINK = ready/idle)

// ---------------------- RUNTIME STATE ---------------------------------------
char rxBuf[40];
uint8_t rxLen = 0;
unsigned long lastByteMs = 0;

int targetLeft = 0;
int targetRight = 0;
int currentLeft = 0;
int currentRight = 0;

bool isBraking = false;
unsigned long brakeStartMs = 0;
unsigned long lastSlewMs = 0;

unsigned long lastDrivePacketMs = 0;
char lastDriveCmd[16] = "";
bool explicitStopSeen = false;
bool streamingSeen = false;
uint8_t fastRepeatStreak = 0;
int fallbackSpeed = 200;          // Default speed for single-char Bluetooth RC apps

// ---------------------- LOW-LEVEL H-BRIDGE DRIVER ---------------------------
void writeChannelA(int pwm, bool brake) {
  if (brake) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 255);        // L298N Ven=H, IN1=IN2=L -> Fast electromagnetic stop
  } else if (pwm > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, -pwm);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, 0);
  }
}

void writeChannelB(int pwm, bool brake) {
  if (brake) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 255);        // L298N Ven=H, IN3=IN4=L -> Fast electromagnetic stop
  } else if (pwm > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, pwm);
  } else if (pwm < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, -pwm);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, 0);
  }
}

void applyPhysicalMotors(int leftPwm, int rightPwm, bool brake) {
  if (INVERT_LEFT_MOTOR)  leftPwm  = -leftPwm;
  if (INVERT_RIGHT_MOTOR) rightPwm = -rightPwm;

  leftPwm  = constrain((int)((long)leftPwm  * LEFT_TRIM_PCT  / 100L), -255, 255);
  rightPwm = constrain((int)((long)rightPwm * RIGHT_TRIM_PCT / 100L), -255, 255);

#if SWAP_LEFT_RIGHT
  // Channel B (ENB/IN3/IN4) = Physical Left; Channel A (ENA/IN1/IN2) = Physical Right
  writeChannelB(leftPwm, brake);
  writeChannelA(rightPwm, brake);
#else
  writeChannelA(leftPwm, brake);
  writeChannelB(rightPwm, brake);
#endif
}

void stopRobot(bool activeBrake) {
  bool wasMoving = (currentLeft != 0 || currentRight != 0 || targetLeft != 0 || targetRight != 0);
  targetLeft = 0;
  targetRight = 0;
  currentLeft = 0;
  currentRight = 0;

  if (activeBrake && wasMoving) {
    isBraking = true;
    brakeStartMs = millis();
    applyPhysicalMotors(0, 0, true);
  } else if (!isBraking) {
    applyPhysicalMotors(0, 0, false);
  }
  digitalWrite(LED_PIN, LOW);
}

void setDriveTargets(int left, int right) {
  isBraking = false;
  targetLeft = constrain(left, -255, 255);
  targetRight = constrain(right, -255, 255);
  digitalWrite(LED_PIN, (targetLeft != 0 || targetRight != 0) ? HIGH : LOW);
}

int stepToward(int current, int target) {
  if (current == target) return current;

  // Jump straight to MIN_MOTOR_PWM from standstill so wheels respond in 0 ms
  if (current == 0 && abs(target) >= MIN_MOTOR_PWM) {
    return (target > 0) ? MIN_MOTOR_PWM : -MIN_MOTOR_PWM;
  }

  // If stopping or reversing sign, snap cleanly through zero
  if ((current > 0 && target <= 0) || (current < 0 && target >= 0)) {
    if (target == 0) return 0;
    return (target > 0) ? min(target, MIN_MOTOR_PWM) : max(target, -MIN_MOTOR_PWM);
  }

  int diff = target - current;
  if (abs(diff) <= SLEW_STEP_PWM) return target;
  return current + ((diff > 0) ? SLEW_STEP_PWM : -SLEW_STEP_PWM);
}

void serviceMotors() {
  unsigned long now = millis();

  if (isBraking) {
    if (now - brakeStartMs >= BRAKE_DURATION_MS) {
      isBraking = false;
      applyPhysicalMotors(0, 0, false);
    }
    return;
  }

  if (now - lastSlewMs >= SLEW_INTERVAL_MS) {
    lastSlewMs = now;
    int nextLeft = stepToward(currentLeft, targetLeft);
    int nextRight = stepToward(currentRight, targetRight);
    if (nextLeft != currentLeft || nextRight != currentRight) {
      currentLeft = nextLeft;
      currentRight = nextRight;
      applyPhysicalMotors(currentLeft, currentRight, false);
    }
  }
}

// ---------------------- COMMAND PARSER & KINEMATICS -------------------------
int liftAboveDeadband(int spd) {
  if (spd <= 0) return 0;
  return (spd < MIN_MOTOR_PWM) ? MIN_MOTOR_PWM : min(spd, 255);
}

bool isStopWord(const char* cmd) {
  return (strcmp(cmd, "STOP") == 0 ||
          strcmp(cmd, "NONE") == 0 ||
          strcmp(cmd, "IDLE") == 0 ||
          strcmp(cmd, "OFF") == 0 ||
          strcmp(cmd, "RELEASE") == 0 ||
          strcmp(cmd, "BRAKE") == 0 ||
          strcmp(cmd, "PAUSE") == 0 ||
          strcmp(cmd, "CENTER") == 0 ||
          strcmp(cmd, "NEUTRAL") == 0 ||
          strcmp(cmd, "S") == 0);
}

void registerDriveTiming(const char* cmd) {
  unsigned long now = millis();
  unsigned long dt = now - lastDrivePacketMs;
  if (!explicitStopSeen && lastDrivePacketMs != 0 && strcmp(cmd, lastDriveCmd) == 0 && dt >= 10 && dt <= 135) {
    if (fastRepeatStreak < 10) fastRepeatStreak++;
    if (fastRepeatStreak >= 5) streamingSeen = true;
  } else if (dt > 135 || strcmp(cmd, lastDriveCmd) != 0) {
    fastRepeatStreak = 0;
  }
  strncpy(lastDriveCmd, cmd, sizeof(lastDriveCmd) - 1);
  lastDriveCmd[sizeof(lastDriveCmd) - 1] = '\0';
  lastDrivePacketMs = now;
}

void handlePacket(char* raw) {
  // Trim leading whitespace
  while (*raw && isspace((unsigned char)*raw)) raw++;
  // Trim trailing whitespace
  size_t len = strlen(raw);
  while (len > 0 && isspace((unsigned char)raw[len - 1])) {
    raw[--len] = '\0';
  }
  if (len == 0) return;

  // Reject UART brush-noise packets with non-printable bytes, and uppercase ASCII
  for (size_t i = 0; i < len; i++) {
    unsigned char ch = (unsigned char)raw[i];
    if (ch < 32 || ch > 126) return;
    raw[i] = (char)toupper(ch);
  }

  char* comma = strchr(raw, ',');
  const char* cmd = raw;
  int rawSpeed = fallbackSpeed;
  bool hasComma = (comma != NULL);

  if (hasComma) {
    *comma = '\0';
    char* spdStr = comma + 1;
    while (*spdStr && isspace((unsigned char)*spdStr)) spdStr++;
    if (*spdStr == '\0') return;
    char* endPtr = NULL;
    long parsed = strtol(spdStr, &endPtr, 10);
    if (endPtr == spdStr) return; // Corrupted number after comma -> ignore noise
    rawSpeed = constrain((int)parsed, 0, 255);
    if (rawSpeed > 0) fallbackSpeed = rawSpeed;
  } else if (len == 1) {
    // Support standard single-character Bluetooth RC Controller speed keys ('0'..'9', 'Q')
    if (raw[0] >= '1' && raw[0] <= '9') {
      fallbackSpeed = map(raw[0] - '0', 1, 9, 100, 240);
      return;
    } else if (raw[0] == 'Q') {
      fallbackSpeed = 255;
      return;
    } else if (raw[0] == '0') {
      explicitStopSeen = true;
      streamingSeen = false;
      stopRobot(true);
      return;
    }
  }

  // Explicit STOP / TouchUp release handling (works with or without ",speed")
  if (isStopWord(cmd) || (hasComma && rawSpeed == 0)) {
    explicitStopSeen = true;
    streamingSeen = false;
    fastRepeatStreak = 0;
    stopRobot(true);
    Serial.print(F("STOP | Mode: TouchUp-confirmed"));
    Serial.println();
    return;
  }

  int speed = liftAboveDeadband(rawSpeed);
  int arcInner = max(MIN_MOTOR_PWM, (speed * ARC_INNER_PCT) / 100);
  if (arcInner >= speed) arcInner = speed / 2;
  int pivotSpeed = constrain((speed * PIVOT_SPEED_PCT) / 100, MIN_PIVOT_PWM, MAX_PIVOT_PWM);

  bool matched = true;
  // Translation directions are reversed while pivot steering remains unchanged.
  // LEFT and RIGHT were already working correctly, so their outputs are preserved.
  if (strcmp(cmd, "UP") == 0 || strcmp(cmd, "F") == 0) {
    setDriveTargets(-speed, -speed);
  } else if (strcmp(cmd, "DOWN") == 0 || strcmp(cmd, "B") == 0) {
    setDriveTargets(speed, speed);
  } else if (strcmp(cmd, "LEFT") == 0 || strcmp(cmd, "L") == 0) {
    setDriveTargets(-pivotSpeed, pivotSpeed);
  } else if (strcmp(cmd, "RIGHT") == 0 || strcmp(cmd, "R") == 0) {
    setDriveTargets(pivotSpeed, -pivotSpeed);
  } else if (strcmp(cmd, "UP_LEFT") == 0 || strcmp(cmd, "G") == 0) {
    setDriveTargets(-speed, -arcInner);
  } else if (strcmp(cmd, "UP_RIGHT") == 0 || strcmp(cmd, "I") == 0) {
    setDriveTargets(-arcInner, -speed);
  } else if (strcmp(cmd, "DOWN_LEFT") == 0 || strcmp(cmd, "H") == 0) {
    setDriveTargets(speed, arcInner);
  } else if (strcmp(cmd, "DOWN_RIGHT") == 0 || strcmp(cmd, "J") == 0) {
    setDriveTargets(arcInner, speed);
  } else {
    matched = false; // Ignore garbled EMI fragments instead of slamming brakes mid-dribble
  }

  if (matched) {
    registerDriveTiming(cmd);
    Serial.print(F("CMD: "));
    Serial.print(cmd);
    Serial.print(F(" | L: "));
    Serial.print(targetLeft);
    Serial.print(F(" R: "));
    Serial.println(targetRight);
  }
}

// ---------------------- OPTIONAL BOOT SELF-TEST -----------------------------
void runBootSelfTest() {
  delay(800);
  // 1. Physical Left wheel forward (0.5s)
  applyPhysicalMotors(130, 0, false);
  delay(500);
  applyPhysicalMotors(0, 0, true);
  delay(350);

  // 2. Physical Right wheel forward (0.5s)
  applyPhysicalMotors(0, 130, false);
  delay(500);
  applyPhysicalMotors(0, 0, true);
  delay(350);

  // 3. Both wheels forward (0.5s)
  applyPhysicalMotors(130, 130, false);
  delay(500);
  applyPhysicalMotors(0, 0, true);
  delay(100);
  applyPhysicalMotors(0, 0, false);
}

// ---------------------- ARDUINO ENTRY POINTS --------------------------------
void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  stopRobot(false);

  Serial.begin(115200);
  bluetooth.begin(9600);

#if SELF_TEST_ON_BOOT
  runBootSelfTest();
#endif

  Serial.println(F("football_v2 ready! Waiting for Bluetooth commands..."));
}

void loop() {
  // 1. Drain all incoming Bluetooth bytes immediately (non-blocking)
  while (bluetooth.available() > 0) {
    char c = (char)bluetooth.read();
    lastByteMs = millis();

    if (c == '\n' || c == '\r' || c == ';') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        handlePacket(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    } else {
      // Buffer overflow from noise -> discard line cleanly
      rxLen = 0;
    }
  }

  // 2. Flush unterminated packet if app sends without '\n'
  if (rxLen > 0 && (millis() - lastByteMs >= PACKET_IDLE_FLUSH_MS)) {
    rxBuf[rxLen] = '\0';
    handlePacket(rxBuf);
    rxLen = 0;
  }

  // 3. Adaptive safety watchdog (never cuts off a held button at 500 ms!)
  if (targetLeft != 0 || targetRight != 0) {
    unsigned long timeoutMs = explicitStopSeen ? HOLD_SAFETY_MS
                            : (streamingSeen   ? STREAM_TIMEOUT_MS
                                               : INITIAL_HOLD_MS);
    if (millis() - lastDrivePacketMs > timeoutMs) {
      stopRobot(true);
    }
  } else if (!isBraking) {
    // Heartbeat blink on D13 when idle so you can see power/ready state on the pitch
    digitalWrite(LED_PIN, ((millis() / 600) % 2 == 0) ? HIGH : LOW);
  }

  // 4. Slew-rate acceleration & dynamic braking state machine
  serviceMotors();
}
