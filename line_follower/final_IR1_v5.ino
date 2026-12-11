// Line follower v5 - Arduino Uno + L298N + 3 IR sensors (left, middle, right)
// Ready to follow the line out of the box (TEST_MODE 0).

#define TEST_MODE 0      // 0 = follow line, 1 = motor/sensor self-test
#define BLACK HIGH       // HIGH = black (sensor's second green LED turns OFF on black tape)

// Motor pins matched to your wiring from the test video:
// - Left wheel  is on L298N channel B (pins 9, 10, enable 6)
// - Right wheel is on L298N channel A (pins 8, 7, enable 5; 7/8 swapped so + rolls forward)
const int LEFT_IN1  = 6;
const int LEFT_IN2  = 7;
const int LEFT_EN   = 5;

const int RIGHT_IN1 = 8;
const int RIGHT_IN2 = 9;
const int RIGHT_EN  = 10;

// Extra direction flip if you ever rewire a motor later (0 = normal, 1 = flip)
#define LEFT_REVERSED  0
#define RIGHT_REVERSED 0

// Sensors (looking from behind the robot facing forward)
const int LIR = 2;       // left sensor
const int MIR = 3;       // middle sensor
const int RIR = 4;       // right sensor

// Speeds (0-255) tuned for your motors on the smooth vinyl track
const int SPEED     = 115;  // straight speed
const int TURN_FAST = 130;  // outer wheel forward speed in a turn
const int TURN_BACK = 100;  // inner wheel reverse speed in a sharp turn / search

// Stop when all 3 sensors stay on black for at least 40 ms (the black finish square)
const unsigned long STOP_BOX_MS = 40;

int lastSeen = 0;                 // -1 = line last seen on left, 1 = right, 0 = middle
unsigned long allBlackStart = 0;  // time when all 3 sensors entered black

// left = left wheel, right = right wheel, range -255..255 (positive = forward)
void drive(int left, int right) {
  if (LEFT_REVERSED)  left  = -left;
  if (RIGHT_REVERSED) right = -right;

  digitalWrite(LEFT_IN1, left > 0 ? HIGH : LOW);
  digitalWrite(LEFT_IN2, left < 0 ? HIGH : LOW);
  analogWrite(LEFT_EN, constrain(abs(left), 0, 255));

  digitalWrite(RIGHT_IN1, right > 0 ? HIGH : LOW);
  digitalWrite(RIGHT_IN2, right < 0 ? HIGH : LOW);
  analogWrite(RIGHT_EN, constrain(abs(right), 0, 255));
}

void printSensors() {
  Serial.print("Left(pin ");     Serial.print(LIR); Serial.print("): "); Serial.print(digitalRead(LIR));
  Serial.print("  Middle(pin "); Serial.print(MIR); Serial.print("): "); Serial.print(digitalRead(MIR));
  Serial.print("  Right(pin ");  Serial.print(RIR); Serial.print("): "); Serial.println(digitalRead(RIR));
}

void setup() {
  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(LEFT_EN, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT);
  drive(0, 0);

  pinMode(LIR, INPUT);
  pinMode(MIR, INPUT);
  pinMode(RIR, INPUT);

  Serial.begin(9600);
#if !TEST_MODE
  delay(500);  // short pause after flipping the power switch so your hand is clear
#endif
}

void loop() {
#if TEST_MODE
  Serial.println("LEFT wheel only - must roll FORWARD");
  drive(150, 0);     delay(1500);
  drive(0, 0);       delay(500);

  Serial.println("RIGHT wheel only - must roll FORWARD");
  drive(0, 150);     delay(1500);
  drive(0, 0);       delay(500);

  Serial.println("BOTH wheels - robot must go STRAIGHT");
  drive(150, 150);   delay(1500);
  drive(0, 0);

  Serial.println("Slide black tape under each sensor...");
  for (int i = 0; i < 30; i++) {
    printSensors();
    delay(100);
  }
#else
  bool L = (digitalRead(LIR) == BLACK);
  bool M = (digitalRead(MIR) == BLACK);
  bool R = (digitalRead(RIR) == BLACK);

  if (L && M && R) {
    if (allBlackStart == 0) {
      allBlackStart = millis();
    }
    if (millis() - allBlackStart >= STOP_BOX_MS) {
      drive(0, 0);                    // reached the black finish square: stop
    } else {
      drive(SPEED, SPEED);
    }
    return;
  }

  allBlackStart = 0;

  if (M && !L && !R) {
    drive(SPEED, SPEED);              // centered on the line: straight
    lastSeen = 0;
  }
  else if (L && !R) {
    drive(-TURN_BACK, TURN_FAST);     // line on left (or 90-deg left corner): pivot left
    lastSeen = -1;
  }
  else if (R && !L) {
    drive(TURN_FAST, -TURN_BACK);     // line on right (or 90-deg right / U-turn): pivot right
    lastSeen = 1;
  }
  else if (L && R) {
    drive(SPEED, SPEED);              // split reading: keep straight
  }
  else {
    // All white: if line was last seen on a side sensor, keep pivoting back to middle;
    // if it just slipped into the gap beside the middle sensor, keep rolling straight.
    if (lastSeen < 0)      drive(-TURN_BACK, TURN_FAST);
    else if (lastSeen > 0) drive(TURN_FAST, -TURN_BACK);
    else                   drive(SPEED, SPEED);
  }
#endif
}
