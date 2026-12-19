// The car drives forward and stops when an obstacle is in front of it.
// It drives again when the obstacle is gone (set STAY_STOPPED = true to
// stay stopped for good).
//
// Ultrasonic sensor HC-SR04: VCC -> 5 V, GND -> GND, TRIG -> D12, ECHO -> D13.
// LCD keypad shield uses D4-D9 and D10 (backlight).

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // RS, EN, D4, D5, D6, D7
const int LCD_BACKLIGHT = 10;

// Ultrasonic sensor
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// Channel A = RIGHT motors (OUT1 / OUT2)
const int ENA = 3;    // PWM
const int IN1 = 2;
const int IN2 = A1;

// Channel B = LEFT motors (OUT3 / OUT4)
const int ENB = 11;   // PWM
const int IN3 = A2;
const int IN4 = A3;

// Speeds 0-255
int M1_Speed = 255;              // forward speed, right motors (channel A)
int M2_Speed = 255;              // forward speed, left motors (channel B)

// Kick-start: a short burst so the wheels start from a standstill
const int KICK_SPEED = 150;
const unsigned long KICK_MS = 80;

// =============================================
// OBSTACLE DETECTION
// =============================================
const float STOP_DISTANCE_CM   = 25.0;   // stop when an object is this close or closer
const float RESUME_DISTANCE_CM = 30.0;   // drive again when it is farther than this
const byte  CONFIRM_READINGS   = 2;      // readings in a row needed to change state
const unsigned long MEASURE_EVERY_MS = 60;

// true = after the first stop, never drive again
const bool STAY_STOPPED = false;

// Distance to the nearest object in front, in cm. Returns -1 if no echo.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000);  // 25 ms = about 4 m
  if (duration == 0) return -1;
  return duration * 0.0343 / 2.0;
}

// =============================================
// MOTORS
// =============================================

// speed > 0 forward, speed < 0 backward, 0 stopped
void setRight(int speed) {
  if (speed >= 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    speed = -speed;
  }
  analogWrite(ENA, speed);
}

void setLeft(int speed) {
  if (speed >= 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    speed = -speed;
  }
  analogWrite(ENB, speed);
}

bool moving = false;

void forward() {
  if (!moving) {
    setRight(KICK_SPEED);
    setLeft(KICK_SPEED);
    delay(KICK_MS);
    moving = true;
  }
  setRight(M1_Speed);
  setLeft(M2_Speed);
}

void Stop() {
  moving = false;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Short active brake (both inputs low, enable high), then release.
// Stops the car faster than just cutting the power.
void brake() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(150);
  Stop();
}

// =============================================
// LCD
// =============================================

float lastDistance = -1;
bool blocked = false;

void showLCD() {
  lcd.setCursor(0, 0);
  lcd.print("Dist: ");
  if (lastDistance < 0) {
    lcd.print("---");
  } else {
    lcd.print(lastDistance, 1);
  }
  lcd.print(" cm      ");

  lcd.setCursor(0, 1);
  lcd.print(blocked ? "OBSTACLE - STOP " : "Driving         ");
}

// =============================================
// SETUP / LOOP
// =============================================

unsigned long lastMeasure = 0;
unsigned long lastLCD = 0;
byte closeCount = 0;     // readings in a row that say "obstacle"
byte clearCount = 0;     // readings in a row that say "clear"
bool stoppedForGood = false;

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  Stop();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(LCD_BACKLIGHT, OUTPUT);
  digitalWrite(LCD_BACKLIGHT, HIGH);
  lcd.begin(16, 2);
  lcd.print("Obstacle stop");
  delay(1000);
  lcd.clear();
}

void loop() {
  // Measure the distance every 60 ms
  if (millis() - lastMeasure >= MEASURE_EVERY_MS) {
    lastMeasure = millis();
    lastDistance = readDistanceCm();

    bool tooClose = (lastDistance > 0 && lastDistance <= STOP_DISTANCE_CM);
    // "No echo" (-1) counts as clear: nothing within range
    bool farEnough = (lastDistance < 0 || lastDistance > RESUME_DISTANCE_CM);

    if (!blocked) {
      if (tooClose) {
        if (closeCount < 255) closeCount++;
      } else {
        closeCount = 0;
      }
      if (closeCount >= CONFIRM_READINGS) {
        blocked = true;
        closeCount = 0;
        clearCount = 0;
        brake();
        if (STAY_STOPPED) stoppedForGood = true;
      }
    } else if (!stoppedForGood) {
      if (farEnough) {
        if (clearCount < 255) clearCount++;
      } else {
        clearCount = 0;
      }
      if (clearCount >= CONFIRM_READINGS) {
        blocked = false;
        clearCount = 0;
      }
    }
  }

  // Drive forward unless something is in the way
  if (blocked) {
    Stop();
  } else {
    forward();
  }

  // LCD refresh every 200 ms
  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    showLCD();

    Serial.print("distance ");
    Serial.print(lastDistance, 1);
    Serial.print(" cm  ");
    Serial.println(blocked ? "STOPPED" : "DRIVING");
  }

  delay(5);
}
