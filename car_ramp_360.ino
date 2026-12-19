// Sequence:
//   1. Drive forward on level ground, then up the ramp.
//   2. Stop on level ground after the ramp for 4 seconds.
//      The LCD shows the ramp angle during this time.
//   3. Rotate 360 degrees on the spot (turn measured with the gyro).
//   4. Stay stopped, LCD still shows the ramp angle.
//
// MPU-6050: VCC/GND to the common supply, SDA -> A4, SCL -> A5.
// The chip must be mounted FLAT (Z axis up or down) so the gyro Z axis
// measures the car turning.
// LCD keypad shield uses D4-D9 and D10 (backlight).
//
// AT POWER-UP: keep the car STILL on LEVEL ground for about 2 seconds.
// That sets the zero angle and the gyro zero.

#include <LiquidCrystal.h>
#include <Wire.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);   // RS, EN, D4, D5, D6, D7
const int LCD_BACKLIGHT = 10;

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

// Safety: if the car has not finished the ramp after this long, it stops
const unsigned long MAX_RUN_MS = 20000;

// =============================================
// STOP ON LEVEL GROUND, THEN 360 DEGREE ROTATION
// =============================================
const unsigned long PAUSE_MS = 4000;          // stop time after the ramp

const int ROTATE_SPEED = 200;                 // wheel speed while spinning (0-255)
const bool ROTATE_CLOCKWISE = true;           // false = counter-clockwise
const float ROTATE_TARGET_DEG = 360.0;
// The car keeps turning a little after the motors stop, so stop this many
// degrees early. Raise it if the car turns MORE than 360, lower it if less.
const float STOP_EARLY_DEG = 15.0;
const unsigned long ROTATE_TIMEOUT_MS = 6000; // safety limit for the rotation

// =============================================
// MPU-6050
// =============================================
const int MPU_ADDR = 0x68;       // 0x69 if the AD0 pin is tied to 5 V

// Which chip axis points to the FRONT of the car: 0 = X, 1 = Y
const int FORWARD_AXIS = 0;

// Change to true if the angle is NEGATIVE while the car climbs
const bool INVERT_ANGLE = false;

const float FILTER = 0.1;        // 0-1, smaller = smoother angle

// Gyro range is set to +-1000 deg/s: 32.8 LSB per deg/s
const float GYRO_LSB_PER_DPS = 32.8;

// =============================================
// RAMP DETECTION
// =============================================
const float RAMP_MIN_DEG = 5.0;               // tilt above this = on the ramp
const unsigned long RAMP_CONFIRM_MS = 300;    // must stay above it this long
const float LEVEL_MIN_DEG = 0.0;              // level ground = tilt from this ...
const float LEVEL_MAX_DEG = 15.0;             // ... up to this
const unsigned long LEVEL_CONFIRM_MS = 125;   // must stay in that range this long

const byte STATE_DRIVING  = 0;   // level ground, then up the ramp
const byte STATE_PAUSE    = 1;   // stopped on level ground for 4 s
const byte STATE_ROTATE   = 2;   // spinning 360 degrees
const byte STATE_FINISHED = 3;   // all done
const byte STATE_TIMEOUT  = 4;   // safety timeout while driving

byte state = STATE_DRIVING;
bool onRamp = false;
unsigned long aboveSince = 0;
unsigned long levelSince = 0;
unsigned long pauseStart = 0;
unsigned long rotateStart = 0;

float angleOffset = 0;           // zero angle measured at startup
float angleNow = 0;              // current smoothed tilt (degrees)
float rampSum = 0;
unsigned long rampCount = 0;
float rampAngle = 0;             // average tilt while on the ramp (degrees)

float gyroBias = 0;              // gyro Z reading while still (deg/s)
float yaw = 0;                   // turned angle during the rotation (degrees)
unsigned long lastGyroUs = 0;

bool readAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                                  // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  uint8_t xh = Wire.read(); uint8_t xl = Wire.read();
  uint8_t yh = Wire.read(); uint8_t yl = Wire.read();
  uint8_t zh = Wire.read(); uint8_t zl = Wire.read();

  ax = (int16_t)((xh << 8) | xl) / 16384.0;          // +-2 g range
  ay = (int16_t)((yh << 8) | yl) / 16384.0;
  az = (int16_t)((zh << 8) | zl) / 16384.0;
  return true;
}

// Tilt of the car's forward axis relative to gravity, in degrees
bool readRawAngle(float &deg) {
  float ax, ay, az;
  if (!readAccel(ax, ay, az)) return false;

  float forwardG = (FORWARD_AXIS == 0) ? ax : ay;
  float otherG = (FORWARD_AXIS == 0) ? sqrt(ay * ay + az * az)
                                      : sqrt(ax * ax + az * az);

  deg = atan2(forwardG, otherG) * 180.0 / PI;
  if (INVERT_ANGLE) deg = -deg;
  return true;
}

// Turning rate around the vertical axis, in deg/s
bool readGyroZ(float &dps) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                                  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2) != 2) return false;

  uint8_t zh = Wire.read(); uint8_t zl = Wire.read();
  dps = (int16_t)((zh << 8) | zl) / GYRO_LSB_PER_DPS;
  return true;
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

// Short active brake (both inputs low, enable high), then release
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

void showLCD() {
  if (state == STATE_PAUSE || state == STATE_FINISHED) {
    // Show the ramp angle
    lcd.setCursor(0, 0);
    lcd.print("Ramp angle:     ");
    lcd.setCursor(0, 1);
    lcd.print(rampAngle, 1);
    lcd.print((char)223);        // degree symbol
    lcd.print("           ");
    return;
  }

  if (state == STATE_ROTATE) {
    lcd.setCursor(0, 0);
    lcd.print("Rotating...     ");
    lcd.setCursor(0, 1);
    lcd.print(fabs(yaw), 0);
    lcd.print((char)223);
    lcd.print("           ");
    return;
  }

  lcd.setCursor(0, 0);
  lcd.print("Now:  ");
  lcd.print(angleNow, 1);
  lcd.print((char)223);
  lcd.print("      ");

  lcd.setCursor(0, 1);
  if (state == STATE_TIMEOUT) {
    lcd.print("Timeout stop    ");
  } else {
    lcd.print("Ramp: ");
    if (rampCount == 0) {
      lcd.print("--");
    } else {
      lcd.print(rampAngle, 1);
      lcd.print((char)223);
    }
    lcd.print("      ");
  }
}

// =============================================
// SETUP / LOOP
// =============================================

unsigned long runStart = 0;
unsigned long lastLCD = 0;

void setup() {
  Serial.begin(9600);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  Stop();

  pinMode(LCD_BACKLIGHT, OUTPUT);
  digitalWrite(LCD_BACKLIGHT, HIGH);
  lcd.begin(16, 2);

  // Wake up the MPU-6050
  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);            // PWR_MGMT_1
  Wire.write(0);
  if (Wire.endTransmission() != 0) {
    lcd.print("MPU-6050 error");
    lcd.setCursor(0, 1);
    lcd.print("check A4 / A5");
    while (true) { }           // do not drive without the sensor
  }

  // Gyro range +-1000 deg/s (fast enough for the spin)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);            // GYRO_CONFIG
  Wire.write(0x10);
  Wire.endTransmission();

  // Zero the angle and the gyro while the car is still on level ground
  lcd.print("Keep car LEVEL");
  lcd.setCursor(0, 1);
  lcd.print("Zeroing sensor..");
  delay(500);

  float sumA = 0, sumG = 0;
  int goodA = 0, goodG = 0;
  for (int i = 0; i < 100; i++) {
    float a, g;
    if (readRawAngle(a)) {
      sumA += a;
      goodA++;
    }
    if (readGyroZ(g)) {
      sumG += g;
      goodG++;
    }
    delay(10);
  }
  if (goodA > 0) angleOffset = sumA / goodA;
  if (goodG > 0) gyroBias = sumG / goodG;

  lcd.clear();
  runStart = millis();
}

void loop() {
  // Read and smooth the tilt
  float raw;
  if (readRawAngle(raw)) {
    angleNow += FILTER * ((raw - angleOffset) - angleNow);
  }

  if (state == STATE_DRIVING) {

    // Average tilt while the car is on the ramp
    if (angleNow > RAMP_MIN_DEG) {
      rampSum += angleNow;
      rampCount++;
      rampAngle = rampSum / rampCount;
    }

    if (!onRamp) {
      // Waiting to start climbing: tilt must stay above RAMP_MIN_DEG
      if (angleNow > RAMP_MIN_DEG) {
        if (aboveSince == 0) aboveSince = millis();
        if (millis() - aboveSince >= RAMP_CONFIRM_MS) onRamp = true;
      } else {
        aboveSince = 0;
      }
    } else {
      // On the ramp: stop once the tilt stays in the level range
      if (angleNow >= LEVEL_MIN_DEG && angleNow <= LEVEL_MAX_DEG) {
        if (levelSince == 0) levelSince = millis();
        if (millis() - levelSince >= LEVEL_CONFIRM_MS) {
          Stop();
          pauseStart = millis();
          state = STATE_PAUSE;
        }
      } else {
        levelSince = 0;
      }
    }

    // Safety timeout
    if (state == STATE_DRIVING && millis() - runStart >= MAX_RUN_MS) {
      Stop();
      state = STATE_TIMEOUT;
    }

    if (state == STATE_DRIVING) {
      forward();
    }

  } else if (state == STATE_PAUSE) {

    // Stopped on level ground for 4 seconds (LCD shows the ramp angle)
    Stop();
    if (millis() - pauseStart >= PAUSE_MS) {
      yaw = 0;
      lastGyroUs = micros();
      rotateStart = millis();
      state = STATE_ROTATE;
      if (ROTATE_CLOCKWISE) {
        setRight(-ROTATE_SPEED);
        setLeft(ROTATE_SPEED);
      } else {
        setRight(ROTATE_SPEED);
        setLeft(-ROTATE_SPEED);
      }
    }

  } else if (state == STATE_ROTATE) {

    // Add up the gyro turning rate to get the turned angle
    float w;
    if (readGyroZ(w)) {
      unsigned long nowUs = micros();
      yaw += (w - gyroBias) * ((nowUs - lastGyroUs) / 1000000.0);
      lastGyroUs = nowUs;
    }

    if (fabs(yaw) >= ROTATE_TARGET_DEG - STOP_EARLY_DEG ||
        millis() - rotateStart >= ROTATE_TIMEOUT_MS) {
      brake();
      state = STATE_FINISHED;
    }

  } else {
    Stop();   // finished or timeout: stay stopped
  }

  // LCD refresh every 200 ms
  if (millis() - lastLCD >= 200) {
    lastLCD = millis();
    showLCD();

    Serial.print("angle ");
    Serial.print(angleNow, 1);
    Serial.print("  ramp ");
    Serial.print(rampAngle, 1);
    Serial.print("  yaw ");
    Serial.print(yaw, 1);
    Serial.print("  state ");
    Serial.println(state);
  }

  // Short loop delay, shorter while spinning so the turn is measured finely
  delay(state == STATE_ROTATE ? 2 : 10);
}
