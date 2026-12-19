// Remote controlled car using an HC-05 on the Arduino's hardware serial port
// (D0 = RX, D1 = TX), controlled from an Android phone app.
//
// WIRING:
//   HC-05 TXD -> Arduino D0 (RX)
//   HC-05 RXD <- Arduino D1 (TX)
//   HC-05 VCC -> 5 V, GND -> GND
//   L298N: ENA D3, IN1 D2, IN2 A1 (right wheels, OUT1/OUT2)
//          ENB D11, IN3 A2, IN4 A3 (left wheels, OUT3/OUT4)
//
// IMPORTANT: D0 and D1 are also used by the USB cable. Unplug the HC-05's
// TXD and RXD wires from D0 / D1 while uploading, then plug them back in.
//
// Commands (one character each, upper or lower case):
//   F forward      B backward     L spin left     R spin right
//   G forward-left I forward-right H back-left     J back-right
//   S stop         0-9, q = speed level (0 = slowest, q = fastest)
//
// LCD keypad shield uses D4-D9 and D10 (backlight).

#include <LiquidCrystal.h>

const long BT_BAUD = 9600;             // HC-05 default data baud rate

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

// Speed 0-255. Speed levels 0..10 are spread between MIN_SPEED and 255.
const int MIN_SPEED = 100;       // slowest speed (lower may stall the motors)
int speedLevel = 7;              // starting speed level (0-10)
int speedPWM = 0;

// Kick-start: a short burst so the wheels start from a standstill
const int KICK_SPEED = 150;
const unsigned long KICK_MS = 80;

// Stop automatically if no command arrives for this long (ms).
// 0 = off. Only use it if your app keeps sending the command while a button
// is held, otherwise the car will stop by itself.
const unsigned long FAILSAFE_MS = 0;

// =============================================
// MOTORS
// =============================================

// speed > 0 forward, speed < 0 backward, 0 stopped.
// The enable (PWM) pin is switched off while the direction pins change.
void setRight(int speed) {
  analogWrite(ENA, 0);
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
  analogWrite(ENB, 0);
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

void Stop() {
  moving = false;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// Drive the two sides with signed speeds (positive = forward)
void drive(int leftCmd, int rightCmd) {
  if (leftCmd == 0 && rightCmd == 0) {
    Stop();
    return;
  }
  if (!moving) {
    // Kick-start from a standstill
    setLeft(leftCmd > 0 ? KICK_SPEED : (leftCmd < 0 ? -KICK_SPEED : 0));
    setRight(rightCmd > 0 ? KICK_SPEED : (rightCmd < 0 ? -KICK_SPEED : 0));
    delay(KICK_MS);
    moving = true;
  }
  setLeft(leftCmd);
  setRight(rightCmd);
}

// =============================================
// COMMANDS
// =============================================

const char* commandName(char c);   // defined further down

char lastCmd = 'S';
unsigned long lastCmdAt = 0;
bool lcdDirty = true;

void updateSpeed() {
  speedPWM = MIN_SPEED + (255 - MIN_SPEED) * speedLevel / 10;
}

void applyCommand(char c) {
  int s = speedPWM;
  int h = speedPWM / 2;     // slower side when curving

  switch (c) {
    case 'F': drive( s,  s); break;   // forward
    case 'B': drive(-s, -s); break;   // backward (all wheels back)
    case 'L': drive(-s,  s); break;   // spin left (left wheels back, right forward)
    case 'R': drive( s, -s); break;   // spin right (right wheels back, left forward)
    case 'G': drive( h,  s); break;   // forward-left
    case 'I': drive( s,  h); break;   // forward-right
    case 'H': drive(-h, -s); break;   // back-left
    case 'J': drive(-s, -h); break;   // back-right
    case 'S': Stop();        break;   // stop
    default: return;                  // unknown character: ignore
  }
  lastCmd = c;
  lcdDirty = true;
}

const char* commandName(char c) {
  switch (c) {
    case 'F': return "Forward";
    case 'B': return "Backward";
    case 'L': return "Left";
    case 'R': return "Right";
    case 'G': return "Fwd-Left";
    case 'I': return "Fwd-Right";
    case 'H': return "Back-Left";
    case 'J': return "Back-Right";
    default:  return "Stop";
  }
}

void handleChar(char c) {
  if (c >= '0' && c <= '9') {
    speedLevel = c - '0';
    updateSpeed();
    applyCommand(lastCmd);     // use the new speed right away
    lcdDirty = true;
  } else if (c == 'q' || c == 'Q') {
    speedLevel = 10;
    updateSpeed();
    applyCommand(lastCmd);
    lcdDirty = true;
  } else {
    if (c >= 'a' && c <= 'z') c = c - 32;   // accept lower case
    applyCommand(c);
  }
}

// =============================================
// LCD
// =============================================

void showLCD() {
  lcd.setCursor(0, 0);
  lcd.print("Cmd: ");
  lcd.print(commandName(lastCmd));
  lcd.print("       ");

  lcd.setCursor(0, 1);
  lcd.print("Speed: ");
  lcd.print(speedPWM);
  lcd.print("      ");
}

// =============================================
// SETUP / LOOP
// =============================================

void setup() {
  Serial.begin(BT_BAUD);       // hardware serial: D0 (RX) and D1 (TX)

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  Stop();

  updateSpeed();

  pinMode(LCD_BACKLIGHT, OUTPUT);
  digitalWrite(LCD_BACKLIGHT, HIGH);
  lcd.begin(16, 2);
  lcd.print("Bluetooth car");
  lcd.setCursor(0, 1);
  lcd.print("Ready");
  delay(1000);
  lcd.clear();

  lastCmdAt = millis();
}

void loop() {
  // Read every character the phone has sent
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;   // ignore line endings
    lastCmdAt = millis();
    handleChar(c);
  }

  // Optional failsafe: stop if the phone went quiet
  if (FAILSAFE_MS > 0 && moving && millis() - lastCmdAt >= FAILSAFE_MS) {
    Stop();
    lastCmd = 'S';
    lcdDirty = true;
  }

  if (lcdDirty) {
    lcdDirty = false;
    showLCD();
  }
}
