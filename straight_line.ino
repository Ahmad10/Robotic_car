// Car moves forward only (Arduino Uno + L298N)
// Channel A = RIGHT motors (OUT1 / OUT2)
const int ENA = 3; // PWM
const int IN1 = 2;
const int IN2 = A1;
// Channel B = LEFT motors (OUT3 / OUT4)
const int ENB = 11; // PWM
const int IN3 = A2;
const int IN4 = A3;
// Speed 0-255 (120 = medium-low, 255 = full)
const int SPEED = 120;
void setup() {
pinMode(ENA, OUTPUT);
pinMode(IN1, OUTPUT);
pinMode(IN2, OUTPUT);
pinMode(ENB, OUTPUT);
pinMode(IN3, OUTPUT);
pinMode(IN4, OUTPUT);
// Right motors forward
digitalWrite(IN1, HIGH);
digitalWrite(IN2, LOW);
// Left motors forward
digitalWrite(IN3, HIGH);
digitalWrite(IN4, LOW);
analogWrite(ENA, SPEED);
analogWrite(ENB, SPEED);
}
void loop() {
// nothing: the car keeps driving forward
}
