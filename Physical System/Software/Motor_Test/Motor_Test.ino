// Motor control pins
const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 5;
const int STBY = 4;

void setup() {
  // put your setup code here, to run once:
  // Set all the motor control pins to output
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(STBY, OUTPUT);

  // Enable the motor driver (not in standby)
  digitalWrite(STBY, HIGH);
  motorForward(255);  // PWM value between 0–255
  delay(1000);
  motorStop();
}

void loop() {
  // put your main code here, to run repeatedly:
  // Run motor forward at half speed
  // motorForward(255);  // PWM value between 0–255
  // delay(1000);

  // // Stop motor
  // motorStop();
  // delay(500);

  // // Run motor backward at full speed
  // motorBackward(255);
  // delay(1000);

  // // Stop motor
  // motorStop();
  // delay(500);
}


// Motor control functions
void motorForward(int speed) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, speed);
}

void motorBackward(int speed) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, speed);
}

void motorStop() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}