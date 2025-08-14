const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 5;
const int STBY = 4;

void setup() {
  // put your setup code here, to run once:
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(STBY, OUTPUT);

  // Start Motor Driver
  digitalWrite(STBY, HIGH);
}

void loop() {
  // put your main code here, to run repeatedly:
  // Run motor forward at 0.5 speed
  motorForward(128);  // PWM value between 0–255
  delay(3000);

  motorStop();
  delay(1000);

  motorBackward(255);
  delay(3000);

  motorStop();
  delay(1000);
}

// Motor control functions
void motorForward(int speed) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, speed);
}

void motorBackward(int speed){
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, speed);
}

void motorStop(){
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}
