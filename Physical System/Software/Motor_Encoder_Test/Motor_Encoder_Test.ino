//Encoder
const int pinA = 2;
const int pinB = 3;
volatile int count = 0;
#define readA digitalRead(pinA)
#define readB digitalRead(pinB)
const float counts_per_meter = 2400/(0.0156*PI);

//Desired pos
const int des = 0.5;

float total_meters = 0;

// Motor control pins
const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 5;
const int STBY = 4;

void setup() {
  Serial.begin(9600);

  //Encoder pins
  pinMode(pinA, INPUT_PULLUP);
  pinMode(pinB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(pinA), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinB), isrB, CHANGE);

  // Set all the motor control pins to output
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(STBY, OUTPUT);

  // Enable the motor driver (not in standby)
  digitalWrite(STBY, HIGH);
}

void loop() {
  static int lastCount = 0;
  int protectedCount;

  noInterrupts();
  protectedCount = count;
  interrupts();

  if (protectedCount != lastCount){
    total_meters = protectedCount / counts_per_meter;

    // Serial.print(feet);
    // Serial.print(" feet ");
    Serial.print(total_meters);
    Serial.println(" m");

    lastCount = protectedCount;
  }

  const float tol = 0.005;

  if (total_meters<des - tol){
    motorForward(125);
  }else if (total_meters>des + tol){
    motorBackward(125);
  }
  else{
    motorStop();
  }
  delay(10);

  // // Run motor forward at half speed
  // motorForward(128);  // PWM value between 0–255
  // delay(3000);

  // // Stop motor
  // motorStop();
  // delay(1000);

  // // Run motor backward at full speed
  // motorBackward(255);
  // delay(3000);

  // // Stop motor
  // motorStop();
  // delay(1000);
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

// === Encoder ISRs ===
void isrA() {
  if (readB == readA) {
    count++;
  } else {
    count--;
  }
}

void isrB() {
  if (readA != readB) {
    count++;
  } else {
    count--;
  }
}