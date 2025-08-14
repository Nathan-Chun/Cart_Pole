#include <BasicLinearAlgebra.h>
#include <math.h>
#include <Wire.h>

int receivedData = 0;

// Motor Encoder pins
const int Am = 2;
const int Bm = 3;

float theta = 0, dTheta = 0;
float totalM = 0;
float dtotalM = 0;

unsigned long lastTime =0;
float lastM = 0;

//Boolean to turn control on after pendulum set at 0
bool controlEnabled = false;

// Gain Matrix from Matlab sim
BLA::Matrix<1,4> K;

// Make count variable volatile so program doesn't optimize it
// eg. program won't cache it and assume it doesn't change 
// Forces program to check value of count everytime it's used
volatile int count_m = 0;
#define readAm digitalRead(Am)
#define readBm digitalRead(Bm)


// Conversion to meters
const float countsPerMeter = 600/(0.156*PI);

//Motor control pins
const int AIN1 = 7;
const int AIN2 = 6;
const int PWMA = 5;
const int STBY = 4;

float Fmotor = 0;

void setup() {
  // Join I2C bus as master
  Wire.begin();

  Serial.begin(9600);

  // Initialize gain matrix
  // K = {-10.000, 29.2319, -8.0661, 4.4080};
  K = {-10.000/3, 29.2319/3, -8.0661/4, 4.4080/4};

  // Motor Encoder pins
  pinMode(Am, INPUT_PULLUP);
  pinMode(Bm, INPUT_PULLUP);
 

  // Interrupt pins for efficient pin monitoring
  // Interrupt if pin A or B change from HIGH to LOW
  // Call isrA or isrB when interrupt
  attachInterrupt(digitalPinToInterrupt(Am), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Bm), isrB, CHANGE);

  // Set motor control pins as output
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(STBY, OUTPUT);

  // Enable motor driver 
  digitalWrite(STBY, HIGH);
}

void loop() {

  // Request 2 bytes from slave at address 0x08
  Wire.requestFrom(0x08, 8);

  // Store theta and dtheta from slave arduino
  if(Wire.available() >= 8){
    byte buf[8];
    for (int i=0; i<8; ++i){
      buf[i] = Wire.read();
      memcpy(&theta, &buf[0], 4);
      
    }
    memcpy(&theta, &buf[0], 4);
    memcpy(&dTheta, &buf[4], 4);

    // Serial.print("Theta: "); Serial.print(theta); Serial.print( "rad\t");
    // Serial.print("dTheta: "); Serial.print(dTheta); Serial.println(" rad/s\n");

    if(!controlEnabled && abs(theta) < 0.1){
      controlEnabled = true;
      Serial.println("Control enabled");
    }
  }

  static int lastCount_m = 0;
  int protectedCount_m;

  // Disable interrupts when recording counts
  noInterrupts();
  protectedCount_m = count_m;
  interrupts();

  unsigned long now = micros();

  if (controlEnabled && protectedCount_m != lastCount_m){
    // Conversions to meters
    totalM = protectedCount_m/countsPerMeter;
    float dt = (now - lastTime)/1e6;
    if (dt>0){
      dtotalM = (totalM - lastM)/dt;
    }
    lastTime = now;
    lastM = totalM;

    Serial.print("Theta: "); Serial.print(theta); Serial.print( "rad\t");
    Serial.print("dTheta: "); Serial.print(dTheta); Serial.println(" rad/s\n");
    Serial.print("totalM:"); Serial.print(totalM); Serial.print(" m\t");
    Serial.print("dtotalM: "); Serial.print(dtotalM); Serial.print(" m/s\n");

    lastCount_m = protectedCount_m;
    
    // Desired State Vector
    BLA::Matrix<4,1> xDes;
    xDes.Fill(0);

    // State Vector
    BLA::Matrix<4,1> x;
    x.Fill(0);
    x = {totalM, theta, dtotalM, dTheta};

    Serial.print("x: [");
    Serial.print(totalM);
    Serial.print(", ");
    Serial.print(dtotalM);
    Serial.print(", ");
    Serial.print(theta);
    Serial.print(", ");
    Serial.print(dTheta);
    Serial.println("]");

    // Command force with lqr gain K
    Fmotor = (K*x)(0);
    // Convert Fmotor to pwm (will have to empirically find)
    int pwm = constrain(abs(Fmotor/0.005), 0, 255);

    Serial.print("PWM: ");
    Serial.println(pwm);
    Serial.print("Fmtor: ");
    Serial.println(Fmotor);

    if (Fmotor >0){
      motorForward(pwm);
    } else if (Fmotor <0){
      motorBackward(pwm);
    } else{
      motorStop();
    }
  }

}

// Encoder Interrupt Service Routines ISRs
// Manages count magnitude and direction updates 
void isrA(){
  if (readBm == readAm){
    count_m++;
  } else{
    count_m--;
  }
}

void isrB(){
  if (readAm != readBm){
    count_m++;
  } else{
    count_m--;
  }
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