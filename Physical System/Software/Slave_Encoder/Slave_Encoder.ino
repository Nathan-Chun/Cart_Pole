#include <BasicLinearAlgebra.h>
#include <math.h>
#include <Wire.h>

// Pendulum Encoder pins
const int Ap = 2;
const int Bp = 3;

volatile int count_p = 0;
#define readAp digitalRead(Ap)
#define readBp digitalRead(Bp)

// Conversion to meters for 600p/r encoder
const float countsPerRad_p = 2400/(2*PI);

float totalRad = 0;
float dTheta = 0;

unsigned long lastTime = 0;
float lastRad = 0;

void setup() {
  Serial.begin(9600);
  // Join I2C bus as slave address 0x08
  Wire.begin(0x08);
  // Function to send data when requested
  Wire.onRequest(sendData);

  pinMode(Ap, INPUT_PULLUP);
  pinMode(Bp, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(Ap), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Bp), isrB, CHANGE);

}

void loop() {
  static int lastCount_p = 0;
  int protectedCount_p;

  noInterrupts();
  protectedCount_p = count_p;
  interrupts();

  unsigned long now = millis();

  if (protectedCount_p != lastCount_p){
    // Conversions to meters
    totalRad = protectedCount_p/countsPerRad_p;

    float dt = (now - lastTime)/1000.0;
    if (dt>0){
      dTheta = (totalRad - lastRad)/dt;
    }
    lastTime = now;
    lastRad = totalRad;

    lastCount_p = protectedCount_p;
    Serial.print("Theta:"); Serial.print(totalRad); Serial.print(" rad\t");
    Serial.print("dTheta: "); Serial.print(dTheta); Serial.print(" rad/s\n");
  }

}

// Encoder Interrupt Service Routines ISRs
// Manages count magnitude and direction updates 
void isrA(){
  if (readBp == readAp){
    count_p++;
    // Serial.print(count_p);
  } else{
    count_p--;
  }
}

void isrB(){
  if (readAp != readBp){
    count_p++;
    // digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  } else{
    count_p--;
  }
}

void sendData(){
  float theta_snapshot, dtheta_snapshot;

  noInterrupts();
  theta_snapshot = totalRad;
  dtheta_snapshot = dTheta;
  interrupts();

  //send as 2 bytes
  Wire.write((uint8_t*)&theta_snapshot, sizeof(theta_snapshot));
  Wire.write((uint8_t*)&dtheta_snapshot, sizeof(dtheta_snapshot));
}