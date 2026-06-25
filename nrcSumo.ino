
#include <PID_v1.h>
#include <ESC.h>
#include <MPU6050_light.h>
#include <Wire.h>
#include <Servo.h>
#define startDist 1
#define startTrig 5
#define motorRpin 12
#define motorLpin 11
#define transPin                // servo
#define trigPin 29               // switch read
#define gnd 31   
                // switch ground
ESC lESC(12, 1000, 2000, 1495);  // (pin, min val, max val, neutral val)
ESC rESC(11, 1000, 2000, 1495); // (pin, min val, max val, neutral val)
Servo trans; // transmission servo

MPU6050 mpu(Wire);     // initiates gyro
int dir;               // comepensates for deadzones from gears
int spinSpeed = 1495;  // neutral setting, unused

// either 1 of 0, 1 if sensor detects something within range
int flVal;
int fmlVal;
int fmVal;
int fmrVal;
int frVal;
int bVal;
int rVal;
int lVal;
int toggle;  // switch for start

//pid control for inital rotation of robot
double aSetpoint, aInput, aOutput;
double aKp = 1, aKi = 0, aKd = .105;
PID anglePID(&aInput, &aOutput, &aSetpoint, aKp, aKi, aKd, DIRECT);


float targetAngle;
float currentAngle;

//reads the digital signal from nanos on if sensor is in range
void receiveData() {
  frVal = digitalRead(3);
  fmrVal = digitalRead(9);
  fmVal = digitalRead(10);
  flVal = digitalRead(8);
  fmlVal = digitalRead(49);
  lVal = digitalRead(47);
  bVal = digitalRead(7);
  rVal = digitalRead(6);
}

// returns an angle measurement for input of angle pid based off which sensor is in range(64cm) 
void compareStart() {
  if (fmVal == startDist) {
    targetAngle = currentAngle;
    Serial.println(targetAngle);
    Serial.println("front");
  } else if (rVal != startDist && fmVal != startDist && bVal != startDist) {  // left sensor is broken
    targetAngle = currentAngle + 90;
    Serial.println(targetAngle);
    Serial.println("left");
  } else if (bVal == startDist) {
    targetAngle = currentAngle;
    Serial.println(targetAngle);
    Serial.println("back");
  } else if (rVal == startDist) {
    targetAngle = currentAngle - 90;
    Serial.println(targetAngle);
    Serial.println("right");
  } else {
  }
}
void setup() {
  Wire.begin();
  Serial.begin(112500);
  Serial.println("im turned on");

  byte gyroStat = mpu.begin();
  while (gyroStat != 0) {
    Serial.println("no gyro");
  }

  Serial.println("gyro is on");
  mpu.calcOffsets();
  // switch config
  pinMode(29, INPUT_PULLUP);
  pinMode(31, OUTPUT);
  digitalWrite(31, LOW);
  toggle = digitalRead(trigPin);

  rESC.arm();
  lESC.arm();
  delay(1000);
  Serial.println("armed");  // most of these prints were just so I could see things moving along

  anglePID.SetOutputLimits(-225, 225);  // the outputs were kept low to avoid breaking things, max is closer to 500 for full speed

pinMode(10, INPUT);
pinMode(6, INPUT);
pinMode(7, INPUT);
pinMode(9, INPUT);
pinMode(3, INPUT);
pinMode(8, INPUT);
pinMode(49, INPUT);
pinMode(47, INPUT);
Serial.println("pins set");
toggle = digitalRead(trigPin);
while (toggle == 1) {
  toggle = digitalRead(trigPin);
  Serial.println("stopped");
}
receiveData();
delay(10);
compareStart();
Serial.println(targetAngle);
aSetpoint = targetAngle;
mpu.update();
Serial.println("current" + String(mpu.getAngleZ()));
delay(100);
anglePID.SetMode(AUTOMATIC);
mpu.update();
currentAngle = mpu.getAngleZ();
delay(5000);
if (targetAngle != currentAngle) {
  mpu.update();
  // compensates for deadzones caused by gear friction
  if (targetAngle > 0) {
    dir = -28;
  } else if (targetAngle < 0) {
    dir = 28;
  }
  delay(100);

  mpu.update();
  currentAngle = mpu.getAngleZ();
  receiveData();
  if (fmVal == 1) {
    while (fmVal == 1) {
      for (int i = 0; i < 500; i++) {
        lESC.speed(1495 - (.88 * i));
        // bc of gears the motors run opposite each other, so to go forward / backward one motor is in reverse setting
        // ESC reverse is naturally slower so we compensate with code
        rESC.speed(1495 + i);
        delay(1);
        receiveData();
      }
    }
  }
  if (bVal == 1) {
    while (bVal == 1) {
      for (int i = 0; i < 500; i++) {
        lESC.speed(1495 + (.88 * i));
        rESC.speed(1495 - i);
        delay(1);
        receiveData();
      }
    }
  }
  while (targetAngle != currentAngle) {
    mpu.update();
    currentAngle = mpu.getAngleZ();
    aInput = currentAngle;
    Serial.print(aInput);
    Serial.print(" ");
    anglePID.Compute();
    Serial.println(aOutput);
    rESC.speed(1495 - dir + aOutput);
    lESC.speed(1495 - dir + aOutput);
    receiveData();
    while (fmVal == 1) {
      receiveData();
      for (int i = 0; i < 500; i++) {
        lESC.speed(1495 - (.88 * i));
        rESC.speed(1495 + i);
        delay(1);
        Serial.println("front");
      }
    }
  }
}
}
void loop() {
  // basically a debug mode on sensors
  mpu.update();
  receiveData();
  Serial.print(frVal);
  Serial.print(fmrVal);
  Serial.print(fmVal);
  Serial.print(fmlVal);
  Serial.print(flVal);
  Serial.print(rVal);
  Serial.println(bVal);
}
