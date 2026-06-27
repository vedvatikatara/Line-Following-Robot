#include <AFMotor.h>
#include <Wire.h>
#include "Adafruit_TCS34725.h"

// ===== MOTOR =====
AF_DCMotor leftMotor1(1);
AF_DCMotor rightMotor1(2);
AF_DCMotor rightMotor2(3);
AF_DCMotor leftMotor2(4);

// ===== IR SENSORS =====
int s1 = A0;
int s2 = A1;
int s3 = A2;
int s4 = A3;

// ===== SPEED =====
int baseSpeed = 70;
int maxSpeed = 120;
int gapSpeed = 40;

// ===== PID =====
float Kp = 24;
float Ki = 0;
float Kd = 16 ;

int error = 0;
int lastError = 0;
float integral = 0;

// ===== GAP =====
unsigned long gapStart = 0;
unsigned long whiteStart = 0;
bool gapMode = false;

// ===== COLOR SENSOR =====
Adafruit_TCS34725 tcs =
Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);

bool redDetected = false;
bool greenDetected = false;

void setup()
{
  pinMode(s1, INPUT);
  pinMode(s2, INPUT);
  pinMode(s3, INPUT);
  pinMode(s4, INPUT);

  Serial.begin(9600);

  if (!tcs.begin())
  {
    Serial.println("Color sensor not found");
    while (1);
  }

  delay(3000);
}

void loop()
{
  readColor();

  // ===== RED = IGNORE =====
  static int redCount=0;
  if (redDetected)
    redCount++;
  else
  redCount =0;
  if (redCount >3)
  {
    driveForward();
    return;
  }
  // if (redDetected)
  // {
  //   driveForward();   // treat red like blank space
  //   return;
  // }

  // ===== NORMAL LINE FOLLOWING =====
  followLine();
}

//////////////////////////////////////////////////////
//// COLOR DETECTION
//////////////////////////////////////////////////////

void readColor()
{
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  redDetected = false;
  greenDetected = false;

  if (r > g * 1.4 && r > b * 1.4)
  {
    redDetected = true;
  }

  if (g > r * 1.3 && g > b * 1.3)
  {
    greenDetected = true;
  }
}

//////////////////////////////////////////////////////
//// NORMAL PID LINE FOLLOWING
//////////////////////////////////////////////////////

void followLine()
{
  int v1 = digitalRead(s1);
  int v2 = digitalRead(s2);
  int v3 = digitalRead(s3);
  int v4 = digitalRead(s4);

  error = 0;
  int activeSensors = 0;

  if (v1 == LOW) { error += -15; activeSensors++; }
  if (v2 == LOW) { error += -8; activeSensors++; }
  if (v3 == LOW) { error += +8; activeSensors++; }
  if (v4 == LOW) { error += +15; activeSensors++; }

  // if (activeSensors == 0)
  // {
  //   integral = 0;

  //   if (!gapMode)
  //   {
  //     gapMode = true;
  //     gapStart = millis();
  //   }

  //   recoverFromGap();
  //   return;
  // }
  // else
  // {
  //   gapMode = false;
  // }
  if (activeSensors == 0)
{
  integral = 0;

  if (whiteStart == 0)
    whiteStart = millis();

  if (millis() - whiteStart > 150)   // delay before gap mode
  {
    if (!gapMode)
    {
      gapMode = true;
      gapStart = millis();
    }

    recoverFromGap();
    return;
  }
}
else
{
  whiteStart = 0;
  gapMode = false;
}

  error = error / activeSensors;

  integral += error;
  integral = constrain(integral, -100, 100);
  float derivative = (error - lastError)*0.7;
//float derivative = (error - lastError);

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  correction =constrain(correction, -60, 60);

  lastError = error;

  // int leftSpeed  = baseSpeed - correction;
  // int rightSpeed = baseSpeed + correction;
    int turnFactor = abs(error);  // how sharp the turn is

 //int dynamicBase = baseSpeed - (turnFactor * 2);
  int dynamicBase = baseSpeed - (turnFactor * 0.5);  
  dynamicBase = constrain(dynamicBase, 60, baseSpeed);

int leftSpeed  = dynamicBase - correction;
int rightSpeed = dynamicBase + correction;
leftSpeed  = constrain(leftSpeed, 60, maxSpeed);
rightSpeed = constrain(rightSpeed, 60, maxSpeed);

  // leftSpeed  = constrain(leftSpeed, -maxSpeed, maxSpeed);
  // rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  setLeftSide(leftSpeed);
  setRightSide(rightSpeed);
}

//////////////////////////////////////////////////////
//// DRIVE FORWARD (USED FOR RED)
//////////////////////////////////////////////////////

void driveForward()
{
  setLeftSide(baseSpeed);
  setRightSide(baseSpeed);
}

//////////////////////////////////////////////////////
//// MOTOR CONTROL
//////////////////////////////////////////////////////

void setLeftSide(int speed)
{
  leftMotor1.setSpeed(speed);
  leftMotor2.setSpeed(speed);
  leftMotor1.run(FORWARD);
  leftMotor2.run(FORWARD);
}

void setRightSide(int speed)
{
  rightMotor1.setSpeed(speed);
  rightMotor2.setSpeed(speed);
  rightMotor1.run(FORWARD);
  rightMotor2.run(FORWARD);
}


//////////////////////////////////////////////////////
//// GAP RECOVERY
//////////////////////////////////////////////////////

void recoverFromGap()
{
  if (lastError > 0)
  {
    setLeftSide(gapSpeed);
    setRightSide(60);
  }
  else
  {
    setLeftSide(60);
    setRightSide(gapSpeed);
  }

  // if (millis() - gapStart > 800)
  // {
  //   setLeftSide(0);
  //   setRightSide(0);
  // }
}
