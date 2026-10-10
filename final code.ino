#include <AFMotor.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>

// ===== MOTOR SETUP =====
AF_DCMotor leftMotor1(1);
AF_DCMotor rightMotor1(2);
AF_DCMotor rightMotor2(3);
AF_DCMotor leftMotor2(4);

// ===== LINE SENSOR PINS =====
int s1 = A0;
int s2 = A1;
int s3 = A2;
int s4 = A3;

// ===== ULTRASONIC SENSOR =====
int trigPin = 7;
int echoPin = 6;

// ===== SPEED SETTINGS =====
int baseSpeed = 230;
int maxSpeed = 255;
int gapSpeed = 120;

// ===== PID CONSTANTS =====
float Kp = 18;
float Ki = 0;
float Kd = 12;

int error = 0;
int lastError = 0;
float integral = 0;

// ===== GAP RECOVERY =====
unsigned long gapStart = 0;
bool gapMode = false;

// ===== COLOR SENSOR =====
Adafruit_TCS34725 tcs =
  Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS,
                    TCS34725_GAIN_4X);

bool greenDetected = false;
bool redDetected = false;

void setup()
{
  pinMode(s1, INPUT);
  pinMode(s2, INPUT);
  pinMode(s3, INPUT);
  pinMode(s4, INPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  tcs.begin();

  delay(3000);
}

void loop()
{
  // ===== OBSTACLE DETECTION =====
  if (obstacleDetected())
  {
    handleObstacle();
    return;
  }

  readColor();

  int v1 = digitalRead(s1);
  int v2 = digitalRead(s2);
  int v3 = digitalRead(s3);
  int v4 = digitalRead(s4);

  // ===== JUNCTION DETECTION =====
  if (junctionDetected())
  {
    handleJunction();
    return;
  }

  // ===== PID ERROR CALCULATION =====
  error = 0;
  int activeSensors = 0;

  if (v1 == LOW) { error += -15; activeSensors++; }
  if (v2 == LOW) { error += -8; activeSensors++; }
  if (v3 == LOW) { error += 8; activeSensors++; }
  if (v4 == LOW) { error += 15; activeSensors++; }

  // ===== GAP HANDLING =====
  if (activeSensors == 0)
  {
    integral = 0;

    if (!gapMode)
    {
      gapMode = true;
      gapStart = millis();
    }

    recoverFromGap();
    return;
  }
  else
  {
    gapMode = false;
  }

  error = error / activeSensors;

  integral += error;
  float derivative = error - lastError;

  float correction =
      (Kp * error) +
      (Ki * integral) +
      (Kd * derivative);

  lastError = error;

  int leftSpeed  = baseSpeed - correction;
  int rightSpeed = baseSpeed + correction;

  leftSpeed  = constrain(leftSpeed, 0, maxSpeed);
  rightSpeed = constrain(rightSpeed, 0, maxSpeed);

  setLeftSide(leftSpeed);
  setRightSide(rightSpeed);
}

// ===== MOTOR FUNCTIONS =====

void setLeftSide(int speed)
{
  if (speed <= 0)
  {
    leftMotor1.run(RELEASE);
    leftMotor2.run(RELEASE);
  }
  else
  {
    leftMotor1.setSpeed(speed);
    leftMotor2.setSpeed(speed);

    leftMotor1.run(FORWARD);
    leftMotor2.run(BACKWARD);
  }
}

void setRightSide(int speed)
{
  if (speed <= 0)
  {
    rightMotor1.run(RELEASE);
    rightMotor2.run(RELEASE);
  }
  else
  {
    rightMotor1.setSpeed(speed);
    rightMotor2.setSpeed(speed);

    rightMotor1.run(FORWARD);
    rightMotor2.run(BACKWARD);
  }
}

// ===== GAP RECOVERY =====

void recoverFromGap()
{
  if (lastError > 0)
  {
    setLeftSide(gapSpeed);
    setRightSide(0);
  }
  else
  {
    setLeftSide(0);
    setRightSide(gapSpeed);
  }

  if (millis() - gapStart > 800)
  {
    setLeftSide(0);
    setRightSide(0);
  }
}

// ===== COLOR SENSOR =====

void readColor()
{
  uint16_t r, g, b, c;

  tcs.getRawData(&r, &g, &b, &c);

  greenDetected = false;
  redDetected = false;

  if (g > r && g > b && g > 80)
  {
    greenDetected = true;
  }

  if (r > g && r > b && r > 80)
  {
    redDetected = true;
  }
}

// ===== JUNCTION HANDLING =====

bool junctionDetected()
{
  int v1 = digitalRead(s1);
  int v2 = digitalRead(s2);
  int v3 = digitalRead(s3);
  int v4 = digitalRead(s4);

  int count = 0;

  if (v1 == LOW) count++;
  if (v2 == LOW) count++;
  if (v3 == LOW) count++;
  if (v4 == LOW) count++;

  if (count >= 3)
  {
    return true;
  }

  return false;
}

void handleJunction()
{
  readColor();

  if (redDetected)
  {
    // ignore red branch
    setLeftSide(baseSpeed);
    setRightSide(baseSpeed);
    delay(150);
    return;
  }

  if (greenDetected)
  {
    // prefer green branch
    setLeftSide(80);
    setRightSide(baseSpeed);
    delay(250);
    return;
  }
}

// ===== OBSTACLE DETECTION =====

bool obstacleDetected()
{
  digitalWrite(trigPin, LOW);
  delayMicroseconds(5);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH);

  int distance = duration * 0.034 / 2;

  if (distance > 0 && distance < 15)
  {
    return true;
  }

  return false;
}

// ===== OBSTACLE HANDLING =====

void handleObstacle()
{
  setLeftSide(0);
  setRightSide(0);

  delay(200);

  retraceToJunction();
}

// ===== RETRACE FUNCTION =====

void retraceToJunction()
{
  while (true)
  {
    leftMotor1.setSpeed(150);
    leftMotor2.setSpeed(150);
    rightMotor1.setSpeed(150);
    rightMotor2.setSpeed(150);

    leftMotor1.run(BACKWARD);
    leftMotor2.run(FORWARD);
    rightMotor1.run(BACKWARD);
    rightMotor2.run(FORWARD);

    if (junctionDetected())
    {
      break;
    }
  }

  setLeftSide(0);
  setRightSide(0);
}
