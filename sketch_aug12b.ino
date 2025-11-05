#include <VarSpeedServo.h>
#include <QTRSensors.h>

// Servo objects
VarSpeedServo myServo0, myServo1, myServo2;

const int SERVO_PIN0 = 22;
const int SERVO_PIN1 = 23;
const int SERVO_PIN2 = 25;

// Motor control pins
const int enA = 3;  //left
const int enB = 9;  //right

const int in1 = 6;  //left
const int in2 = 5;

const int in3 = 8;  //right
const int in4 = 7;

// Sensors
const uint8_t sensorPins[] = { A0, A1, A2, A3, A4, A5, A6, A7 };
const uint8_t sensorCount = 8;
int LINE_THRESHOLD = 0;             // Auto-calculated after calibration
int sensorThresholds[sensorCount];  // Each sensor's own threshold

QTRSensors qtr;
unsigned int sensorValues[sensorCount];

// PID constants
float Kp = 0.2, Ki = 0.001, Kd = 0.1;
int error = 0, lastError = 0, integral = 0, derivative = 0;

// Motor speed limits
const int BASE_SPEED = 130;
const int MAX_SPEED = 180;
const int MIN_SPEED = 80;

// Junction handling
enum JunctionType { NONE,
                    T_LEFT,
                    T_RIGHT,
                    FOUR_WAY,
                    allwhite };
JunctionType junctionType = NONE;
bool atJunction = false;
const int junctionDelay = 300;


void setup() {

  myServo0.attach(SERVO_PIN0);
  myServo1.attach(SERVO_PIN1);
  myServo2.attach(SERVO_PIN2);

  pinMode(enA, OUTPUT);
  pinMode(enB, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  Serial.begin(9600);

  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, sensorCount);

  calibrateSensors();
  delay(100);
}

void loop() {

  qtr.read(sensorValues);
  uint16_t position = qtr.readLineBlack(sensorValues);

  detectJunction();

  if (atJunction) {
    handleJunction();
  } else {
    followLine(position);
  }
}


void followLine(uint16_t position) {

  error = position - 3500;  // Middle for 8 sensors
  integral += error;
  //integral = constrain(integral, -1000, 1000);
  derivative = error - lastError;

  int motorAdjust = (Kp * error) + (Ki * integral) + (Kd * derivative);
  int leftSpeed = BASE_SPEED + motorAdjust;
  int rightSpeed = BASE_SPEED - motorAdjust;

  leftSpeed = constrain(leftSpeed, 0, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, 0, MAX_SPEED);

  setMotorSpeeds(leftSpeed, rightSpeed);
  lastError = error;
}

void calibrateSensors() {

  Serial.println("Calibrating...");
  for (int i = 0; i < 800; i++) {
    qtr.calibrate();
    delay(10);
  }
  Serial.println("Calibration Done.");

  // Calculate thresholds
  long sum = 0;
  for (uint8_t i = 0; i < sensorCount; i++) {
    sensorThresholds[i] = (qtr.calibrationOn.minimum[i] + qtr.calibrationOn.maximum[i]) / 2;
    sum += sensorThresholds[i];
  }
  LINE_THRESHOLD = sum / sensorCount;
  /*
  Serial.print("Global LINE_THRESHOLD: ");
  Serial.println(LINE_THRESHOLD);

  Serial.println("Individual Sensor Thresholds:");
  for (uint8_t i = 0; i < sensorCount; i++) {
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(": ");
    Serial.println(sensorThresholds[i]);
  }*/
}

void serial_sensor() {
  for (uint8_t i = 0; i < sensorCount; i++) {
    Serial.print(sensorValues[i]);
    Serial.print("\t");
  }
  Serial.println();

  Serial.print("Position: ");
  Serial.println(position);
}

void detectJunction() {

  qtr.read(sensorValues);
  bool allwhites = sensorValues[6] < sensorThresholds[6] && sensorValues[2] < sensorThresholds[2] && sensorValues[5] < sensorThresholds[5] && sensorValues[4] < sensorThresholds[4] && sensorValues[3] < sensorThresholds[2];
  bool leftDetected = sensorValues[6] > sensorThresholds[6] || sensorValues[7] > sensorThresholds[7];
  bool rightDetected = sensorValues[0] > sensorThresholds[0] || sensorValues[1] > sensorThresholds[1];
  bool centerDetected = sensorValues[3] > sensorThresholds[3] || sensorValues[4] > sensorThresholds[4];

  if (leftDetected && rightDetected && centerDetected) {
    junctionType = FOUR_WAY;
    atJunction = true;

  } else if (leftDetected) {
    junctionType = T_LEFT;
    atJunction = true;

  } else if (rightDetected) {
    junctionType = T_RIGHT;
    atJunction = true;

  } else if (allwhites) {
    junctionType = allwhite;
    atJunction = true;

  } else {
    atJunction = false;
  }
}

void handleJunction() {

  stopMotors();
  delay(100);

  setMotorSpeeds(BASE_SPEED, BASE_SPEED);
  delay(junctionDelay);

  switch (junctionType) {

    case T_LEFT:
      turnRight();
      break;

    case T_RIGHT:
      turnLeft();
      break;

    case allwhite:
      turnLeft();
      qtr.read(sensorValues);
      break;

    case FOUR_WAY:
      stopMotors();
      delay(90000);
      break;  // left-hand rule

    default:
      break;
  }
  atJunction = false;
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {

  if (leftSpeed >= 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    leftSpeed = -leftSpeed;
  }

  if (rightSpeed >= 0) {
    digitalWrite(in3, HIGH);
    digitalWrite(in4, LOW);
  } else {
    digitalWrite(in3, LOW);
    digitalWrite(in4, HIGH);
    rightSpeed = -rightSpeed;
  }

  analogWrite(enA, constrain(leftSpeed, 0, MAX_SPEED));
  analogWrite(enB, constrain(rightSpeed, 0, MAX_SPEED));
}

void stopMotors() {

  analogWrite(enA, 0);
  analogWrite(enB, 0);
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}

void turnLeft() {

  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
  analogWrite(enA, BASE_SPEED);
  analogWrite(enB, BASE_SPEED);
  //delay(1000);

  while (true) {
    qtr.read(sensorValues);
    bool centerDetected = sensorValues[3] > sensorThresholds[3] || sensorValues[4] > sensorThresholds[4];
    if (centerDetected) {
      break;  // Line found
    }
  }

  stopMotors();
}

void turnRight() {

  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
  analogWrite(enA, BASE_SPEED);
  analogWrite(enB, BASE_SPEED);
  //delay(1000);

  while (true) {
    qtr.read(sensorValues);
    bool centerDetected = sensorValues[3] > sensorThresholds[3] || sensorValues[4] > sensorThresholds[4];
    if (centerDetected) {
      break;  // Line found
    }
  }

  stopMotors();
}

// Servo helper functions
void unload() {
  myServo0.write(90, 30);
  myServo1.write(90, 30);
  myServo1.wait();
  myServo0.wait();
}

void load() {
  myServo0.write(115, 30);
  myServo1.write(75, 30);
  myServo0.wait();
  myServo1.wait();
}

void arm_initial() {
  unload();
  myServo2.write(0, 30);
  myServo2.wait();
}
