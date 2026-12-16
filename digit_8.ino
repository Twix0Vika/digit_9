#include <AFMotor.h>

const int DIRECTION_SENSOR_PIN    = 2;
const int OBSTACLE_STOP_PIN       = A0;
const int MIN_MOTOR_SPEED         = 0;
const int MAX_MOTOR_SPEED         = 255;
const int DRIVE_SPEED             = 110;
const int BRAKE_SPEED_STEP        = 20;
const int MIN_EFFECTIVE_SPEED     = 55;
const float REVERSE_RIGHT_BOOST   = 4.95;
const long UART_BAUD_RATE         = 9600;
const unsigned long BRAKE_STEP_MS = 10;

AF_DCMotor frontLeftMotor(1, MOTOR12_1KHZ);
AF_DCMotor rearLeftMotor(2, MOTOR12_1KHZ);
AF_DCMotor rearRightMotor(3, MOTOR34_1KHZ);
AF_DCMotor frontRightMotor(4, MOTOR34_1KHZ);

enum MotionState {
  STATE_STOP,
  STATE_FORWARD,
  STATE_BACKWARD
};

MotionState activeMotion  = STATE_STOP;
int currentSpeed          = MIN_MOTOR_SPEED;
unsigned long lastBrakeAt = 0;

void configurePins() {
  pinMode(DIRECTION_SENSOR_PIN, INPUT);
  pinMode(OBSTACLE_STOP_PIN, INPUT);
}

void setAllMotorSpeeds(int speed) {
  frontLeftMotor.setSpeed(speed);
  rearLeftMotor.setSpeed(speed);
  rearRightMotor.setSpeed(speed);
  frontRightMotor.setSpeed(speed);
}

void applyMotion(MotionState motion, int speed) {
  setAllMotorSpeeds(speed);

  switch (motion) {
    case STATE_FORWARD:
      frontLeftMotor.run(FORWARD);
      rearLeftMotor.run(FORWARD);
      rearRightMotor.run(FORWARD);
      frontRightMotor.run(FORWARD);
      break;

    case STATE_BACKWARD:
      if (speed > MIN_MOTOR_SPEED && REVERSE_RIGHT_BOOST != 0) {
        int boostedRightSpeed = constrain(speed + REVERSE_RIGHT_BOOST, MIN_MOTOR_SPEED, MAX_MOTOR_SPEED);
        rearRightMotor.setSpeed(boostedRightSpeed);
        frontRightMotor.setSpeed(boostedRightSpeed);
      }
      frontLeftMotor.run(BACKWARD);
      rearLeftMotor.run(BACKWARD);
      rearRightMotor.run(BACKWARD);
      frontRightMotor.run(BACKWARD);
      break;

    default:
      frontLeftMotor.run(RELEASE);
      rearLeftMotor.run(RELEASE);
      rearRightMotor.run(RELEASE);
      frontRightMotor.run(RELEASE);
      break;
  }
}

MotionState readDesiredMotion() {
  if (digitalRead(OBSTACLE_STOP_PIN) == HIGH) {
    return STATE_STOP;
  }
  if (digitalRead(DIRECTION_SENSOR_PIN) == HIGH) {
    return STATE_FORWARD;
  }
  return STATE_BACKWARD;
}

void transitionMotionSmoothly(MotionState desiredMotion, unsigned long nowMs) {
  if (activeMotion == desiredMotion) {
    return;
  }

  if (currentSpeed > MIN_MOTOR_SPEED) {
    if (nowMs - lastBrakeAt >= BRAKE_STEP_MS) {
      lastBrakeAt = nowMs;
      currentSpeed -= BRAKE_SPEED_STEP;
      if (currentSpeed < MIN_EFFECTIVE_SPEED) {
        currentSpeed = MIN_MOTOR_SPEED;
      }
      applyMotion(activeMotion, currentSpeed);
    }
    return;
  }

  activeMotion = desiredMotion;
  currentSpeed = (desiredMotion == STATE_STOP) ? MIN_MOTOR_SPEED : DRIVE_SPEED;
  applyMotion(activeMotion, currentSpeed);
  Serial.println(activeMotion);
}

void updateRobotMotion() {
  unsigned long nowMs = millis();
  MotionState desiredMotion = readDesiredMotion();
  transitionMotionSmoothly(desiredMotion, nowMs);
}

void setup() {
  Serial.begin(UART_BAUD_RATE);
  configurePins();
  applyMotion(STATE_STOP, MIN_MOTOR_SPEED);
}

void loop() {
  updateRobotMotion();
}