//DC Motor Driver
#include "util/atomic.h"
#ifndef MOVEMENT_H
#define MOVEMENT_H
#define AIN1 7
#define AIN2 A5
#define BIN1 8
#define BIN2 A4
#define STBY 19

//Motor PWM Speed
#define PWM_OUTPUT1 9   // PWM motor Driver
#define PWM_OUTPUT2 10  // PWM motor Driver

//IR Sensors
#define S1 A0
#define S2 A1
#define S3 A2

//IR Sensors Activator
#define Emitter 12


// --- DIMENSI ENCODER DAN ROBOT ---
#define TOTAL_PULSE 407.0     // Jumlah pulsa yang dihasilkan encoder per satu putaran penuh roda
#define CENTER_TO_WHEEL 50.0  // Jarak dari pusat robot ke pusat roda (mm)
#define RADIUS_WHEEL 15.0     // Jari-jari roda robot (mm)
// Jumlah langkah yang diperlukan per derajat rotasi robot (untuk perhitungan belok)
#define STEPS_PER_DEGREE (TOTAL_PULSE * CENTER_TO_WHEEL) / (360.0 * RADIUS_WHEEL)



bool movementComplete = false;
int targetTurnAngle = 0;   // For turn execution
int targetMoveBlocks = 0;  // For move execution
int moveSpeed = 120;        //speed untuk maju
int turnSpeed = 150;        //speed untuk rotasi


// Add these global variables or static inside the function to persist their values
float currentProfiledSpeed = 0;  // Current speed being profiled
bool accelerating = true;        // Flag to track acceleration/deceleration phase

float kp = 2.0, kd = 0.05;
float kp_rot = 3.0, kd_rot = 0.05;  // For turn
float kp_wall_correction = 5.0;
int outAngle = 0;
long encStart1_move = 0, encStart2_move = 0;
long prevDistError = 0, prevAngleError = 0;
long prevTurnError = 0;  // For turn PID

//Variable
int sensorValue[3];
int minValues[3] = { 44, 154, 40 }, maxValues[3] = { 1015, 1015, 1010 };  //Value From Calibration Function
int sensorIR_Pin[3] = { S1, S2, S3 };
//PID VARIABLE
// int P_value = 0, D_Value, prevDistError = 0, prevAngleError = 0, outDist = 0, outAngle = 0;

//Read Wall Function
void readWall();

// Movement state variables
enum MovementState {
  IDLE,
  MOVING_FORWARD,
  TURNING,
  ALIGNING
};

MovementState currentMovementState = IDLE;

// Movement tracking variables
int movementTargetSteps;
int movementMaxSpeed;
float movementAccelerationRate;
float movementDecelerationRate;
float movementStartSpeed;
float movementDistanceToStartDeceleration;
long movementEncStart1_move;
long movementEncStart2_move;
bool movementClockwise;


// Movement functions
void updateMovement();
void updateMoveForward();
void updateMoveTurn();
bool isMovementComplete();
void stopMotor();
void setMotorSpeed(int leftSpeed, int rightSpeed);
int16_t getInfraredOffset();
void startMoveTurn(int angle, int max_speed);
void startMoveForward(int blocks, int maxSpeed);





// --- FUNGSI SENSOR ---
void readWall() {
  static unsigned long prevReadWallTime = 0;

  if (millis() - prevReadWallTime > 10) {
    prevReadWallTime = millis();
    // digitalWrite(Emitter, HIGH);  // Nyalakan pemancar IR
    analogWrite(Emitter, 150);
    for (int i = 0; i < 3; i++) {
      sensorValue[i] = map(analogRead(sensorIR_Pin[i]), minValues[i], maxValues[i], 0, 1000);
      sensorValue[i] = constrain(sensorValue[i], 0, 1000);  // Pastikan nilai berada dalam rentang 0-1000
    }

    // for (int i = 0; i < 3; i++) {
    //   sensorValue[i] = analogRead(sensorIR_Pin[i]);
    // }

    // digitalWrite(Emitter, LOW);

    // Serial.print("Left Sensor: " + String(sensorValue[0]));
    // Serial.print(" Center Sensor: " + String(sensorValue[1]));
    // Serial.println(" Right Sensor: " + String(sensorValue[2]));
  }
}


// --- PERHITUNGAN OFFSET INFRARED ---
// Hitung nilai offset berdasarkan sensor sisi (potensial untuk mengikuti dinding)
int16_t getInfraredOffset() {
  //MID OFF WALL
  // Sensor[0]: 922 Sensor[1]: 825 Sensor[2]: 753

  int16_t left_val = sensorValue[0] - 800;   // Nilai sensor kiri relatif terhadap 800
  int16_t right_val = 753 - sensorValue[2];  // Nilai sensor kanan relatif terhadap 800
  int16_t val = left_val - right_val;        // Hitung offset

  bool left_lost = (sensorValue[0] > 800);
  bool right_lost = (sensorValue[2] > 753);

  // if (!left_lost && !right_lost) {
  //   val = (right_val - left_val) / 2;
  // } else
  if (!left_lost && !right_lost) {
    // val = sensorValue[0] > sensorValue[2] ? right_val : left_val;
    val = 0;
    // val = (right_val - left_val) / 2;

  } else if (!left_lost && right_lost) {
    val = left_val;
  } else if (left_lost && !right_lost) {
    val = right_val;
  } else {
    val = 0;
  }

  // Serial.print("Sensor[0]: " + String(sensorValue[0]));
  // Serial.print(" Sensor[1]: " + String(sensorValue[1]));
  // Serial.println(" Sensor[2]: " + String(sensorValue[2]));

  // Serial.print("Left value: " + String(left_val));
  // Serial.print(" Right value: " + String(right_val));
  // Serial.println(" Value: " + String(val));

  return val;
}

void updateMovement() {
  if (currentMovementState == IDLE) return;

  switch (currentMovementState) {
    case MOVING_FORWARD:
      {
        updateMoveForward();
        break;
      }
    case TURNING:

      updateMoveTurn();
      break;
    case ALIGNING:
      // Add updateAligning() if needed
      break;
  }
}



void updateMoveForward() {
  readWall();
  long leftCount = 0, rightCount = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    leftCount = encoderLeftCount;
    rightCount = encoderRightCount;
  }

  long rightEnc = (rightCount - movementEncStart1_move);
  long leftEnc = (leftCount - movementEncStart2_move);
  long avgEnc = (leftEnc + rightEnc) / 2;

  // Check if target distance reached
  if (avgEnc >= movementTargetSteps || sensorValue[1] < 100) {
    stopMotor();
    currentMovementState = IDLE;
    currentProfiledSpeed = 0;


    accelerating = true;
    return;
  }

  // Speed profiling logic
  if (accelerating) {
    if (currentProfiledSpeed < movementMaxSpeed) {
      currentProfiledSpeed += movementAccelerationRate;
      if (currentProfiledSpeed > movementMaxSpeed)
        currentProfiledSpeed = movementMaxSpeed;
    }
    if ((movementTargetSteps - avgEnc) <= movementDistanceToStartDeceleration) {
      accelerating = false;
    }
  } else {
    if (currentProfiledSpeed > movementStartSpeed) {
      currentProfiledSpeed -= movementDecelerationRate;
      if (currentProfiledSpeed < movementStartSpeed)
        currentProfiledSpeed = movementStartSpeed;
    }
  }

  readWall();
  // Angle correction
  long angleError = rightEnc - leftEnc;
  float P_angle = 2.0 * angleError;
  float D_angle = 0.05 * (angleError - prevAngleError);
  outAngle = P_angle + D_angle;
  prevAngleError = angleError;

  // Wall correction (for left/right walls)
  long wallError = 0.1 * getInfraredOffset();
  wallError = constrain(wallError, -50, 50);

  // Check for obstacles ahead using center sensor
  bool obstacleAhead = (sensorValue[1] > 550);  // Adjust threshold as needed

  int leftSpeed, rightSpeed;

  if (obstacleAhead) {
    // Near obstacle ahead - use wall correction to maintain distance from side walls
    // This helps maintain proper alignment when approaching intersections
    leftSpeed = (int)currentProfiledSpeed - wallError;
    rightSpeed = (int)currentProfiledSpeed + wallError;
  } else {
    // No obstacle ahead - use angle correction for straight line tracking
    leftSpeed = (int)currentProfiledSpeed + outAngle;
    rightSpeed = (int)currentProfiledSpeed - outAngle;
  }

  // Apply speed constraints
  leftSpeed = constrain(leftSpeed, -movementMaxSpeed, movementMaxSpeed);
  rightSpeed = constrain(rightSpeed, -movementMaxSpeed, movementMaxSpeed);

  setMotorSpeed(leftSpeed, rightSpeed);
}

void updateMoveTurn() {
  long leftCount = 0, rightCount = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    leftCount = encoderLeftCount;
    rightCount = encoderRightCount;
  }

  long currRight = (rightCount - movementEncStart1_move);
  long currLeft = leftCount - movementEncStart2_move;
  long diffEnc = labs(currLeft - currRight) / 2;

  // Check if target angle reached
  if (diffEnc >= movementTargetSteps) {
    stopMotor();
    currentMovementState = IDLE;
    currentProfiledSpeed = 0;
    accelerating = true;
    return;
  }

  // Speed profiling logic
  if (accelerating) {
    if (currentProfiledSpeed < movementMaxSpeed) {
      currentProfiledSpeed += movementAccelerationRate;
      if (currentProfiledSpeed > movementMaxSpeed)
        currentProfiledSpeed = movementMaxSpeed;
    }
    if ((movementTargetSteps - diffEnc) <= movementDistanceToStartDeceleration) {
      accelerating = false;
    }
  } else {
    if (currentProfiledSpeed > movementStartSpeed) {
      currentProfiledSpeed -= movementDecelerationRate;
      if (currentProfiledSpeed < movementStartSpeed)
        currentProfiledSpeed = movementStartSpeed;
    }
  }

  // Turn correction
  long turnError = labs(currLeft) - labs(currRight);
  float P_angle = kp_rot * turnError;
  float D_angle = kd_rot * (turnError - prevTurnError);
  int outTurn = P_angle + D_angle;
  prevTurnError = turnError;

  int leftSpeed, rightSpeed;
  if (movementClockwise) {
    leftSpeed = (currentProfiledSpeed - outTurn);
    rightSpeed = -(currentProfiledSpeed + outTurn);
  } else {
    leftSpeed = -(currentProfiledSpeed - outTurn);
    rightSpeed = (currentProfiledSpeed + outTurn);
  }

  leftSpeed = constrain(leftSpeed, -movementMaxSpeed, movementMaxSpeed);
  rightSpeed = constrain(rightSpeed, -movementMaxSpeed, movementMaxSpeed);

  setMotorSpeed(leftSpeed, rightSpeed);
}

bool isMovementComplete() {
  return currentMovementState == IDLE;
}

void stopMotor() {
  analogWrite(PWM_OUTPUT1, 0);
  digitalWrite(AIN1, 0);
  digitalWrite(AIN2, 1);
  analogWrite(PWM_OUTPUT2, 0);
  digitalWrite(BIN1, 0);
  digitalWrite(BIN2, 1);
}

void setMotorSpeed(int leftSpeed, int rightSpeed) {
  bool leftReverse = leftSpeed < 0 ? true : false;
  bool rightReverse = rightSpeed < 0 ? true : false;

  analogWrite(PWM_OUTPUT1, abs(leftSpeed));
  analogWrite(PWM_OUTPUT2, abs(rightSpeed));

  if (leftReverse) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }

  if (rightReverse) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
}


// --- NON-BLOCKING MOVEMENT FUNCTIONS ---
void startMoveForward(int blocks, int maxSpeed) {
  // Set up movement parameters
  // movementTargetSteps = blocks * 1650;  // In Millimeters
  movementTargetSteps = blocks * (180 / (2 * M_PI * RADIUS_WHEEL) * TOTAL_PULSE);  //In Millimeters

  movementMaxSpeed = maxSpeed;
  movementAccelerationRate = 1.0;
  movementDecelerationRate = 0.7;
  movementStartSpeed = 20.0;
  movementDistanceToStartDeceleration = 200;

  movementEncStart1_move = 0;
  movementEncStart2_move = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    movementEncStart1_move = encoderRightCount;
    movementEncStart2_move = encoderLeftCount;
  }




  accelerating = true;
  currentProfiledSpeed = movementStartSpeed;
  // Initialize PID error tracking
  prevAngleError = 0;

  currentMovementState = MOVING_FORWARD;
}

void startMoveTurn(int angle, int max_speed) {
  movementTargetSteps = (728.0f / 180.0f) * abs(angle);
  movementMaxSpeed = max_speed;
  movementAccelerationRate = 1.0;
  movementDecelerationRate = 0.7;
  movementStartSpeed = 40.0;
  movementDistanceToStartDeceleration = 100;  // Count for turns
  movementClockwise = (angle > 0);

  // movementEncStart1_move = encoderRightCount;
  // movementEncStart2_move = encoderLeftCount;


  movementEncStart1_move = 0;
  movementEncStart2_move = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    movementEncStart1_move = encoderRightCount;
    movementEncStart2_move = encoderLeftCount;
  }


  accelerating = true;
  currentProfiledSpeed = movementStartSpeed;
  // Initialize PID error tracking
  prevTurnError = 0;

  currentMovementState = TURNING;
}


#endif
