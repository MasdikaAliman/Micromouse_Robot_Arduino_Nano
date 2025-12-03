// #define ENCODER_DO_NOT_USE_INTERRUPTS
#include "EEPROM.h"
#include "EncoderMicroMouse.h"
#include "Movement.h"

//Indicator LED
#define RED_LED 11    // LED untuk dinding kanan terdeteksi
#define YELLOW_LED 6  // LED untuk dinding depan terdeteksi
#define GREEN_LED 13  // LED YELLOW

//Maze Constant
#define MAZE_N 4
#define CELLS (MAZE_N * MAZE_N)
#define MAX_STACK_SIZE CELLS  // Enough for 2x2 maze; increase for larger mazes (e.g., 256 for 16x16)

// Directions
#define NORTH 0
#define EAST 1
#define SOUTH 2
#define WEST 3

// EEPROM storage
#define EEPROM_MAGIC_ADDR 0
#define EEPROM_MAGIC1 0x42
#define EEPROM_MAGIC2 0x24
#define EEPROM_WALL_KNOWN_ADDR 2
#define EEPROM_WALL_PRESENT_ADDR (EEPROM_WALL_KNOWN_ADDR + CELLS)

// cell bit masks for directions
#define BIT_DIR(d) (1 << (d))
//Battery Voltage
#define VBatt A7

//Start Button
#define Start_Button A6



uint8_t wallKnown[CELLS];    // bit i = 1 if we have knowledge of dir i
uint8_t wallPresent[CELLS];  // bit i = 1 if wall present in dir i
bool visited[CELLS];
// Stack untuk menyimpan path
struct PathNode {
  int x, y, dir;
};

// start and goal
int startX = 0, startY = 0;
int curX = 0, curY = 0;
int curDir = NORTH;  // initial robot orientation
int targetCells[4];  // goal cells (center 4 for 16x16)

const int dx[4] = { 0, 1, 0, -1 };  // NORTH, EAST, SOUTH, WEST (x increases east)
const int dy[4] = { 1, 0, -1, 0 };  // y increases north


unsigned long stateStartTime = 0;
const unsigned long alignmentDuration = 500;  // ms

// Backtracking states
enum BacktrackState {
  BT_INIT,
  BT_SELECT_DIRECTION,
  BT_EXECUTE_TURN,
  BT_EXECUTE_FORWARD,
  BT_CHECK_TARGET,
  BT_BACKTRACK_SELECT,
  BT_BACKTRACK_TURN,
  BT_BACKTRACK_MOVE,
  BT_RETURN_INIT,          // << NEW
  BT_RETURN_EXECUTE_TURN,  // << NEW
  BT_RETURN_EXECUTE_MOVE   // << NEW
};

// Backtracking state machine variables
BacktrackState backtrackCurrentState = BT_INIT;
int backtrackCurX, backtrackCurY, backtrackCurDir;
int backtrackStartX, backtrackStartY, backtrackStartDir;
bool backtrackVisited[CELLS];
int backtrackTurnAngle;
int backtrackNextX, backtrackNextY, backtrackNextDir;
PathNode backtrackBacktrackTo;
int backtrackBacktrackDir;
bool backtrackTurnCompleted;
bool backtrackMoveCompleted;
int backtrackPriorities[3];
int backtrackCurrentPriorityIndex;
bool backtrackFoundMove;

int stackTop = -1;
PathNode pathStack[MAX_STACK_SIZE];

bool returningToStart = false;
int returnTargetX = 0, returnTargetY = 0;

void calibrate();

// Backtracking functions
void initBacktracking(int startX, int startY, int startDir);
void updateBacktrackingFSM();
void handleSelectDirection();
void tryNextDirection();
void handleCheckTarget();
void handleBacktrackSelect();


// ---------------------- utility helpers ----------------------
inline bool inBounds(int x, int y) {
  return x >= 0 && x < MAZE_N && y >= 0 && y < MAZE_N;
}
inline int linearize(int x, int y) {
  return y * MAZE_N + x;
}
inline void idxToXY(int idx, int &x, int &y) {
  x = idx % MAZE_N;
  y = idx / MAZE_N;
}

// mark a known wall or known open
void setWallKnown(int x, int y, int dir, bool present);

// check if wall is known or present
bool isWallKnownAt(int x, int y, int dir);
bool isWallPresentAt(int x, int y, int dir);

// ---------------------- backtracking DFS ----------------------
void SensorUpdateWalls();
void clearMap();
void printCellInfo(int x, int y);
// check wall
bool hasWall(int x, int y, int dir) {
  int idx = linearize(x, y);
  return wallKnown[idx] & BIT_DIR(dir);
}

void printAllCells();
// void backtrack();

void alignFront() {
  float speedFactor = 0.4;
  int alignUpperSpeed = 60;
  int duration = 1000;  // ms, cukup untuk adjust sebentar

  unsigned long start = millis();
  while (millis() - start < duration) {
    readWall();

    // offset X: beda kanan - kiri
    int x = sensorValue[0] - sensorValue[2];
    // offset Y: jarak depan
    int y = 0 - sensorValue[1];  // threshold 500 bisa di-tune

    x *= 0.1;  // scaling
    int leftSpeed = speedFactor * (y - x);
    int rightSpeed = speedFactor * (y + x);

    leftSpeed = constrain(leftSpeed, -alignUpperSpeed, alignUpperSpeed);
    rightSpeed = constrain(rightSpeed, -alignUpperSpeed, alignUpperSpeed);
    Serial.print("center : " + String(sensorValue[1]));
    Serial.print(" X: " + String(x) + " Y: " + String(y));
    Serial.print(" Speed Left: " + String(leftSpeed));
    Serial.println(" Speed right: " + String(rightSpeed));

    setMotorSpeed(leftSpeed, rightSpeed);
  }

  stopMotor();
}

// ---------------------- EEPROM save/load ----------------------
void saveMapToEEPROM() {
  EEPROM.update(EEPROM_MAGIC_ADDR, EEPROM_MAGIC1);
  EEPROM.update(EEPROM_MAGIC_ADDR + 1, EEPROM_MAGIC2);
  int base = EEPROM_WALL_KNOWN_ADDR;
  for (int i = 0; i < CELLS; ++i) {
    EEPROM.update(base + i, wallKnown[i]);
  }
  base = EEPROM_WALL_PRESENT_ADDR;
  for (int i = 0; i < CELLS; ++i) {
    EEPROM.update(base + i, wallPresent[i]);
  }
  Serial.println("Map saved to EEPROM.");
}

bool loadMapFromEEPROM() {
  byte a = EEPROM.read(EEPROM_MAGIC_ADDR);
  byte b = EEPROM.read(EEPROM_MAGIC_ADDR + 1);
  if (a != EEPROM_MAGIC1 || b != EEPROM_MAGIC2) {
    Serial.println("No valid map in EEPROM.");
    return false;
  }
  int base = EEPROM_WALL_KNOWN_ADDR;
  for (int i = 0; i < CELLS; ++i) wallKnown[i] = EEPROM.read(base + i);
  base = EEPROM_WALL_PRESENT_ADDR;
  for (int i = 0; i < CELLS; ++i) wallPresent[i] = EEPROM.read(base + i);
  Serial.println("Loaded map from EEPROM.");
  return true;
}


// --- INISIALISASI LABIRIN ---
// Atur struktur labirin (digunakan untuk pengujian dengan labirin yang diketahui)
void initMaze() {
  // Reset all
  for (int i = 0; i < CELLS; i++) {
    wallKnown[i] = 0;
    wallPresent[i] = 0;
  }
  //Example maze 4x4
  // #########
  // #       #
  // #   #####
  // # R     #
  // #########
  //Inisialisasi dinding luar
  for (int x = 0; x < MAZE_N; x++) {
    setWallKnown(x, 0, SOUTH, true);           //Bottom
    setWallKnown(x, MAZE_N - 1, NORTH, true);  //Top
  }
  for (int y = 0; y < MAZE_N; y++) {
    setWallKnown(0, y, WEST, true);           //left
    setWallKnown(MAZE_N - 1, y, EAST, true);  //Right
  }


  //Diding dalam
  setWallKnown(0, 2, NORTH, true);
  // setWallKnown(0, 2, EAST, true);
  setWallKnown(0, 1, EAST, true);

  setWallKnown(1, 1, NORTH, true);
  setWallKnown(1, 1, WEST, true);

  setWallKnown(1, 0, EAST, true);

  setWallKnown(2, 0, EAST, true);
  // setWallKnown(2, 0, WEST, true);

  setWallKnown(3, 0, WEST, true);

  setWallKnown(3, 1, NORTH, true);

  setWallKnown(2, 2, WEST, true);

  // setWallKnown(2, 3, SOUTH, true);

  setWallKnown(1, 2, SOUTH, true);
  // setWallKnown(1, 2, EAST, true);
  setWallKnown(1, 2, WEST, true);

  setWallKnown(0, 3, SOUTH, true);
}


void setup() {
  Serial.begin(115200);

  pinMode(Start_Button, INPUT);
  pinMode(VBatt, INPUT);
  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);

  pinMode(Emitter, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  encoderSetup();

  delay(2000);




  // Attempt to read saved map first (optional)
  // if (!loadMapFromEEPROM()) {
  //   clearMap();
  // }


  initMaze();
  // moveForward(1, 80);
  // MoveTurn(90, 80);

  curX = startX = 0;
  curY = startY = 0;
  curDir = NORTH;

  targetCells[0] = linearize(3, 0);  // target 1
  targetCells[1] = -1;               // target 2
  targetCells[2] = -1;               // tidak dipakai
  targetCells[3] = -1;               // tidak dipakai



  while (!(analogRead(Start_Button) > 1000)) {
    // Serial.println(analogRead(A6));
    digitalWrite(RED_LED, HIGH);
    delay(200);
    digitalWrite(RED_LED, LOW);
    delay(200);
    // delay(1000);
  }

  // Kedipan LED indikator
  for (int i = 0; i < 3; i++) {
    digitalWrite(YELLOW_LED, HIGH);
    delay(500);
    digitalWrite(YELLOW_LED, LOW);
    delay(500);
  }

  digitalWrite(RED_LED, LOW);
  digitalWrite(YELLOW_LED, LOW);
  digitalWrite(GREEN_LED, LOW);

  backtrackCurrentState = BT_INIT;
  initBacktracking(0, 0, NORTH);
  // currentMovementState = MovementState::TURNING;
  // startMoveTurn(90, 50);
  // startMoveForward(1, 50);
}

void loop() {
  // Update backtracking state machine
  static unsigned long currentMillis = 0;
  if (millis() - currentMillis >= 16) {
    currentMillis = millis();
    updateBacktrackingFSM();

    // Update movement system (non-blocking movement functions)
    updateMovement();
  }
}

void pushPath(int x, int y, int dir) {
  if (stackTop < MAX_STACK_SIZE - 1) {
    stackTop++;
    pathStack[stackTop].x = x;
    pathStack[stackTop].y = y;
    pathStack[stackTop].dir = dir;
    Serial.println("Pushed (" + String(x) + "," + String(y) + ") dir=" + String(dir) + " to stack");
  }
}

PathNode popPath() {
  if (stackTop >= 0) {
    Serial.println("Hapus Stack");
    return pathStack[stackTop--];
  }
  return { -1, -1, -1 };
}

bool isStackEmpty() {
  return stackTop < 0;
}

void initBacktracking(int startX, int startY, int startDir) {
  backtrackStartX = startX;
  backtrackStartY = startY;
  backtrackCurX = startX;
  backtrackCurY = startY;
  backtrackCurDir = startDir;
  backtrackCurrentState = BT_INIT;

  // Initialize visited array
  for (int i = 0; i < CELLS; i++) {
    backtrackVisited[i] = false;
  }




  stackTop = -1;  // Reset stack
}

void updateBacktrackingFSM() {
  switch (backtrackCurrentState) {
    case BT_INIT:

      backtrackCurrentState = BT_SELECT_DIRECTION;
      break;

    case BT_SELECT_DIRECTION:
      handleSelectDirection();
      break;

    case BT_EXECUTE_TURN:
      if (isMovementComplete()) {
        backtrackCurDir = backtrackNextDir;
        backtrackTurnCompleted = false;
        backtrackCurrentState = BT_EXECUTE_FORWARD;

        startMoveForward(1, moveSpeed);  // Non-blocking call
      }
      break;

    case BT_EXECUTE_FORWARD:
      if (isMovementComplete()) {  // Assuming you have this function
        backtrackCurX = backtrackNextX;
        backtrackCurY = backtrackNextY;
        backtrackVisited[linearize(backtrackCurX, backtrackCurY)] = true;
        backtrackMoveCompleted = false;
        backtrackCurrentState = BT_CHECK_TARGET;
      }
      break;

    case BT_CHECK_TARGET:
      handleCheckTarget();
      break;

    case BT_BACKTRACK_SELECT:
      handleBacktrackSelect();
      break;

    case BT_BACKTRACK_TURN:
      if (isMovementComplete()) {
        backtrackCurDir = backtrackBacktrackDir;
        backtrackTurnCompleted = false;

        backtrackCurrentState = BT_BACKTRACK_MOVE;
        startMoveForward(1, moveSpeed);  // Non-blocking call
      }
      break;

    case BT_BACKTRACK_MOVE:
      if (isMovementComplete()) {  // Assuming you have this function
        backtrackCurX = backtrackBacktrackTo.x;
        backtrackCurY = backtrackBacktrackTo.y;
        backtrackCurrentState = BT_SELECT_DIRECTION;
      }
      break;

    case BT_RETURN_INIT:

      if (isStackEmpty()) {
        Serial.println("Already at start!");
        digitalWrite(GREEN_LED, HIGH);
        delay(2000);
        digitalWrite(GREEN_LED, LOW);
        // Maybe stop or loop
      } else {
        // Pop the previous position
        PathNode prev = popPath();
        backtrackBacktrackTo = prev;  // reuse existing var

        // Determine direction to face
        int dx_back = prev.x - backtrackCurX;
        int dy_back = prev.y - backtrackCurY;
        int backDir = -1;
        for (int d = 0; d < 4; d++) {
          if (dx[d] == dx_back && dy[d] == dy_back) {
            backDir = d;
            break;
          }
        }

        if (backDir == -1) {
          Serial.println("ERROR: Can't compute return direction!");
          backtrackCurrentState = BT_SELECT_DIRECTION;
          break;
        }

        // Compute turn
        int rel = (backDir - backtrackCurDir + 4) % 4;
        int turnAngle = 0;
        if (rel == 1) turnAngle = 90;
        else if (rel == 3) turnAngle = -90;
        else if (rel == 2) turnAngle = 180;

        backtrackBacktrackDir = backDir;

        if (turnAngle == 0) {
          backtrackCurrentState = BT_RETURN_EXECUTE_MOVE;
          startMoveForward(1, moveSpeed);
        } else {
          backtrackCurrentState = BT_RETURN_EXECUTE_TURN;
          startMoveTurn(turnAngle, turnSpeed);
        }
      }
      break;

    case BT_RETURN_EXECUTE_TURN:
      if (isMovementComplete()) {
        backtrackCurDir = backtrackBacktrackDir;
        backtrackCurrentState = BT_RETURN_EXECUTE_MOVE;
        startMoveForward(1, moveSpeed);
      }
      break;

    case BT_RETURN_EXECUTE_MOVE:
      if (isMovementComplete()) {
        backtrackCurX = backtrackBacktrackTo.x;
        backtrackCurY = backtrackBacktrackTo.y;

        // Check if reached start
        if (backtrackCurX == 0 && backtrackCurY == 0) {
          digitalWrite(GREEN_LED, HIGH);
          delay(2000);
          digitalWrite(GREEN_LED, LOW);
          // Optionally stop or restart
        }

        // Continue returning if stack not empty
        if (!isStackEmpty()) {
          backtrackCurrentState = BT_RETURN_INIT;
        } else {
          // Done returning
          Serial.println("Return complete.");
          // You could reset and explore again, or stop
        }
      }
      break;
  }
}

void handleSelectDirection() {
  int idx = linearize(backtrackCurX, backtrackCurY);

  // Mark current cell as visited
  if (!backtrackVisited[idx]) {
    backtrackVisited[idx] = true;
    Serial.println("✓ Visiting (" + String(backtrackCurX) + "," + String(backtrackCurY) + ")");
    printCellInfo(backtrackCurX, backtrackCurY);
  }


  // Set up priorities: Left, Forward, Right
  backtrackPriorities[0] = (backtrackCurDir + 3) % 4;  // Left
  backtrackPriorities[1] = backtrackCurDir;            // Forward
  backtrackPriorities[2] = (backtrackCurDir + 1) % 4;  // Right

  backtrackCurrentPriorityIndex = 0;
  backtrackFoundMove = false;

  // Try the first direction
  tryNextDirection();
}

void tryNextDirection() {
  if (backtrackCurrentPriorityIndex >= 3) {
    // No valid move found, go to backtracking state
    backtrackCurrentState = BT_BACKTRACK_SELECT;
    return;
  }

  int d = backtrackPriorities[backtrackCurrentPriorityIndex];
  int nx = backtrackCurX + dx[d];
  int ny = backtrackCurY + dy[d];
  int nidx = linearize(nx, ny);

  Serial.print("  [" + String(backtrackCurrentPriorityIndex + 1) + "] Try dir=" + String(d) + " → (" + String(nx) + "," + String(ny) + ") ... ");

  if (!inBounds(nx, ny)) {

    backtrackCurrentPriorityIndex++;
    tryNextDirection();
    return;
  }
  if (isWallPresentAt(backtrackCurX, backtrackCurY, d)) {

    backtrackCurrentPriorityIndex++;
    tryNextDirection();
    return;
  }
  if (backtrackVisited[nidx]) {

    backtrackCurrentPriorityIndex++;
    tryNextDirection();
    return;
  }



  // Push current position to stack
  pushPath(backtrackCurX, backtrackCurY, backtrackCurDir);

  // Calculate turn angle
  int rel = (d - backtrackCurDir + 4) % 4;
  if (rel == 1) {
    backtrackTurnAngle = 90;
  } else if (rel == 3) {
    backtrackTurnAngle = -90;
  } else if (rel == 2) {
    backtrackTurnAngle = 180;
  } else {
    backtrackTurnAngle = 0;  // No turn needed
  }

  backtrackNextX = nx;
  backtrackNextY = ny;
  backtrackNextDir = d;
  backtrackFoundMove = true;

  if (backtrackTurnAngle == 0) {
    // No turn needed, go directly to move
    backtrackCurrentState = BT_EXECUTE_FORWARD;
    startMoveForward(1, moveSpeed);  // Non-blocking call
  } else {
    // Need to turn first
    backtrackCurrentState = BT_EXECUTE_TURN;
    startMoveTurn(backtrackTurnAngle, turnSpeed);  // Non-blocking call
  }
}

void handleCheckTarget() {
  int idx = linearize(backtrackCurX, backtrackCurY);

  // Check if reached target
  for (int i = 0; i < 4; i++) {
    if (targetCells[i] == -1) break;
    if (targetCells[i] == idx) {
      Serial.println("\n TARGET REACHED at (" + String(backtrackCurX) + "," + String(backtrackCurY) + ")!");
      digitalWrite(YELLOW_LED, HIGH);  // Switch to return mode using stac      digitalWrite(YELLOW_LED, HIGH);      // Switch to return mode using stack

      delay(500);
      digitalWrite(YELLOW_LED, LOW);

      backtrackCurrentState = BT_RETURN_INIT;
      return;
    }
  }

  // Not at target, go back to selecting direction
  backtrackCurrentState = BT_SELECT_DIRECTION;
}

void handleBacktrackSelect() {
  Serial.println("\n DEAD END at (" + String(backtrackCurX) + "," + String(backtrackCurY) + ")!");

  if (isStackEmpty()) {
    Serial.println("Stack empty - NO SOLUTION FOUND!");
    // Handle failure case
    return;
  }

  // Pop previous position from stack
  PathNode prev = popPath();
  backtrackBacktrackTo = prev;

  // Calculate direction from current to previous
  int dx_back = prev.x - backtrackCurX;
  int dy_back = prev.y - backtrackCurY;
  int backDir = -1;

  for (int d = 0; d < 4; d++) {
    if (dx[d] == dx_back && dy[d] == dy_back) {
      backDir = d;
      break;
    }
  }

  if (backDir == -1) {
    Serial.println("ERROR: Cannot determine back direction!");
    return;
  }

  // Calculate turn to face back direction
  int rel = (backDir - backtrackCurDir + 4) % 4;

  if (rel == 1) {
    backtrackTurnAngle = 90;
  } else if (rel == 3) {
    backtrackTurnAngle = -90;
  } else if (rel == 2) {
    backtrackTurnAngle = 180;
  } else {
    backtrackTurnAngle = 0;  // No turn needed
  }

  backtrackBacktrackDir = backDir;

  if (backtrackTurnAngle == 0) {
    // No turn needed, go directly to backtracking move
    backtrackCurrentState = BT_BACKTRACK_MOVE;

    startMoveForward(1, moveSpeed);
  } else {
    // Need to turn first
    backtrackCurrentState = BT_BACKTRACK_TURN;
    startMoveTurn(backtrackTurnAngle, turnSpeed);
  }
}


void calibrate() {
  Serial.println("=== STARTING SENSOR CALIBRATION ===");

  digitalWrite(Emitter, HIGH);
  delay(500);  // Wait for emitters to stabilize

  for (int i = 0; i < 3; i++) {
    int baseline = analogRead(sensorIR_Pin[i]);

    minValues[i] = baseline;
    maxValues[i] = baseline;
  }

  Serial.println("Starting calibration rotation...");
  Serial.println("Make sure robot can see both walls and open spaces!");

  for (int i = 0; i < 5000; i++) {
    analogWrite(PWM_OUTPUT1, 60);
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 1);
    analogWrite(PWM_OUTPUT2, 60);
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 0);

    for (int j = 0; j < 3; j++) {
      int value = analogRead(sensorIR_Pin[j]);
      if (value < minValues[j]) minValues[j] = value;
      if (value > maxValues[j]) maxValues[j] = value;
    }

    delay(2);
  }

  stopMotor();
  delay(200);

  for (int i = 0; i < 5000; i++) {
    analogWrite(PWM_OUTPUT1, 60);
    digitalWrite(AIN1, 1);
    digitalWrite(AIN2, 0);
    analogWrite(PWM_OUTPUT2, 60);
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 1);

    for (int j = 0; j < 3; j++) {
      int value = analogRead(sensorIR_Pin[j]);
      if (value < minValues[j]) minValues[j] = value;
      if (value > maxValues[j]) maxValues[j] = value;
    }

    if (i % 500 == 0) {
      Serial.print("Progress: ");
      Serial.print((i * 100) / 5000);
      Serial.println("% (counter-clockwise)");
    }

    delay(2);
  }

  digitalWrite(Emitter, LOW);
  stopMotor();

  Serial.println("\n=== CALIBRATION RESULTS ===");
  for (int i = 0; i < 3; i++) {
    int range = maxValues[i] - minValues[i];
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(": Min=");
    Serial.print(minValues[i]);
    Serial.print(" Max=");
    Serial.print(maxValues[i]);
    Serial.print(" Range=");
    Serial.println(range);
  }
  Serial.println("================================\n");
}


void setWallKnown(int x, int y, int dir, bool present) {
  if (!inBounds(x, y)) return;
  int idx = linearize(x, y);
  wallKnown[idx] |= BIT_DIR(dir);
  if (present) wallPresent[idx] |= BIT_DIR(dir);
  else wallPresent[idx] &= ~BIT_DIR(dir);

  // update neighbor's opposite wall if neighbor exists
  int nx = x + dx[dir];
  int ny = y + dy[dir];
  int opp = (dir + 2) % 4;
  if (inBounds(nx, ny)) {
    int nidx = linearize(nx, ny);
    wallKnown[nidx] |= BIT_DIR(opp);
    if (present) wallPresent[nidx] |= BIT_DIR(opp);
    else wallPresent[nidx] &= ~BIT_DIR(opp);
  }
}

bool isWallKnownAt(int x, int y, int dir) {
  if (!inBounds(x, y)) return true;  // treat outside as wall
  int idx = linearize(x, y);
  return (wallKnown[idx] & BIT_DIR(dir)) != 0;
}

bool isWallPresentAt(int x, int y, int dir) {
  if (!inBounds(x, y)) return true;  // outside = wall
  int idx = linearize(x, y);
  return (wallPresent[idx] & BIT_DIR(dir)) != 0;
}

void SensorUpdateWalls() {
  readWall();
  bool left_wall = sensorValue[0] < (minValues[0] + maxValues[0]) / 2;
  bool front_wall = sensorValue[1] < (minValues[1] + maxValues[1]) / 2;
  bool right_wall = sensorValue[2] < (minValues[2] + maxValues[2]) / 2;

  int frontDir = curDir;
  int leftDir = (curDir + 3) % 4;
  int rightDir = (curDir + 1) % 4;
  Serial.print("front wall : ");
  Serial.print(front_wall);
  Serial.print(" left wall : ");
  Serial.print(left_wall);
  Serial.print(" right wall : ");
  Serial.println(right_wall);
  setWallKnown(curX, curY, frontDir, front_wall);
  setWallKnown(curX, curY, leftDir, left_wall);
  setWallKnown(curX, curY, rightDir, right_wall);

  // if (front_wall)
  //   alignFront();
}

void printAllCells() {
  Serial.println("=== Map status ===");
  for (int y = MAZE_N - 1; y >= 0; --y) {
    for (int x = 0; x < MAZE_N; ++x) {
      int idx = linearize(x, y);
      Serial.print("Cell ");
      Serial.print(x);
      Serial.print(",");
      Serial.print(y);
      Serial.print(" idx:");
      Serial.print(idx);
      Serial.print(" known:");
      Serial.print(wallKnown[idx], BIN);
      Serial.print(" pres:");
      Serial.print(wallPresent[idx], BIN);
      Serial.print(" vis:");
      Serial.println(visited[idx] ? 1 : 0);
    }
  }
  Serial.println("==================");
}

void printCellInfo(int x, int y) {
  int idx = linearize(x, y);
  Serial.print("Cell ");
  Serial.print(x);
  Serial.print(",");
  Serial.print(y);
  Serial.print(" known:");
  Serial.print(wallKnown[idx], BIN);
  Serial.print(" pres:");
  Serial.print(wallPresent[idx], BIN);
  Serial.print(" vis:");
  Serial.println(visited[idx] ? 1 : 0);
}

void clearMap() {
  for (int i = 0; i < CELLS; ++i) {
    wallKnown[i] = 0;
    wallPresent[i] = 0;
    visited[i] = false;
  }
}