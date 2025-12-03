// #define ENCODER_DO_NOT_USE_INTERRUPTS // Buka komentar jika mengalami masalah dengan interrupt
#include "EEPROM.h"
#include "EncoderMicroMouse.h"
#include "Movement.h"
#include "FloodFill.h"
// --- PIN TEGANGAN BATERAI ---
#define VBatt A7  // Pin analog untuk membaca tegangan baterai (tidak digunakan dalam logika kode ini)
// --- PIN TOMBOL START ---
#define Start_Button A6  // Pin analog untuk tombol start (tidak digunakan dalam logika kode ini)

// Mendefinisikan state-state berbeda yang bisa dimiliki robot selama operasinya.
enum RobotState {
  STATE_IDLE,             // Robot menunggu (tidak aktif memecahkan labirin)
  STATE_SENSE_UPDATE,     // Robot mendeteksi dinding, memperbarui peta, menghitung jalur
  STATE_EXECUTE_TURN,     // Robot sedang mengeksekusi belokan
  STATE_EXECUTE_FORWARD,  // Robot sedang bergerak maju satu atau lebih sel
  STATE_ALIGN_FRONT,      // Robot menyesuaikan posisi jika terlalu dekat dengan dinding depan setelah bergerak
  STATE_REACHED_GOAL      // Robot telah mencapai sel tujuan
};

RobotState currentState = STATE_IDLE;       // Status saat ini dari robot
RobotState nextState = STATE_SENSE_UPDATE;  // Status untuk beralih setelah IDLE (memulai sensing/planning)

// Variabel untuk pengaturan waktu penyejajaran
unsigned long stateStartTime = 0;
const unsigned long alignmentDuration = 200;  // Durasi penyejajaran depan (ms)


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

  setWallKnown(1, 2, SOUTH, true);
  // setWallKnown(1, 2, EAST, true);
  setWallKnown(1, 2, WEST, true);

  setWallKnown(0, 3, SOUTH, true);
}

void setup() {
  Serial.begin(115200);  // Inisialisasi komunikasi serial untuk debugging

  // Atur mode pin
  encoderSetup();
  pinMode(Start_Button, INPUT);
  pinMode(VBatt, INPUT);
  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(Emitter, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWM_OUTPUT1, OUTPUT);
  pinMode(PWM_OUTPUT2, OUTPUT);

  delay(2000);  // Jeda singkat

  // Inisialisasi contoh labirin (atau muat dari EEPROM)
  initMaze();
  // Atau muat peta yang disimpan sebelumnya: if (!loadMapFromEEPROM()) { clearMap(); }

  // Atur posisi dan arah awal robot
  curX = startX = 0;
  curY = startY = 0;
  curDir = NORTH;

  // Tentukan sel-sel tujuan (saat ini diatur ke (0,1))
  int mid = MAZE_N / 2;

  targetCells[0] = linearize(3,0);  // Sel tujuan 1
  targetCells[1] = -1;               // Tidak digunakan
  targetCells[2] = -1;               // Tidak digunakan
  targetCells[3] = -1;               // Tidak digunakan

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



  currentState = STATE_SENSE_UPDATE;  //Memulai currentState dengan STATE_SENSE_UPDATE
  Serial.println("START ROBOT");
  // currentState = STATE_IDLE;
  // stateStartTime = millis();  // Mulai timer durasi penyejajaran
}
// --- FUNGSI LOOP UTAMA ---
// Berjalan terus-menerus
void loop() {
  // Mesin Status: Eksekusi tindakan berdasarkan status saat ini
  switch (currentState) {
    case STATE_IDLE:
      // Robot sedang menunggu. Bisa menunggu tekanan tombol atau perintah serial di sini.
      // readWall();
      // encUpdate();
      // int Value = getInfraredOffset();
      // Serial.println("Value OffSet: " + String(Value));
      // Serial.println("EncoderLeft Count: " + String(encoderLeftCount));
      // Serial.println("EncoderRight Count: " + String(encoderRightCount));
      // delay(100);
      break;

    case STATE_SENSE_UPDATE:
      {
        // 1. Deteksi dinding menggunakan sensor IR
        // SensorUpdateWalls();
        // 2. Tandai sel saat ini sebagai telah dikunjungi
        int curIdx = linearize(curX, curY);
        visited[curIdx] = true;
        // 3. Hitung jarak flood fill dari tujuan
        computeFlood();

       // Periksa apakah sel saat ini adalah tujuan
        bool targetReached = false;
        for (int t = 0; t < 4; t++) {
          if (targetCells[t] != -1 && curIdx == targetCells[t]) {
            targetReached = true;
            break;
          }
        }
        if (targetReached) {
          Serial.println("=== TUJUAN DICAPAI ===");
          saveMapToEEPROM();  // Simpan peta yang dipelajari
          stopMotor();
          currentState = STATE_REACHED_GOAL;
          return;
        }


        // 4. Tentukan arah berikutnya untuk bergerak berdasarkan nilai flood
        int nextDir = selectNextDirection();
        Serial.println("ArahBerikutnya: " + String(nextDir));

        // Periksa apakah tidak ada gerakan valid yang mungkin (terjebak)
        if (nextDir < 0) {
          Serial.println("Tidak ada arah berikutnya yang valid! Terjebak.");
          stopMotor();
          currentState = STATE_REACHED_GOAL;  // Atau tangani status terjebak secara berbeda
          return;
        }

        // 5. Tentukan belokan yang diperlukan untuk menghadap ke arah berikutnya
        int rel = (nextDir - curDir + 4) % 4;  // Belokan relatif (0=lurus, 1=kanan, 2=putar balik, 3=kiri)
        if (rel == EAST) {                     // Belok kanan
          targetTurnAngle = 90;
          curDir = (curDir + 1) % 4;
        } else if (rel == WEST) {  // Belok kiri
          targetTurnAngle = -90;
          curDir = (curDir + 3) % 4;
        } else if (rel == SOUTH) {  // Putar balik
          targetTurnAngle = 180;
          curDir = (curDir + 2) % 4;
        } else {  // Tidak perlu belok (rel == NORTH)
          targetTurnAngle = 0;
        }

        // 6. Beralih ke status eksekusi yang sesuai
        if (targetTurnAngle != 0) {
          currentState = STATE_EXECUTE_TURN;
          // Serial.println("Mulai EKSEKUSI BELOKAN");
          // Simpan jumlah encoder pada awal belokan
          encStart1_move = encoderLeftCount;
          encStart2_move = encoderRightCount;
          prevTurnError = 0;  // Atur ulang error PID untuk belokan
        } else {
          // Tidak perlu belok, langsung ke gerakan maju
          currentState = STATE_EXECUTE_FORWARD;

          encStart1_move = encoderLeftCount;
          encStart2_move = encoderRightCount;
          prevDistError = 0;
          prevAngleError = 0;
        }
        break;
      }
    case STATE_EXECUTE_TURN:
      {
        // Eksekusi belokan yang dihitung
        // Serial.println("Belokan BERGERAK");

        MoveTurn(targetTurnAngle, turnSpeed);

        if (movementComplete) {
          // Belokan selesai, sekarang bergerak maju satu sel
          currentState = STATE_EXECUTE_FORWARD;
          // Atur ulang jumlah encoder untuk gerakan maju
          encStart1_move = encoderLeftCount;
          encStart2_move = encoderRightCount;
          prevDistError = 0;
          prevAngleError = 0;
          movementComplete = false;  // Atur ulang flag untuk tindakan berikutnya
        }
        break;
      }

    case STATE_EXECUTE_FORWARD:
      // Eksekusi gerakan maju
      static int16_t count_Move = 0;
      count_Move++;
      if (count_Move >= 100) {
        moveForward(1, moveSpeed);  //Maju 1 cell
        count_Move = 0;
        if (movementComplete) {
          // Perbarui posisi logis robot setelah gerakan selesai
          curX += dx[curDir];
          curY += dy[curDir];

          if (!inBounds(curX, curY)) {
            Serial.println("ERROR: Bergerak keluar batas!");
            stopMotor();
            currentState = STATE_IDLE;  // Atau tangani error secara berbeda
            return;
          }

          // // Periksa apakah robot perlu menyejajarkan dengan dinding depan setelah bergerak
          readWall();                  // Baca sensor lagi setelah berhenti
          if (sensorValue[1] < 100) {  // Sensor depan menunjukkan dinding dekat
            currentState = STATE_ALIGN_FRONT;
            stateStartTime = millis();  // Mulai timer durasi penyejajaran
          } else {
            //   // Tidak perlu penyejajaran, kembali ke sensing/planning
            currentState = STATE_SENSE_UPDATE;
          }
          movementComplete = false;  // Atur ulang flag untuk tindakan berikutnya
        }
      }

      break;

    case STATE_ALIGN_FRONT:
      // Sejajarkan robot sejajar dengan dinding depan jika diperlukan
      if (millis() - stateStartTime >= alignmentDuration) {
        // Waktu penyejajaran habis, berhenti dan kembali ke sensing
        stopMotor();
        currentState = STATE_SENSE_UPDATE;
        // currentState = STATE_ALIGN_FRONT;

      } else {
        // Baca sensor dan sesuaikan posisi sedikit
        readWall();
        int16_t front_error = sensorValue[1] - 100;
        int16_t correction_front = 0.1 * front_error;
        correction_front = constrain(correction_front, -80, 80);

        // int16_t wallOffset = getInfraredOffset();
        // int16_t sideCorrections = constrain(wallOffset, -20, 20);

        int leftSpeed = correction_front;
        int rightSpeed = correction_front;

        Serial.print("correction_Front: " + String(correction_front));
        // Serial.print(" sideCorrections: " + String(sideCorrections));
        Serial.print(" leftSpeed: " + String(leftSpeed));
        Serial.println(" rightSpeed: " + String(rightSpeed));




        setMotorSpeed(leftSpeed, rightSpeed);
        delay(5);
      }
      break;

    case STATE_REACHED_GOAL:
      // Robot telah mencapai tujuan. Hentikan motor dan tunggu perintah lebih lanjut melalui serial.
      stopMotor();
      digitalWrite(GREEN_LED, HIGH);
      digitalWrite(RED_LED, HIGH);
      // saveMapToEEPROM();
      printCellInfo();

      if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        int index = input.toInt();
        Serial.print("Input diterima: ");
        Serial.println(input);
        Serial.print("Indeks yang diuraikan: ");
        Serial.println(index);
        // Contoh: Izinkan mengubah tujuan melalui input serial 0-3
        if (index >= 0 && index <= 3) {
  
          // // Atur ulang posisi robot dan mulai eksplorasi lagi
          curX = startX;
          curY = startY;
          curDir = NORTH;
          currentState = STATE_SENSE_UPDATE;
        } else {
          Serial.println("Input tidak valid. Silakan masukkan 0, 1, 2, atau 3.");
        }
      }
      break;

    default:
      Serial.println("ERROR: Status tidak dikenal!");
      currentState = STATE_IDLE;
      break;
  }
}