#ifndef MOTOR_H
#define MOTOR_H
#include "util/atomic.h"
// --- PIN SENSOR IR ---
// Pin-pin analog ini membaca nilai dari sensor jarak Infrared.
#define S1 A0  // Sensor Kiri
#define S2 A1  // Sensor Depan
#define S3 A2  // Sensor Kanan

#define PWM_OUTPUT1 9   // PWM untuk motor kiri
#define PWM_OUTPUT2 10  // PWM untuk motor kanan
// Motor Kiri
#define AIN1 7
#define AIN2 A5
// Motor Kanan
#define BIN1 8
#define BIN2 A4

// --- PIN LED INDIKATOR ---
// LED untuk menunjukkan status deteksi dinding secara visual.
#define RED_LED 11     // LED untuk dinding kanan terdeteksi
#define GREEN_LED 6    // LED untuk dinding depan terdeteksi
#define YELLOW_LED 13  // LED YELLOW



// --- DIMENSI ENCODER DAN ROBOT ---
#define TOTAL_PULSE 407.0     // Jumlah pulsa yang dihasilkan encoder per satu putaran penuh roda
#define CENTER_TO_WHEEL 50.0  // Jarak dari pusat robot ke pusat roda (mm)
#define RADIUS_WHEEL 15.0     // Jari-jari roda robot (mm)
// Jumlah langkah yang diperlukan per derajat rotasi robot (untuk perhitungan belok)
#define STEPS_PER_DEGREE (TOTAL_PULSE * CENTER_TO_WHEEL) / (360.0 * RADIUS_WHEEL)


// --- PIN AKTIVATOR SENSOR IR ---
#define Emitter 12  // Pin digital untuk menyalakan/mematikan pemancar IR

int sensorValue[3];  // Menyimpan pembacaan analog mentah atau terpetakan dari 3 sensor IR [kiri, depan, kanan]
// Nilai kalibrasi untuk memetakan pembacaan sensor mentah ke rentang 0-1000
int minValues[3] = { 44, 154, 40 }, maxValues[3] = { 1015, 1015, 1010 };
int sensorIR_Pin[3] = { S1, S2, S3 };  // Array yang menyimpan nomor pin sensor


bool movementComplete = false;  // Flag yang menunjukkan apakah gerakan/belokan saat ini selesai
int targetTurnAngle = 0;        // Sudut (dalam derajat) untuk belokan yang akan dieksekusi (misalnya, -90, 90, 180)
int moveSpeed = 80;             // Kecepatan target untuk gerakan maju
int turnSpeed = 80;             // Kecepatan target untuk belokan
// Variabel Profil Kecepatan (untuk percepatan/perlambatan halus)
float currentProfiledSpeed = 0;  // Kecepatan saat ini yang digunakan dalam profil (mulai dari 0)
bool accelerating = true;        // Flag untuk melacak apakah robot sedang mempercepat atau memperlambat

// Gain Kontroler PID (untuk kecepatan, sudut, dan koreksi belokan)
float kp = 0.5, kd = 0.05;          // Untuk menjaga garis lurus (koreksi sudut)
float kp_rot = 5.0, kd_rot = 0.05;  // Untuk eksekusi belokan (tidak sepenuhnya PID, tetapi konsep serupa)
// float kp_wall_correction = 5.0; // (Didefinisikan tetapi tidak digunakan dalam logika kode ini)
int outAngle = 0;                             // Output dari kontroler koreksi sudut
long encStart1_move = 0, encStart2_move = 0;  // Jumlah encoder pada awal tindakan *saat ini* bergerak/belok
long prevDistError = 0, prevAngleError = 0;   // Error sebelumnya untuk komponen turunan dalam PID
long prevTurnError = 0;                       // Error sebelumnya untuk koreksi belokan PID





int16_t getInfraredOffset();                        // Menghitung offset berdasarkan sensor sisi (tidak digunakan dalam logika utama)
void readWall();                                    // Membaca nilai sensor dan memetakannya
void calibrate();                                   // Kalibrasi sensor IR
void moveForward(int blocks, int speed);            // Bergerak maju sejumlah sel tertentu
void MoveTurn(int angle, int max_speed);            // Belokkan robot sebesar sudut tertentu
void stopMotor();                                   // Menghentikan kedua motor
void setMotorSpeed(int leftSpeed, int rightSpeed);  // Mengatur kecepatan dan arah untuk kedua motor

// --- FUNGSI SENSOR ---
// Baca sensor IR dan petakan nilai mentah ke rentang 0-1000 yang telah dikalibrasi
void readWall() {
  static unsigned long prevReadWallTime = 0;

  if (millis() - prevReadWallTime > 10) {
    prevReadWallTime = millis();
    digitalWrite(Emitter, HIGH);  // Nyalakan pemancar IR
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

// Hitung nilai offset berdasarkan sensor sisi (potensial untuk mengikuti dinding)
int16_t getInfraredOffset() {
  //MID OFF WALL
  // Sensor[0]: 922 Sensor[1]: 825 Sensor[2]: 753

  int16_t left_val = sensorValue[0] - 800;   // Nilai sensor kiri relatif terhadap 800
  int16_t right_val = 753 - sensorValue[2];  // Nilai sensor kanan relatif terhadap 800
  int16_t val = left_val - right_val;        // Hitung offset

  bool left_lost = (sensorValue[0] > 800);
  bool right_lost = (sensorValue[2] > 753);

  if (!left_lost && !right_lost) {
    val = sensorValue[0] > sensorValue[2] ? right_val : left_val;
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


// --- FUNGSI PERGERAKAN ---
// Bergerakkan robot maju sejumlah sel tertentu dengan profil kecepatan
void moveForward(int blocks, int maxSpeed) {
  // Konstanta untuk profil percepatan/perlambatan
  const float accelerationRate = 0.5;
  const float decelerationRate = 0.7;
  const float startSpeed = 30.0;
  const float distanceToStartDeceleration = 100;  // Jumlah encoder sebelum target untuk mulai melambat

  // Hitung jumlah langkah encoder total yang dibutuhkan untuk bergerak sejauh 'blocks'
  // (165mm adalah jarak per sel, keliling roda adalah 2*PI*RADIUS_WHEEL)
  // int targetSteps = blocks * 175 * (TOTAL_PULSE / (2 * 3.14159 * RADIUS_WHEEL));
  // int targetSteps = blocks * 1650;  //In Millimeters
  int targetSteps = blocks * (200 / (2 * M_PI * RADIUS_WHEEL) * TOTAL_PULSE);  //In Millimeters


  // Dapatkan nilai encoder saat ini relatif terhadap awal gerakan ini
  // encUpdate();
  readWall();


  long leftCount = 0, rightCount = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    leftCount = encoderLeftCount;
    rightCount = encoderRightCount;
  }

  long rightEnc = (rightCount - encStart2_move);
  long leftEnc = (leftCount - encStart1_move);
  long avgEnc = (leftEnc + rightEnc) / 2;  // Rata-rata jumlah encoder untuk jarak yang ditempuh

  // Periksa apakah jarak target telah tercapai
  if (avgEnc >= targetSteps || sensorValue[1] < 100) {  // Izinkan toleransi kecil
    stopMotor();
    movementComplete = true;
    currentProfiledSpeed = 0;  // Atur ulang untuk gerakan berikutnya
    accelerating = true;
    return;
  }

  // --- Logika Profil Kecepatan ---
  if (accelerating) {
    // Fase percepatan
    if (currentProfiledSpeed < maxSpeed) {
      currentProfiledSpeed += accelerationRate;
      if (currentProfiledSpeed > maxSpeed) currentProfiledSpeed = maxSpeed;
    }
    // Mulai perlambatan ketika sudah cukup dekat dengan target
    if ((targetSteps - avgEnc) <= distanceToStartDeceleration) {
      accelerating = false;
    }
  } else {
    // Fase perlambatan
    if (currentProfiledSpeed > startSpeed) {
      currentProfiledSpeed -= decelerationRate;
      if (currentProfiledSpeed < startSpeed) currentProfiledSpeed = startSpeed;
    }
  }

  readWall();

  // --- Logika Koreksi Sudut (Jaga robot tetap lurus) ---
  long angleError = rightEnc - leftEnc;                  // Perbedaan menunjukkan penyimpangan dari garis lurus
  float P_angle = 2.0 * angleError;                      // Komponen proporsional
  float D_angle = 0.05 * (angleError - prevAngleError);  // Komponen turunan
  outAngle = P_angle + D_angle;                          // Nilai koreksi total
  prevAngleError = angleError;                           // Simpan untuk iterasi berikutnya



  //WallCorrection
  // long wallError = 0.3 * (sensorValue[0] - sensorValue[2]);
  long wallError = 0.15 * getInfraredOffset();
  wallError = constrain(wallError, -50, 50);
  // Terapkan koreksi ke kecepatan motor
  // int leftSpeed = (int)currentProfiledSpeed + outAngle - wallError;
  // int rightSpeed = (int)currentProfiledSpeed - outAngle + wallError;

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


  // int leftSpeed = (int)currentProfiledSpeed + outAngle ;
  // int rightSpeed = (int)currentProfiledSpeed - outAngle ;

  // int leftSpeed = (int)currentProfiledSpeed - wallError;
  // int rightSpeed = (int)currentProfiledSpeed + wallError;

  Serial.print("wall Correction: " + String(wallError));
  Serial.print(" outAngle: " + String(outAngle));
  Serial.print(" left Speed:" + String(leftSpeed));
  Serial.println(" right Speed:" + String(rightSpeed));

  // Batasi kecepatan dalam batas
  leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  setMotorSpeed(leftSpeed, rightSpeed);  // Kirim kecepatan ke motor
  // delay(100);
}




// Belokkan robot sebesar sudut tertentu dengan profil kecepatan
void MoveTurn(int angle, int max_speed) {
  // Hitung jumlah langkah encoder target untuk belokan (mengasumsikan 740 hitungan per 90 derajat)
  float targetSteps = (740.0f / 180.0f) * abs(angle);

  // Konstanta untuk profil percepatan/perlambatan
  const float accelerationRate = 0.5;
  const float decelerationRate = 0.7;
  const float startSpeed = 30.0;
  const float countTurnStartDecelarate = 100;  // Jumlah encoder sebelum target untuk mulai melambat

  bool clockwise = (angle > 0);  // Tentukan arah belokan

  long leftCount = 0, rightCount = 0;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    leftCount = encoderLeftCount;
    rightCount = encoderRightCount;
  }

  long currRight = (rightCount - encStart2_move);
  long currLeft = leftCount - encStart1_move;
  long diffEnc = labs(currLeft - currRight) / 2;  // Perbedaan absolut (besarnya belokan yang telah diselesaikan)

  // Periksa apakah sudut belokan target telah tercapai
  if (diffEnc >= targetSteps) {  // Izinkan toleransi kecil
    stopMotor();
    movementComplete = true;
    currentProfiledSpeed = 0;  // Atur ulang untuk gerakan berikutnya
    accelerating = true;
    return;
  }

  // --- Logika Profil Kecepatan ---
  if (accelerating) {
    // Fase percepatan
    if (currentProfiledSpeed < max_speed) {
      currentProfiledSpeed += accelerationRate;
      if (currentProfiledSpeed > max_speed) currentProfiledSpeed = max_speed;
    }
    // Mulai perlambatan ketika sudah cukup dekat dengan target
    if ((targetSteps - diffEnc) <= countTurnStartDecelarate) {
      accelerating = false;
    }
  } else {
    // Fase perlambatan
    if (currentProfiledSpeed > startSpeed) {
      currentProfiledSpeed -= decelerationRate;
      if (currentProfiledSpeed < startSpeed) currentProfiledSpeed = startSpeed;
    }
  }

  // --- Logika Koreksi Belokan (Jaga belokan tetap halus) ---
  // Catatan: Logika ini agak tidak pas untuk belokan, biasanya menggunakan error diffEnc vs targetSteps
  long turnError = labs(currLeft) - labs(currRight);     // Perbedaan dalam jumlah encoder (seharusnya mendekati nol jika belokan benar)
  float P_angle = kp_rot * turnError;                    // Komponen proporsional untuk keseimbangan belokan
  float D_angle = kd_rot * (turnError - prevTurnError);  // Komponen turunan
  int outTurn = P_angle + D_angle;                       // Nilai koreksi total
  prevTurnError = turnError;                             // Simpan untuk iterasi berikutnya

  // Hitung kecepatan motor berdasarkan arah belokan dan koreksi
  int leftSpeed, rightSpeed;
  if (clockwise) {
    // Untuk searah jarum jam, roda kiri maju, roda kanan mundur
    leftSpeed = (currentProfiledSpeed - outTurn);    // Terapkan koreksi
    rightSpeed = -(currentProfiledSpeed + outTurn);  // Terapkan koreksi dan balik arah
  } else {                                           // Berlawanan arah jarum jam
    // Untuk berlawanan arah jarum jam, roda kiri mundur, roda kanan maju
    leftSpeed = -(currentProfiledSpeed - outTurn);  // Terapkan koreksi dan balik arah
    rightSpeed = (currentProfiledSpeed + outTurn);  // Terapkan koreksi
  }

  // Batasi kecepatan dalam batas
  leftSpeed = constrain(leftSpeed, -max_speed, max_speed);
  rightSpeed = constrain(rightSpeed, -max_speed, max_speed);

  setMotorSpeed(leftSpeed, rightSpeed);  // Kirim kecepatan ke motor
}

// Hentikan kedua motor
void stopMotor() {
  analogWrite(PWM_OUTPUT1, 0);  // Hentikan PWM motor kiri
  digitalWrite(AIN1, 0);        // Atur pin arah ke status berhenti
  digitalWrite(AIN2, 1);
  analogWrite(PWM_OUTPUT2, 0);  // Hentikan PWM motor kanan
  digitalWrite(BIN1, 0);        // Atur pin arah ke status berhenti
  digitalWrite(BIN2, 1);
}

// Atur kecepatan untuk kedua motor (positif = maju, negatif = mundur)
void setMotorSpeed(int leftSpeed, int rightSpeed) {
  bool leftReverse = leftSpeed < 0;
  bool rightReverse = rightSpeed < 0;

  analogWrite(PWM_OUTPUT1, abs(leftSpeed));   // Atur duty cycle PWM untuk motor kiri
  analogWrite(PWM_OUTPUT2, abs(rightSpeed));  // Atur duty cycle PWM untuk motor kanan

  // Atur pin arah berdasarkan tanda kecepatan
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


// --- FUNGSI KALIBRASI ---
// Jalankan fungsi ini untuk menemukan nilai min dan maks untuk sensor IR
void calibrate() {
  Serial.println("=== MULAI KALIBRASI SENSOR ===");

  digitalWrite(Emitter, HIGH);  // Nyalakan pemancar IR
  delay(100);                   // Tunggu pemancar stabil

  // Inisialisasi min/maks dengan pembacaan pertama (atau gunakan nilai yang ada)
  Serial.println("Mendapatkan pembacaan awal...");
  for (int i = 0; i < 3; i++) {
    int baseline = analogRead(sensorIR_Pin[i]);
    minValues[i] = baseline;  // Mulai dengan pembacaan pertama
    maxValues[i] = baseline;
  }

  Serial.println("Mulai rotasi kalibrasi...");
  Serial.println("Pastikan robot bisa melihat dinding dan ruang terbuka!");

  // Putar perlahan searah jarum jam
  for (int i = 0; i < 5000; i++) {
    analogWrite(PWM_OUTPUT1, 60);  // Atur kecepatan rendah
    digitalWrite(AIN1, 0);         // Atur arah
    digitalWrite(AIN2, 1);
    analogWrite(PWM_OUTPUT2, 60);
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 0);

    // Ambil sampel sensor
    for (int j = 0; j < 3; j++) {
      int value = analogRead(sensorIR_Pin[j]);
      if (value < minValues[j]) minValues[j] = value;
      if (value > maxValues[j]) maxValues[j] = value;
    }

    delay(2);  // Jeda kecil untuk stabilitas sensor
  }

  // Jeda singkat
  stopMotor();
  delay(200);

  // Putar perlahan berlawanan arah jarum jam
  for (int i = 0; i < 5000; i++) {
    analogWrite(PWM_OUTPUT1, 60);  // Atur kecepatan rendah
    digitalWrite(AIN1, 1);         // Atur arah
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
      Serial.print("Progres: ");
      Serial.print((i * 100) / 5000);
      Serial.println("% (berlawanan arah jarum jam)");
    }

    delay(2);
  }

  // Hentikan semuanya
  digitalWrite(Emitter, LOW);
  stopMotor();

  // Cetak hasil
  Serial.println("\n=== HASIL KALIBRASI ===");
  for (int i = 0; i < 3; i++) {
    int range = maxValues[i] - minValues[i];
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(": Min=");
    Serial.print(minValues[i]);
    Serial.print(" Maks=");
    Serial.print(maxValues[i]);
    Serial.print(" Rentang=");
    Serial.println(range);
  }
  Serial.println("================================\n");
}


#endif