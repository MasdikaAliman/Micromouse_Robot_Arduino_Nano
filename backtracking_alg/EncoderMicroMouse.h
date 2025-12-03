
#ifndef ENCODER_MICROMOUSE_H
#define ENCODER_MICROMOUSE_H
//Encoder Kanan
#define ENC_A1 2
#define ENC_B1 5

// Encoder Kiri
#define ENC_A2 3
#define ENC_B2 4

volatile int32_t encoderLeftCount, encoderRightCount;
unsigned long lastTimeEncoder = 0;

void rightEncoderISR();
void leftEncoderISR();
double calculateRPM();
void encoderSetup();


void rightEncoderISR() {
  static bool lastA = 0;
  static bool lastB = 0;
  bool newA = digitalRead(ENC_A1);
  bool newB = digitalRead(ENC_B1);

  if (newA != lastA) {  // A changed
    if (newA == newB)
      encoderRightCount--;

    else
      encoderRightCount++;
  }
  lastA = newA;
  lastB = newB;
}
void leftEncoderISR() {
  static bool lastA = 0;
  static bool lastB = 0;
  bool newA = digitalRead(ENC_A2);
  bool newB = digitalRead(ENC_B2);

  if (newA != lastA) {  // A changed
    if (newA != newB)

      encoderLeftCount--;
    else
      encoderLeftCount++;
  }
  lastA = newA;
  lastB = newB;
}
void encoderSetup() {
  pinMode(ENC_A1, INPUT);
  pinMode(ENC_B1, INPUT);

  encoderLeftCount = 0;
  encoderRightCount = 0;

  pinMode(ENC_A2, INPUT);
  pinMode(ENC_B2, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_A1), rightEncoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_A2), leftEncoderISR, CHANGE);
}
double calculateRPM() {
  unsigned long now = micros();
  int32_t new_pulse1 = encoderLeftCount;
  encoderLeftCount = 0;
  double deltaTime = now - lastTimeEncoder;
  lastTimeEncoder = now;
  
  double rpm = ((double)new_pulse1 / 407 / 30.0) / (deltaTime / 1e6) * 60.0;
  return rpm;
}



#endif