// ============================================================
//  Spherical Coordinate Training System
//  - Theta: 360° (azimuthal, bottom motor, vertical axis)
//  - Phi:   0–180° (elevation, top motor, horizontal axis)
//
//  CALIBRATION STRATEGY:
//    Manually place arm vertical (phi=0°) before power-on.
//    Code calls setCurrentPosition(0) at startup — no sweep.
//
//  FIX 1: STEPS_PER_DEG_PHI corrected to (STEPS_PER_REV/2) / PHI_RANGE_DEG
//  FIX 2: Both theta and phi use 16-sample buffer + 3° deadband
//         to suppress ±2° potentiometer noise at rest.
// ============================================================

#include <AccelStepper.h>
#include <Wire.h>
#include <U8g2lib.h>

// ---- Pin definitions ----------------------------------------
#define STEP_THETA    2
#define DIR_THETA     3
#define EN_THETA      4

#define STEP_PHI      5
#define DIR_PHI       6
#define EN_PHI        7

#define LED_RED       9
#define LED_GREEN     10
#define LED_BLUE      11

#define POT_THETA     A0
#define POT_PHI       A1

// ---- OLED (SH1106 128x64 via U8g2) -------------------------
U8G2_SH1106_128X64_NONAME_1_HW_I2C u8g2(U8G2_R0);

// ---- Steppers -----------------------------------------------
AccelStepper stepperTheta(AccelStepper::DRIVER, STEP_THETA, DIR_THETA);
AccelStepper stepperPhi  (AccelStepper::DRIVER, STEP_PHI,   DIR_PHI);

// ---- Mechanical constants -----------------------------------
const float STEPS_PER_REV       = 200.0;
const float THETA_RANGE_DEG     = 360.0;
const float PHI_RANGE_DEG       = 180.0;
const float STEPS_PER_DEG_THETA = STEPS_PER_REV / THETA_RANGE_DEG;
const float STEPS_PER_DEG_PHI   = (STEPS_PER_REV / 2.0) / PHI_RANGE_DEG;

// Phi software limits
const float PHI_MIN_DEG = 0.0;
const float PHI_MAX_DEG = 180.0;

// ---- Pot smoothing ------------------------------------------
// Both axes use 16 samples to average out noisy pot readings
const int NUM_SAMPLES = 16;
int thetaSamples[NUM_SAMPLES];
int phiSamples[NUM_SAMPLES];
int thetaSampleIndex = 0;
int phiSampleIndex   = 0;

// ---- Deadband -----------------------------------------------
// Both axes use 3.0° deadband to suppress ±2° pot noise at rest
const float THETA_DEADBAND = 3.0;
const float PHI_DEADBAND   = 3.0;

// ---- State --------------------------------------------------
float thetaCurrent = 0.0;
float phiCurrent   = PHI_MIN_DEG;
float thetaTarget  = 90.0;
float phiTarget    = 45.0;

// ---- On-target hold logic -----------------------------------
unsigned long onTargetSince = 0;
bool wasOnTarget = false;
const unsigned long HOLD_MS = 2000;

// ---- Display rate limiting ----------------------------------
float thetaLastDisplayed = -999.0;
float phiLastDisplayed   = -999.0;

// ---- Prototypes ---------------------------------------------
void  softCalibrate();
void  generateNewTarget();
float angularDiff(float a, float b);
void  setLED(int r, int g, int b);
void  updateLED(float error);
void  updateDisplay(float error, bool onTarget);
float smoothedAngle(int samples[], int numSamples, float rangeDeg);
void  showSplashScreen();

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(EN_THETA, OUTPUT); digitalWrite(EN_THETA, LOW);
  pinMode(EN_PHI,   OUTPUT); digitalWrite(EN_PHI,   LOW);

  pinMode(LED_RED,   OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE,  OUTPUT);
  setLED(255, 0, 0);

  stepperTheta.setMaxSpeed(600.0);
  stepperTheta.setAcceleration(300.0);
  stepperPhi.setMaxSpeed(400.0);
  stepperPhi.setAcceleration(200.0);

  u8g2.begin();
  showSplashScreen();
  u8g2.setFont(u8g2_font_6x12_tr);

  // Pre-fill both sample buffers at boot
  for (int i = 0; i < NUM_SAMPLES; i++) {
    thetaSamples[i] = analogRead(POT_THETA);
    phiSamples[i]   = analogRead(POT_PHI);
    delay(2);
  }

  softCalibrate();

  randomSeed(analogRead(A2));
  generateNewTarget();

  Serial.println(F("System ready."));
}

// ============================================================
//  STARTUP SPLASH
// ============================================================
void showSplashScreen() {
  const unsigned long splashStart = millis();

  while (millis() - splashStart < 10000UL) {
    u8g2.firstPage();
    do {
      // Top-left: small partial sphere (clean outline)
      u8g2.drawCircle(-2, -2, 12, U8G2_DRAW_ALL);

      // Top-right: larger sphere with a thin ring (Saturn-like)
      u8g2.drawCircle(124, 4, 14, U8G2_DRAW_ALL);
      u8g2.drawEllipse(124, 4, 20, 6, U8G2_DRAW_ALL);

      // Bottom-left: textured medium sphere (dots + subtle line)
      u8g2.drawCircle(6, 58, 12, U8G2_DRAW_ALL);
      u8g2.drawPixel(2, 54);
      u8g2.drawPixel(8, 52);
      u8g2.drawPixel(12, 58);
      u8g2.drawPixel(5, 62);
      u8g2.drawLine(0, 58, 14, 58);

      // Bottom-right: smallest minimal sphere
      u8g2.drawCircle(123, 59, 7, U8G2_DRAW_ALL);

      // Center lockup: phrase preserved as "Welcome To Rotora"
      // in a balanced two-line composition for readability.
      u8g2.setFont(u8g2_font_logisoso20_tf);
      const char* line1 = "Welcome";
      const char* line2 = "To Rotora";
      int w1 = u8g2.getStrWidth(line1);
      int w2 = u8g2.getStrWidth(line2);
      int totalH = 26;
      int yStart = (64 - totalH) / 2 + 16;

      u8g2.drawStr((128 - w1) / 2, yStart, line1);
      u8g2.drawStr((128 - w2) / 2, yStart + 14, line2);
    } while (u8g2.nextPage());

    delay(30);
  }
}

// ============================================================
//  LOOP
// ============================================================
void loop() {

  // Update rolling buffers independently
  thetaSamples[thetaSampleIndex] = analogRead(POT_THETA);
  thetaSampleIndex = (thetaSampleIndex + 1) % NUM_SAMPLES;

  phiSamples[phiSampleIndex] = analogRead(POT_PHI);
  phiSampleIndex = (phiSampleIndex + 1) % NUM_SAMPLES;

  float thetaNew = smoothedAngle(thetaSamples, NUM_SAMPLES, THETA_RANGE_DEG);
  float phiNew   = smoothedAngle(phiSamples,   NUM_SAMPLES, PHI_RANGE_DEG);

  phiNew = constrain(phiNew, PHI_MIN_DEG, PHI_MAX_DEG);

  if (abs(thetaNew - thetaCurrent) > THETA_DEADBAND) thetaCurrent = thetaNew;
  if (abs(phiNew   - phiCurrent)   > PHI_DEADBAND)   phiCurrent   = phiNew;

  long thetaSteps = constrain((long)(thetaCurrent * STEPS_PER_DEG_THETA),
                               0L, (long)STEPS_PER_REV);
  long phiSteps   = constrain((long)(phiCurrent   * STEPS_PER_DEG_PHI),
                               0L, (long)(STEPS_PER_REV / 2.0));

  stepperTheta.moveTo(thetaSteps);
  stepperPhi.moveTo  (phiSteps);

  stepperTheta.run();
  stepperPhi.run();

  float errorTheta = angularDiff(thetaCurrent, thetaTarget);
  float errorPhi   = abs(phiCurrent - phiTarget);
  float totalError = sqrt(errorTheta * errorTheta + errorPhi * errorPhi);

  bool onTarget = (totalError <= 8.0);

  if (onTarget) {
    if (!wasOnTarget) {
      onTargetSince = millis();
      wasOnTarget   = true;
    } else if (millis() - onTargetSince >= HOLD_MS) {
      generateNewTarget();
      wasOnTarget = false;
    }
  } else {
    wasOnTarget = false;
  }

  updateLED(totalError);

  static unsigned long lastDisplay = 0;
  bool changed = (abs(thetaCurrent - thetaLastDisplayed) > 0.3 ||
                  abs(phiCurrent   - phiLastDisplayed)   > 0.3);

  if (changed && millis() - lastDisplay > 150) {
    updateDisplay(totalError, onTarget);
    thetaLastDisplayed = thetaCurrent;
    phiLastDisplayed   = phiCurrent;
    lastDisplay = millis();
  }

  static unsigned long lastSerial = 0;
  if (millis() - lastSerial > 500) {
    Serial.print(F("Cur th="));    Serial.print(thetaCurrent, 1);
    Serial.print(F(" ph="));       Serial.print(phiCurrent, 1);
    Serial.print(F(" | Tgt th=")); Serial.print(thetaTarget, 1);
    Serial.print(F(" ph="));       Serial.print(phiTarget, 1);
    Serial.print(F(" | Err="));    Serial.println(totalError, 1);
    lastSerial = millis();
  }
}

// ============================================================
//  SOFT CALIBRATION
// ============================================================
void softCalibrate() {
  float thetaInit = (analogRead(POT_THETA) / 1023.0) * THETA_RANGE_DEG;
  float phiInit   = constrain((analogRead(POT_PHI) / 1023.0) * PHI_RANGE_DEG,
                               PHI_MIN_DEG, PHI_MAX_DEG);

  stepperTheta.setCurrentPosition((long)(thetaInit * STEPS_PER_DEG_THETA));
  stepperPhi.setCurrentPosition  ((long)(phiInit   * STEPS_PER_DEG_PHI));

  thetaCurrent = thetaInit;
  phiCurrent   = phiInit;

  u8g2.firstPage();
  do {
    u8g2.setCursor(10, 20); u8g2.print(F("CALIBRATING..."));
    u8g2.setCursor(10, 36); u8g2.print(F("Arm: VERTICAL"));
    u8g2.setCursor(10, 52); u8g2.print(F("phi=0  theta=0"));
  } while (u8g2.nextPage());

  delay(1500);
  Serial.println(F("Soft calibration done."));
}

// ============================================================
//  GENERATE NEW TARGET
// ============================================================
void generateNewTarget() {
  thetaTarget = random(0, 3600) / 10.0;
  phiTarget   = random((int)(PHI_MIN_DEG * 10),
                        (int)(PHI_MAX_DEG * 10)) / 10.0;

  Serial.print(F("New target  theta="));
  Serial.print(thetaTarget, 1);
  Serial.print(F("  phi="));
  Serial.println(phiTarget, 1);

  setLED(0, 0, 255);
  delay(200);
}

// ============================================================
//  SMOOTHED POT READING
// ============================================================
float smoothedAngle(int samples[], int numSamples, float rangeDeg) {
  long sum = 0;
  for (int i = 0; i < numSamples; i++) sum += samples[i];
  return ((float)sum / numSamples / 1023.0) * rangeDeg;
}

// ============================================================
//  ANGULAR DIFFERENCE (wraps correctly for theta)
// ============================================================
float angularDiff(float a, float b) {
  float diff = fmod(abs(a - b), 360.0);
  if (diff > 180.0) diff = 360.0 - diff;
  return diff;
}

// ============================================================
//  LED
// ============================================================
void setLED(int r, int g, int b) {
  analogWrite(LED_RED,   r);
  analogWrite(LED_GREEN, g);
  analogWrite(LED_BLUE,  b);
}

void updateLED(float error) {
  if      (error > 20.0) setLED(255, 0,   0);
  else if (error > 8.0)  setLED(255, 100, 0);
  else                   setLED(0,   255, 0);
}

// ============================================================
//  OLED DISPLAY
// ============================================================
void updateDisplay(float error, bool onTarget) {
  u8g2.firstPage();
  do {
    u8g2.setCursor(0, 12);
    u8g2.print(F("SPHERICAL COORDS"));
    u8g2.drawLine(0, 14, 127, 14);

    u8g2.setCursor(0, 27);
    u8g2.print(F("TGT th:"));
    u8g2.print(thetaTarget, 0);
    u8g2.print(F(" ph:"));
    u8g2.print(phiTarget, 0);

    u8g2.setCursor(0, 39);
    u8g2.print(F("CUR th:"));
    u8g2.print(thetaCurrent, 0);
    u8g2.print(F(" ph:"));
    u8g2.print(phiCurrent, 0);

    u8g2.setCursor(0, 51);
    u8g2.print(F("ERR:"));
    u8g2.print(error, 1);

    u8g2.setCursor(70, 51);
    if (onTarget)       u8g2.print(F("ON TGT"));
    else if (error<=20) u8g2.print(F("CLOSE"));
    else                u8g2.print(F("MOVE"));

    int barWidth = (int)constrain(map((long)error, 0, 50, 127, 0), 0, 127);
    u8g2.drawBox(0, 56, barWidth, 7);

  } while (u8g2.nextPage());
}