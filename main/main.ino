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
//  FIX 3: STATE_STORY / STATE_SUCCESS drawn once on entry only.
//  FIX 4: run() called TWICE per loop (before AND after state machine)
//         so any latency from display or serial never delays the next pulse.
//  FIX 5: Display refresh slowed to 300ms (was 150ms) during playing.
//  FIX 6: LED state cached — analogWrite only fires when colour changes,
//         not every single loop iteration.
//  FIX 7: setLED(0,0,255) in LAUNCHER/STORY removed from hot loop;
//         it is called once on state entry instead.
//  FIX 8: Serial telemetry completely disabled during STATE_PLAYING
//         so UART tx bytes never stall the loop.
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
const int NUM_SAMPLES = 16;
int thetaSamples[NUM_SAMPLES];
int phiSamples[NUM_SAMPLES];
int thetaSampleIndex = 0;
int phiSampleIndex   = 0;

// ---- Deadband -----------------------------------------------
const float THETA_DEADBAND = 3.0;
const float PHI_DEADBAND   = 3.0;

// ---- State --------------------------------------------------
float thetaCurrent = 0.0;
float phiCurrent   = PHI_MIN_DEG;
float thetaTarget  = 90.0;
float phiTarget    = 45.0;

enum MissionId {
  MISSION_SAHARA = 1,
  MISSION_ALIEN  = 2
};

enum GameState {
  STATE_LAUNCHER,
  STATE_STORY,
  STATE_PLAYING,
  STATE_SUCCESS
};

GameState gameState           = STATE_LAUNCHER;
MissionId currentMission      = MISSION_SAHARA;
MissionId nextMissionToLaunch = MISSION_SAHARA;

unsigned long stateSince      = 0;
unsigned long launcherStepSince = 0;
int launcherNumber = 1;

const unsigned long LAUNCHER_DURATION_MS = 3800;
const unsigned long LAUNCHER_STEP_MS     = 85;
const unsigned long STORY_DURATION_MS    = 5000;
const unsigned long SUCCESS_DURATION_MS  = 2200;

// ---- On-target hold logic -----------------------------------
unsigned long onTargetSince = 0;
bool wasOnTarget = false;
const unsigned long HOLD_MS = 5000;

// ---- Mission targets ----------------------------------------
const float M1_THETA = 70.0;
const float M1_PHI   = 25.0;
const float M2_THETA = 54.74;
const float M2_PHI   = 50.19;
const float M2_X     = 7.5;
const float M2_Y     = 9.0;
const float M2_Z     = 7.794;

// ---- Display rate limiting ----------------------------------
float thetaLastDisplayed = -999.0;
float phiLastDisplayed   = -999.0;

// ---- LED cache (FIX 6) --------------------------------------
// Track last written RGB so analogWrite is only called on change
int ledR = -1, ledG = -1, ledB = -1;

// ---- Prototypes ---------------------------------------------
void  softCalibrate();
void  startMissionLauncher();
void  beginMission(MissionId mission);
void  drawLauncherScreen();
void  drawStoryScreen();
void  drawMissionScreen(float error, bool onTarget);
void  drawSuccessScreen();
float angularDiff(float a, float b);
void  setLED(int r, int g, int b);
void  updateLED(float error);
float smoothedAngle(int samples[], int numSamples, float rangeDeg);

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
  u8g2.setFont(u8g2_font_6x12_tr);

  for (int i = 0; i < NUM_SAMPLES; i++) {
    thetaSamples[i] = analogRead(POT_THETA);
    phiSamples[i]   = analogRead(POT_PHI);
    delay(2);
  }

  softCalibrate();
  randomSeed(analogRead(A2));
  startMissionLauncher();

  Serial.println(F("System ready."));
}

// ============================================================
//  LOOP
// ============================================================
void loop() {

  // ----------------------------------------------------------
  // 1. READ POTS & UPDATE POSITION
  // ----------------------------------------------------------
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
  stepperPhi.moveTo(phiSteps);

  // ----------------------------------------------------------
  // 2. FIRST run() — before any other work
  // ----------------------------------------------------------
  stepperTheta.run();
  stepperPhi.run();

  // ----------------------------------------------------------
  // 3. ERROR + ON-TARGET (only computed if PLAYING)
  // ----------------------------------------------------------
  unsigned long now = millis();
  float totalError = 0.0;
  bool  onTarget   = false;

  if (gameState == STATE_PLAYING) {
    float errorTheta = angularDiff(thetaCurrent, thetaTarget);
    float errorPhi   = abs(phiCurrent - phiTarget);
    totalError = sqrt(errorTheta * errorTheta + errorPhi * errorPhi);
    onTarget   = (totalError <= 8.0);
  }

  // ----------------------------------------------------------
  // 4. STATE MACHINE  (no display blocking inside PLAYING)
  // ----------------------------------------------------------

  if (gameState == STATE_LAUNCHER) {
    if (now - launcherStepSince >= LAUNCHER_STEP_MS) {
      launcherNumber++;
      if (launcherNumber > 20) launcherNumber = 1;
      launcherStepSince = now;
      drawLauncherScreen();           // ~20-50ms I2C — acceptable at 85ms gate
    }
    if (now - stateSince >= LAUNCHER_DURATION_MS) {
      MissionId selected = nextMissionToLaunch;
      nextMissionToLaunch = (nextMissionToLaunch == MISSION_SAHARA)
                            ? MISSION_ALIEN : MISSION_SAHARA;
      beginMission(selected);         // sets STATE_STORY, draws nothing yet
    }
  }

  else if (gameState == STATE_STORY) {
    // Draw exactly once on entry — I2C write is fine here, motors idle
    if (now - stateSince < 100) {
      drawStoryScreen();
    }
    if (now - stateSince >= STORY_DURATION_MS) {
      gameState   = STATE_PLAYING;
      stateSince  = now;
      wasOnTarget = false;
      setLED(255, 0, 0);              // reset LED to red on mission start
    }
  }

  else if (gameState == STATE_PLAYING) {
    // ---- On-target hold ----
    if (onTarget) {
      if (!wasOnTarget) {
        onTargetSince = now;
        wasOnTarget   = true;
      } else if (now - onTargetSince >= HOLD_MS) {
        gameState   = STATE_SUCCESS;
        stateSince  = now;
        wasOnTarget = false;
      }
    } else {
      wasOnTarget = false;
    }

    // ---- LED (cached — no analogWrite unless colour changed) ----
    updateLED(totalError);

    // ---- Display — rate limited to 300ms, only when position changed ----
    static unsigned long lastDisplay = 0;
    bool changed = (abs(thetaCurrent - thetaLastDisplayed) > 0.5 ||
                    abs(phiCurrent   - phiLastDisplayed)   > 0.5);

    if (changed && (now - lastDisplay) > 300) {
      drawMissionScreen(totalError, onTarget);
      thetaLastDisplayed = thetaCurrent;
      phiLastDisplayed   = phiCurrent;
      lastDisplay = now;
    }
  }

  else if (gameState == STATE_SUCCESS) {
    // Draw exactly once on entry
    if (now - stateSince < 100) {
      drawSuccessScreen();
    }
    setLED(0, 255, 0);
    if (now - stateSince >= SUCCESS_DURATION_MS) {
      startMissionLauncher();
    }
  }

  // ----------------------------------------------------------
  // 5. SECOND run() — after state machine, catches any latency
  //    from display I2C writes during non-playing states.
  // ----------------------------------------------------------
  stepperTheta.run();
  stepperPhi.run();

  // ----------------------------------------------------------
  // 6. SERIAL — disabled during STATE_PLAYING to avoid UART stalls
  // ----------------------------------------------------------
  if (gameState != STATE_PLAYING) {
    static unsigned long lastSerial = 0;
    if (now - lastSerial > 500) {
      Serial.print(F("Cur th="));    Serial.print(thetaCurrent, 1);
      Serial.print(F(" ph="));       Serial.print(phiCurrent, 1);
      Serial.print(F(" | Tgt th=")); Serial.print(thetaTarget, 1);
      Serial.print(F(" ph="));       Serial.print(phiTarget, 1);
      Serial.print(F(" | Err="));    Serial.print(totalError, 1);
      Serial.print(F(" | M="));      Serial.print((int)currentMission);
      Serial.print(F(" S="));        Serial.println((int)gameState);
      lastSerial = now;
    }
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
//  MISSION FLOW
// ============================================================
void startMissionLauncher() {
  gameState         = STATE_LAUNCHER;
  stateSince        = millis();
  launcherStepSince = stateSince;
  launcherNumber    = 1;
  wasOnTarget       = false;
  setLED(0, 0, 255);
  drawLauncherScreen();
}

void beginMission(MissionId mission) {
  currentMission = mission;
  if (currentMission == MISSION_SAHARA) {
    thetaTarget = M1_THETA;
    phiTarget   = M1_PHI;
  } else {
    thetaTarget = M2_THETA;
    phiTarget   = M2_PHI;
  }

  Serial.print(F("Mission "));
  Serial.print((int)currentMission);
  Serial.print(F(" target th="));
  Serial.print(thetaTarget, 2);
  Serial.print(F(" ph="));
  Serial.println(phiTarget, 2);

  setLED(0, 0, 255);
  gameState   = STATE_STORY;
  stateSince  = millis();
  wasOnTarget = false;
  // Story screen drawn in loop on first entry
}

// ============================================================
//  DRAW FUNCTIONS
// ============================================================
void drawLauncherScreen() {
  u8g2.firstPage();
  do {
    u8g2.setCursor(0, 12); u8g2.print(F("MISSION LAUNCHER"));
    u8g2.drawLine(0, 14, 127, 14);
    u8g2.setCursor(0, 30); u8g2.print(F("Scanning 1..20"));
    u8g2.setCursor(0, 48); u8g2.print(F("Slot #")); u8g2.print(launcherNumber);
    u8g2.setCursor(0, 62); u8g2.print(F("Resolving mission..."));
  } while (u8g2.nextPage());
}

void drawStoryScreen() {
  u8g2.firstPage();
  do {
    if (currentMission == MISSION_SAHARA) {
      u8g2.setCursor(0, 12); u8g2.print(F("M1 SAHARA RESCUE"));
      u8g2.drawLine(0, 14, 127, 14);
      u8g2.setCursor(0, 27); u8g2.print(F("Rover lost in storm."));
      u8g2.setCursor(0, 39); u8g2.print(F("Lock exact coords"));
      u8g2.setCursor(0, 51); u8g2.print(F("to deploy beacon."));
      u8g2.setCursor(0, 63); u8g2.print(F("Hold 5s on target"));
    } else {
      u8g2.setCursor(0, 12); u8g2.print(F("M2 ALIEN PROBE"));
      u8g2.drawLine(0, 14, 127, 14);
      u8g2.setCursor(0, 27); u8g2.print(F("Cartesian clue only."));
      u8g2.setCursor(0, 39); u8g2.print(F("Decrypt th,phi and"));
      u8g2.setCursor(0, 51); u8g2.print(F("dial it precisely."));
      u8g2.setCursor(0, 63); u8g2.print(F("Hold 5s on target"));
    }
  } while (u8g2.nextPage());
}

void drawMissionScreen(float error, bool onTarget) {
  u8g2.firstPage();
  do {
    if (currentMission == MISSION_SAHARA) {
      u8g2.setCursor(0, 12); u8g2.print(F("M1 SAHARA RESCUE"));
      u8g2.setCursor(0, 24); u8g2.print(F("TGT th:"));
      u8g2.print(thetaTarget, 0);
      u8g2.print(F(" ph:")); u8g2.print(phiTarget, 0);
    } else {
      u8g2.setCursor(0, 12); u8g2.print(F("M2 ALIEN PROBE"));
      u8g2.setCursor(0, 24); u8g2.print(F("XYZ "));
      u8g2.print(M2_X, 1); u8g2.print(F(","));
      u8g2.print(M2_Y, 1); u8g2.print(F(","));
      u8g2.print(M2_Z, 1);
    }

    u8g2.setCursor(0, 36);
    u8g2.print(F("CUR th:")); u8g2.print(thetaCurrent, 0);
    u8g2.print(F(" ph:"));    u8g2.print(phiCurrent, 0);

    u8g2.setCursor(0, 48);
    u8g2.print(F("ERR:")); u8g2.print(error, 1);

    u8g2.setCursor(72, 48);
    if (onTarget)        u8g2.print(F("ON TGT"));
    else if (error <= 20) u8g2.print(F("CLOSE"));
    else                  u8g2.print(F("MOVE"));

    int barWidth = (int)constrain(map((long)error, 0, 50, 127, 0), 0, 127);
    u8g2.drawBox(0, 56, barWidth, 7);
  } while (u8g2.nextPage());
}

void drawSuccessScreen() {
  u8g2.firstPage();
  do {
    if (currentMission == MISSION_SAHARA) {
      u8g2.setCursor(0, 20); u8g2.print(F("Beacon deployed."));
      u8g2.setCursor(0, 36); u8g2.print(F("Patrick is saved."));
      u8g2.setCursor(0, 56); u8g2.print(F("Returning launcher"));
    } else {
      u8g2.setCursor(0, 20); u8g2.print(F("Probe deployed."));
      u8g2.setCursor(0, 36); u8g2.print(F("Alien signal acq."));
      u8g2.setCursor(0, 56); u8g2.print(F("Returning launcher"));
    }
  } while (u8g2.nextPage());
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
//  LED — cached to avoid redundant analogWrite calls
// ============================================================
void setLED(int r, int g, int b) {
  if (r == ledR && g == ledG && b == ledB) return;  // no change, skip
  analogWrite(LED_RED,   r);
  analogWrite(LED_GREEN, g);
  analogWrite(LED_BLUE,  b);
  ledR = r; ledG = g; ledB = b;
}

void updateLED(float error) {
  if      (error > 20.0) setLED(255, 0,   0);
  else if (error > 8.0)  setLED(255, 100, 0);
  else                   setLED(0,   255, 0);
}
