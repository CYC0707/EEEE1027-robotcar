#include <LiquidCrystal.h>
#include <Wire.h>
#include <math.h>

// =====================================================================
// MERGED TASK I + TASK II  -  GROUP E14   (single sketch)
//
//   1. Line follow -> ramp detected -> ramp angle measured + displayed
//   2. Top of ramp -> stop 4 s -> rotate 360 deg (gyro)
//   3. Come down the ramp -> level again -> distance + timer start
//   4. Follow line for 140 cm -> stop 3 s (even group)
//   5. Keep following -> both IR black = finish -> time + distance shown
//
// The MPU6050 is read directly over I2C (no Adafruit library), so it also
// works with clone chips that the Adafruit library refuses to detect.
// =====================================================================

// =================================
// LCD KEYPAD SHIELD
// =================================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =================================
// MPU6050 (I2C: A4 = SDA, A5 = SCL)
// =================================
uint8_t mpuAddr = 0x68;     // tries 0x68 then 0x69 automatically
bool mpuOK = false;
const bool PITCH_USES_Y = false; // Set true if Y points front-to-back instead of X

// =================================
// MOTOR PINS
// =================================
int ENA = 3;    // Right motor
int IN1 = 12;
int IN2 = 13;

int ENB = 11;   // Left motor
int IN3 = A3;
int IN4 = 1;    // D1

// =================================
// IR SENSOR PINS + POLARITY
// =================================
int leftIR  = A1;   // Homemade (fabricated veroboard) IR
int rightIR = A2;   // Commercial IR

// The two sensors work OPPOSITE ways (fabricated: black = LOW,
// commercial: black = HIGH). With AUTO_POLARITY = true the code reads both
// sensors on WHITE during start-up and sets "black" to the opposite level,
// so each sensor is handled correctly whichever way round it is.
// If AUTO_POLARITY = false, the two values below are used as they are.
const bool AUTO_POLARITY = true; // Both sensors MUST be over white during boot.
int LEFT_BLACK_LEVEL  = LOW;     // fabricated veroboard
int RIGHT_BLACK_LEVEL = HIGH;    // commercial

// =================================
// LEFT WHEEL SPEED SENSOR
// =================================
int leftSpeed = 2;

// =================================
// SPEED SETTINGS
// =================================
int straightSpeed  = 90;
int sharpTurnSpeed = 170;
int rotateSpeed    = 200;
int rotateSlowSpeed = 160; // slower last 40 degrees; tune if motors stall
int climbSpeed = 255;
int crestSpeed = 170;
int crestTurnSpeed = 145;
int platformSpeed = 160;       // tune to lowest reliable forward PWM
int platformTurnSpeed = 140;    // gentle steering, never reverse
const float platformAdvanceCm = 7.0f; // EXAMPLE: measure safe distance first
const bool AUTO_PLATFORM_ROTATION = true; // Automatically start the 4-second stop after level verification
// Measure these limits against the real platform before testing.
const float platformMaxTravelCm = 17.0f; // total travel from initial crest detection
const float platformSeekLevelLimit = 2.0f;
const unsigned long platformSeekConfirm = 120;
const unsigned long platformMoveTimeout = 4000;
const unsigned long platformSettleTime = 300;
const unsigned long platformSettleTimeout = 4000;
const float platformLevelLimit = 3.0f; // stationary tolerance, not proof of clearance
const unsigned long topTiltConfirmTime = 240;
unsigned long topTiltStart = 0;
const float rotationTiltLimit = 4.0f;
int climbTurnSpeed = 190;
int descendSpeed = 75;
int descendTurnSpeed = 65;
const int seekSlopeSpeed = 90;
const int seekSlopeTurnSpeed = 80;
// Periodic dynamic braking helps limit gravity-driven downhill motion.
// Set downhillBrakeMs to 0 if the car stalls or braking is too jerky.
const unsigned long downhillBrakeMs = 0; // disabled to avoid stalling; tune only after testing
const unsigned long downhillCycleMs = 100;
const int restartSpeed = 140;
const unsigned long restartDuration = 200;
const unsigned long restartMaxMs = 2500;
const unsigned long restartMinPulses = 2;
const int afterStopSpeed = 90;
bool restartFault = false;
unsigned long restartStart = 0;
bool restarting = false;
float boostThreshold = 3.0;
const float earlyBoostFused = 2.0f;
const float earlyBoostRaw = 3.0f;
// Ramp-entry steering guard: prevent reverse-wheel pivots during initial tilt.
const float entryRawThreshold = 3.0f;
const float entryReleaseAngle = 1.0f;
const unsigned long entryReleaseMs = 200;
bool rampEntryAssist = false;
unsigned long entryLevelSince = 0;

// =================================
// DISTANCE VARIABLES
// =================================
volatile unsigned long encoderTotal = 0;
unsigned long encoderPrevious = 0;
unsigned long leftCount = 0;
void countEncoderPulse() { encoderTotal++; }
unsigned long countAtLevelStart = 0;
unsigned long taskDistanceOrigin = 0;
int oldLeft = HIGH;

float wheelDiameter = 6.5;
int pulsesPerRevolution = 20;
float distance = 0;

// =================================
// TASK I SETTINGS - GROUP E14
// =================================
float targetDistance = 140.0;           // 14 -> 140 cm
unsigned long stopDuration = 3000;      // EVEN group -> 3 s

bool targetStopDone = false;
bool timedStopping  = false;
bool finishArmed = false;
unsigned long resumeCount = 0;
unsigned long finishBlackStart = 0;
const unsigned long finishConfirmTime = 80;
const unsigned long finishClearMs = 80;
unsigned long finishClearStart = 0;
const unsigned long resumeMinPulses = 3; // about 3 cm with the original encoder
unsigned long stopStartTime = 0;

// =================================
// TASK II SETTINGS
// =================================
unsigned long topStopDuration = 4000;   // stop 4 s at top of ramp
float targetRotation = 360.0;           // degrees
float rotateMargin   = 0.0;            // tune only after testing coasting
bool  rampHasDescent = true;            // false if ramp does NOT come back down

const int PH_FLAT    = 0;   // before the ramp
const int PH_CLIMB   = 1;   // going up
const int PH_TOPSTOP = 2;   // stopped at top (4 s)
const int PH_ROTATE  = 3;   // spinning 360 deg
const int PH_DESCEND = 4;   // coming down
const int PH_DONE    = 5;   // ramp finished -> Task I part

const int PH_PLATFORM = 6; // extra forward movement after first crest detection
int phase = PH_FLAT;
unsigned long platformStartCount = 0;
unsigned long platformStartTime = 0;
unsigned long platformBrakeTime = 0;
unsigned long platformLevelStart = 0;
unsigned long platformStationaryCount = 0;
float platformPitchSum = 0;
unsigned int platformPitchSamples = 0;
float latestPitchRate = 0;
float latestYawRate = 0;
bool platformBraking = false;
bool platformLimitReached = false; // stopped at travel cap; verify level before proceeding
bool platformLevelFound = false;
unsigned long platformLevelCount = 0;
unsigned long platformSeekStart = 0;
unsigned long platformDownStart = 0;
const char *platformFaultReason = "Platform fault";
bool platformFault = false;
bool clearanceTestDone = false;
float platformDistance = 0;
float platformExtraDistance = 0;

// =================================
// ROBOT STATUS
// =================================
bool running  = false;
bool hasStarted = false;

bool finished = false;
bool rampFinished = false;

// =================================
// MPU VARIABLES
// =================================
float pitch = 0;
float levelPitch = 0;
float relativePitch = 0;
float rawRelativePitch = 0;
float pitchGyroBias = 0;
// X-forward uses gyro Y; Y-forward uses negative gyro X.
// Change to -1 only if the fused angle initially moves the wrong way.
const int PITCH_GYRO_SIGN = 1;
unsigned long lastGoodMPU = 0;
bool sensorFault = false;
unsigned long downhillStart = 0;
const unsigned long downhillConfirmTime = 240;
float faultPitch = 0;
float crestDrop = 2.0;

float gyroBias = 0;           // deg/s, measured at start-up
float signedRotation = 0;
float rotated = 0;            // degrees turned so far
unsigned long lastGyroTime = 0;

float rampThreshold  = 4.0;   // deg: ramp detected above this
float topThreshold = 3.0;     // crest detection
float levelThreshold = 2.5;   // deg: "level" below this

unsigned long rampStartTime  = 0;
unsigned long levelStartTime = 0;
unsigned long topStopStart   = 0;
unsigned long rotationStart = 0;
const unsigned long rotationTimeout = 20000;
bool rotationFault = false;
bool crestFault = false;

const unsigned long rampConfirmTime  = 280;
const unsigned long topConfirmTime   = 80;
unsigned long climbStartTime = 0;
const unsigned long minClimbTime = 200;
// Independent downhill thresholds for a shallow ramp.
const float descentThreshold = 2.5f;
const float bottomLevelThreshold = 1.8f;
const unsigned long descentConfirmTime = 250;
const unsigned long levelConfirmTime = 500;
// Experimental guards: measure the actual downhill travel on your track.
const float minTravelAfterTurnCm = 20.0f;
const float minTravelFromSlopeCm = 10.0f;
const unsigned long postTurnSettleMs = 350;
unsigned long descentEntryTime = 0;
unsigned long descentEntryCount = 0;
unsigned long confirmedSlopeCount = 0;
const float bottomRawLimit = 3.0f;
unsigned long descentStartTime = 0;
unsigned long descentSlopeCount = 0;

const int climbSign = -1; // Verified orientation: uphill negative, downhill positive
bool descentSeen = false;

float peakClimbAngle = 0;
float angleSum = 0;
long  angleCount = 0;
float rampAngle = 0;

// =================================
// TIMER VARIABLES
// =================================
unsigned long taskTimerStart = 0;
unsigned long totalTime = 0;
bool taskTimerStarted = false;
bool taskTimerRunning = false;

// =================================
// BUTTON VARIABLES
// =================================
bool oldSelect = false;
unsigned long lastButtonTime = 0;

// =================================
// LCD VARIABLES
// =================================
unsigned long lastLCD = 0;
bool debugIR = true;   // true -> row 2 shows IR states + phase

// =================================
// TURN RECOVERY
// =================================
int lastTurn = 0;
unsigned long lastTurnTime = 0;
unsigned long recoveryTime = 150;

// =================================
// MPU6050 DIRECT I2C FUNCTIONS
// =================================
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission() == 0);
}

int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

bool mpuBegin() {

  uint8_t addrs[2] = {0x68, 0x69};

  for (int i = 0; i < 2; i++) {

    mpuAddr = addrs[i];

    Wire.beginTransmission(mpuAddr);

    if (Wire.endTransmission() == 0) {

      mpuWrite(0x6B, 0x00);    // wake up
      delay(100);
      mpuWrite(0x1A, 0x04);    // low-pass filter ~21 Hz
      mpuWrite(0x1B, 0x08);    // gyro  +/-500 deg/s  (65.5 LSB per deg/s)
      mpuWrite(0x1C, 0x08);    // accel +/-4 g

      return true;
    }
  }

  return false;
}

// Reads pitch (deg) and gyro Z (deg/s). Returns false if the read failed.
bool mpuRead(float &pitchDeg, float &gyroZ, float &pitchRate) {

  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, 14) != 14) return false;

  float ax = read16();
  float ay = read16();
  float az = read16();
  read16();                    // temperature (not needed)
  float gx = read16();
  float gy = read16();
  float gz = read16();

  pitchDeg = PITCH_USES_Y
      ? atan2(-ay, sqrt(ax * ax + az * az)) * 180.0 / PI
      : atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  gyroZ = gz / 65.5;
  pitchRate = PITCH_GYRO_SIGN * (PITCH_USES_Y ? -gx : gy) / 65.5f;

  return true;
}

// =================================
// MOTOR FUNCTIONS
// =================================
// ENA = right side, ENB = left side (as in original sketch).
bool isClimbing() {
  return phase == PH_CLIMB ||
         (phase == PH_FLAT && (rampEntryAssist || relativePitch <= -boostThreshold ||
          (relativePitch <= -earlyBoostFused && rawRelativePitch <= -earlyBoostRaw)));
}

bool approachingCrest() {
  if (phase != PH_CLIMB) return false;
  if (millis() - climbStartTime < minClimbTime) return false;
  // Use the faster of the two indications of flattening to slow early.
  float currentClimbAngle = -relativePitch;
  return peakClimbAngle - currentClimbAngle >= crestDrop;
}

bool nearCrest() {
  return approachingCrest() &&
         fabs(relativePitch) <= topThreshold;
}

void driveForward(int rightPWM, int leftPWM) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, rightPWM);
  analogWrite(ENB, leftPWM);
}

void forward() {
  if (restarting && phase == PH_DONE) {
    driveForward(restartSpeed, restartSpeed);
  } else if (phase == PH_DESCEND) {
    int pwm = descentSeen ? descendSpeed : seekSlopeSpeed;
    driveForward(pwm, pwm);
  } else if (phase == PH_PLATFORM) {
    driveForward(platformSpeed, platformSpeed);
  } else if (approachingCrest()) {
    driveForward(crestSpeed, crestSpeed);
  } else if (isClimbing()) {
    driveForward(climbSpeed, climbSpeed);
  } else {
    int pwm = (phase == PH_DONE && targetStopDone) ? afterStopSpeed : straightSpeed;
    driveForward(pwm, pwm);
  }
}

void sharpLeft() {
  if (phase == PH_DESCEND) {
    driveForward(descentSeen ? descendSpeed : seekSlopeSpeed,
                 descentSeen ? descendTurnSpeed : seekSlopeTurnSpeed);
    return;
  }
  if (phase == PH_PLATFORM) {
    driveForward(platformSpeed, platformTurnSpeed);
    return;
  }
  if (approachingCrest()) {
    driveForward(crestSpeed, crestTurnSpeed);
    return;
  }
  if (isClimbing()) {
    driveForward(climbSpeed, climbTurnSpeed);
    return;
  }
  // Retain original pivot turn on flat ground.
  int pwm = sharpTurnSpeed;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void sharpRight() {
  if (phase == PH_DESCEND) {
    driveForward(descentSeen ? descendTurnSpeed : seekSlopeTurnSpeed,
                 descentSeen ? descendSpeed : seekSlopeSpeed);
    return;
  }
  if (phase == PH_PLATFORM) {
    driveForward(platformTurnSpeed, platformSpeed);
    return;
  }
  if (approachingCrest()) {
    driveForward(crestTurnSpeed, crestSpeed);
    return;
  }
  if (isClimbing()) {
    driveForward(climbTurnSpeed, climbSpeed);
    return;
  }
  // Retain original pivot turn on flat ground.
  int pwm = sharpTurnSpeed;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void spinLeft() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  int pwm = rotated >= 320.0 ? rotateSlowSpeed : rotateSpeed;
  analogWrite(ENA, pwm);
  analogWrite(ENB, pwm);
}

void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

// Ramp completely finished: Task I part begins
void completeRamp(unsigned long startCount, unsigned long startTime) {
  rampFinished = true;
  phase = PH_DONE;
  taskDistanceOrigin = startCount;
  targetStopDone = false;
  timedStopping = false;
  finishArmed = false;
  finishBlackStart = 0;
  resumeCount = startCount;
  restarting = false;
  restartFault = false;
  finishClearStart = 0;
  lastTurn = 0;

  totalTime = 0;
  taskTimerStart = startTime;
  taskTimerStarted = true;
  taskTimerRunning = true;
}

// =================================
// SETUP
// =================================
void setup() {

  lcd.begin(16, 2);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(leftIR, INPUT);
  pinMode(rightIR, INPUT);
  pinMode(leftSpeed, INPUT_PULLUP);

  oldLeft = digitalRead(leftSpeed);
  attachInterrupt(digitalPinToInterrupt(leftSpeed), countEncoderPulse, FALLING);

  stopCar();

  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  lcd.print("MPU Initialising");

  mpuOK = mpuBegin();

  if (!mpuOK) {
    lcd.clear();
    lcd.print("MPU NOT FOUND!");
    lcd.setCursor(0, 1);
    lcd.print("Check SDA/SCL/5V");
    stopCar();
    while (1) {
      delay(10);
    }
  }

  Wire.setClock(400000);

  // Calibration: keep robot level and stationary
  lcd.clear();
  lcd.print("Keep Robot Level");
  delay(2000);

  float totalPitch = 0;
  float totalGyro  = 0;
  float totalPitchRate = 0;
  int good = 0;

  for (int i = 0; i < 100; i++) {

    float p, gz, gp;

    if (mpuRead(p, gz, gp)) {
      totalPitch += p;
      totalGyro  += gz;
      totalPitchRate += gp;
      good++;
    }

    delay(10);
  }

  if (good >= 80) {
    levelPitch = totalPitch / good;
    gyroBias   = totalGyro / good;
    pitchGyroBias = totalPitchRate / good;
  } else {
    lcd.clear();
    lcd.print("MPU cal failed");
    stopCar();
    while (1) delay(10);
  }

  // Detect each IR sensor's polarity: both must be over WHITE right now
  if (AUTO_POLARITY) {

    int leftHigh = 0;
    int rightHigh = 0;

    for (int i = 0; i < 20; i++) {
      if (digitalRead(leftIR)  == HIGH) leftHigh++;
      if (digitalRead(rightIR) == HIGH) rightHigh++;
      delay(5);
    }

    // reading on white is HIGH -> black is LOW, and vice versa
    LEFT_BLACK_LEVEL  = (leftHigh  > 10) ? LOW : HIGH;
    RIGHT_BLACK_LEVEL = (rightHigh > 10) ? LOW : HIGH;
  }

  lcd.clear();
  lcd.print("Group E14 Ready");
  lcd.setCursor(0, 1);
  lcd.print("Blk L:");
  lcd.print(LEFT_BLACK_LEVEL == HIGH ? "H" : "L");
  lcd.print(" R:");
  lcd.print(RIGHT_BLACK_LEVEL == HIGH ? "H" : "L");
  delay(2000);
  lcd.clear();
}

// =================================
// MAIN LOOP
// =================================
void loop() {

  // Show IR readings before start; do not impose a white-only interlock.
  bool startLeftBlack = digitalRead(leftIR) == LEFT_BLACK_LEVEL;
  bool startRightBlack = digitalRead(rightIR) == RIGHT_BLACK_LEVEL;

  // ---------- SELECT BUTTON: START / PAUSE ----------
  int button = analogRead(A0);
  // Require a stable button signal, not a single noisy ADC reading.
  bool rawSelect = (button > 600 && button < 850);
  static bool candidateSelect = false;
  static bool selectPressed = false;
  static unsigned long candidateSince = 0;
  if (rawSelect != candidateSelect) {
    candidateSelect = rawSelect;
    candidateSince = millis();
  }
  if (millis() - candidateSince >= 80) selectPressed = candidateSelect;

  if (selectPressed && !oldSelect &&
      millis() - lastButtonTime > 50) {

    // A successful positioning test no longer requires a reset or re-upload.
    if (clearanceTestDone && !platformFault && !sensorFault) {
      // Operator must verify the full turning envelope before pressing SELECT.
      if (millis() - lastGoodMPU <= 100 &&
          fabs(relativePitch) <= platformLevelLimit &&
          fabs(rawRelativePitch) <= platformLevelLimit) {
        clearanceTestDone = false;
        phase = PH_TOPSTOP;
        topStopStart = millis();
        topTiltStart = 0;
        running = true;
        stopCar();
      }
    }
    else if (!finished && !rotationFault && !crestFault && !sensorFault && !platformFault) {

      if (!running) {
        hasStarted = true;
        lastTurn = 0;
        running = true;
        rampStartTime = 0;
        downhillStart = 0;

        if (taskTimerStarted) {
          taskTimerRunning = true;
          taskTimerStart = millis();
        }

        if (timedStopping) {
          stopStartTime = millis();
        }
        if (restarting || restartFault) {
          restartFault = false;
          restarting = true;
          restartStart = millis();
          resumeCount = leftCount;
          finishArmed = false;
          finishClearStart = 0;
          finishBlackStart = 0;
        }

        if (phase == PH_TOPSTOP) {
          topStopStart = millis();
          topTiltStart = 0;
        }

        if (phase == PH_ROTATE) {
          rotationStart = millis();
          lastGyroTime = millis();
        }
      }
      else {
        running = false;
        rampStartTime = 0;
        downhillStart = 0;
        descentStartTime = 0;
        levelStartTime = 0;
        platformLevelStart = 0;
        platformSeekStart = 0;
        platformDownStart = 0;
        finishBlackStart = 0;
        finishClearStart = 0;
        stopCar();

        if (taskTimerRunning) {
          totalTime += millis() - taskTimerStart;
          taskTimerRunning = false;
        }
      }
    }

    lastButtonTime = millis();
  }

  oldSelect = selectPressed;

  // ---------- MPU READING ----------
  // Every 20 ms normally, every 5 ms while spinning (gyro integration)
  bool freshMPU = false;
  static unsigned long lastMPU = 0;
  unsigned long mpuInterval = (phase == PH_ROTATE) ? 5 : 20;

  if (millis() - lastMPU >= mpuInterval) {

    unsigned long now = millis();
    lastMPU = now;

    float p, gz, gp;

    if (mpuRead(p, gz, gp)) {

      pitch = p;
      rawRelativePitch = pitch - levelPitch;
      freshMPU = true;
      latestPitchRate = gp - pitchGyroBias;
      latestYawRate = gz - gyroBias;
      lastGoodMPU = now;
      float dt = (now - lastGyroTime) / 1000.0f;
      lastGyroTime = now;
      if (dt > 0.2f) {
        dt = 0;
        rampStartTime = 0;
        levelStartTime = 0;
        downhillStart = 0;
        descentStartTime = 0;
      }

      // Gyro predicts actual tilt; slow accelerometer correction limits
      // false tilt from short acceleration/deceleration transients.
      // Time-based weighting keeps the filter consistent at either rate.
      bool settling = (phase == PH_PLATFORM && platformBraking) || phase == PH_TOPSTOP ||
                      (phase == PH_DESCEND && now - descentEntryTime < postTurnSettleMs);
      float tau = (running && !settling) ? 1.5f : 0.25f;
      if (dt > 0) {
        float alpha = tau / (tau + dt);
        relativePitch = alpha * (relativePitch + (gp - pitchGyroBias) * dt)
                      + (1.0f - alpha) * rawRelativePitch;
      } else if (!running) {
        relativePitch = rawRelativePitch;
      }

      if (phase == PH_ROTATE && running) {
        signedRotation += (gz - gyroBias) * dt;
        rotated = fabs(signedRotation);
      }
    }
  }

  // Do not make ramp decisions using stale sensor values.
  if (running && !rampFinished && millis() - lastGoodMPU > 250) {
    sensorFault = true;
    running = false;
    stopCar();
  }

  // ---------- WHEEL SPEED COUNTING ----------
  noInterrupts();
  unsigned long encoderSnapshot = encoderTotal;
  interrupts();
  leftCount += encoderSnapshot - encoderPrevious;
  encoderPrevious = encoderSnapshot;

  // Detect ramp entry independently of the slower official phase confirmation.
  // Raw tilt can be transient; it only changes steering, not the ramp phase.
  if (!running || phase != PH_FLAT) {
    rampEntryAssist = false;
    entryLevelSince = 0;
  } else if (freshMPU) {
    if (rawRelativePitch <= -entryRawThreshold || relativePitch <= -boostThreshold ||
        (relativePitch <= -earlyBoostFused && rawRelativePitch <= -earlyBoostRaw)) {
      if (!rampEntryAssist) lastTurn = 0;
      rampEntryAssist = true;
      entryLevelSince = 0;
    } else if (rampEntryAssist) {
      if (rawRelativePitch >= -entryReleaseAngle && relativePitch >= -entryReleaseAngle) {
        if (entryLevelSince == 0) entryLevelSince = millis();
        if (millis() - entryLevelSince >= entryReleaseMs) {
          rampEntryAssist = false;
          entryLevelSince = 0;
          lastTurn = 0;
        }
      } else entryLevelSince = 0;
    }
  }

  // ---------- RAMP STATE MACHINE (Task II) ----------
  // Only advance confirmation on successful fresh sensor readings.
  if (running && freshMPU) {

    // 0. Before the ramp
    if (phase == PH_FLAT) {

      if (relativePitch <= -rampThreshold) {

        if (rampStartTime == 0) {
          rampStartTime = millis();
        }

        if (millis() - rampStartTime >= rampConfirmTime) {
          phase = PH_CLIMB;
          climbStartTime = millis();
          lastTurn = 0;
          angleSum = fabs(relativePitch);
          angleCount = 1;
          rampAngle = angleSum;
          peakClimbAngle = fabs(relativePitch);
          downhillStart = 0;
          levelStartTime = 0;
        }
      }
      else {
        rampStartTime = 0;
      }
    }

    // 1. Climbing: measure the angle, wait for the top
    else if (phase == PH_CLIMB) {

      if (fabs(relativePitch) >= rampThreshold &&
          relativePitch * climbSign > 0) {

        if (fabs(relativePitch) > peakClimbAngle) {
          peakClimbAngle = fabs(relativePitch);
        }
        angleSum += fabs(relativePitch);
        angleCount++;
        rampAngle = angleSum / angleCount;
      }

      // Do not latch a fault on a single positive angle sample.
      // Brake first and check that the downhill angle persists.
      if (relativePitch >= rampThreshold) {
        if (downhillStart == 0) downhillStart = millis();
        if (millis() - downhillStart >= downhillConfirmTime &&
            rawRelativePitch >= rampThreshold) {
          faultPitch = relativePitch;
          crestFault = true;
          running = false;
          stopCar();
        }
      } else {
        downhillStart = 0;
      }
      if (running && nearCrest()) {

        if (levelStartTime == 0) {
          levelStartTime = millis();
        }

        if (millis() - levelStartTime >= topConfirmTime) {
          // First near-level detection is NOT the rotation position.
          phase = PH_PLATFORM;
          platformStartCount = leftCount;
          platformStartTime = millis();
          platformBraking = false;
          platformLimitReached = false;
          platformLevelFound = false;
          platformSeekStart = 0;
          platformDownStart = 0;
          platformExtraDistance = 0;
          platformLevelStart = 0;
          platformDistance = 0;
          lastTurn = 0;
          levelStartTime = 0;
        }
      }
      else {
        levelStartTime = 0;
      }
    }

    // 6. Keep moving until level, THEN count the extra forward distance.
    else if (phase == PH_PLATFORM) {
      platformDistance = (leftCount - platformStartCount) *
                         (PI * wheelDiameter) / pulsesPerRevolution;
      // Brake on possible downhill; latch only if the fused reading persists
      // for a sustained interval. Do not drive through an unsafe slope.
      if (!platformBraking && relativePitch >= rampThreshold) {
        if (platformDownStart == 0) platformDownStart = millis();
        if (millis() - platformDownStart >= downhillConfirmTime) {
          platformFaultReason = "Downhill early";
          platformFault = true;
          running = false;
          stopCar();
        }
      } else {
        platformDownStart = 0;
      }

      if (running && !platformBraking) {
        if (platformDistance >= platformMaxTravelCm) {
          // The travel cap is a hard movement limit, not proof of a bad position.
          // Stop here and use the same stationary level check as a normal arrival.
          platformLimitReached = true;
          platformBraking = true;
          platformBrakeTime = millis();
          platformLevelStart = 0;
          lastTurn = 0;
          stopCar();
        } else if (millis() - platformStartTime >= platformMoveTimeout) {
          platformFaultReason = platformDistance < 1.0f ? "No wheel pulses" : "Move timeout";
          platformFault = true;
          running = false;
          stopCar();
        } else if (platformDownStart == 0) {
          if (!platformLevelFound) {
            // Require sustained near-level fused pitch while moving.
            if (fabs(relativePitch) <= platformSeekLevelLimit) {
              if (platformSeekStart == 0) platformSeekStart = millis();
              if (millis() - platformSeekStart >= platformSeekConfirm) {
                platformLevelFound = true;
                platformLevelCount = leftCount;
              }
            } else {
              platformSeekStart = 0;
            }
          } else {
            platformExtraDistance = (leftCount - platformLevelCount) *
                                    (PI * wheelDiameter) / pulsesPerRevolution;
            if (platformExtraDistance >= platformAdvanceCm) {
              platformBraking = true;
              platformBrakeTime = millis();
              platformLevelStart = 0;
              lastTurn = 0;
              stopCar();
            }
          }
        }
      } else if (running && platformBraking) {
        // Verify stationary gravity angle independently of accumulated gyro drift.
        // No rotation if wheels are moving or actual pitch is outside tolerance.
        bool quiet = fabs(latestPitchRate) <= 5.0f && fabs(latestYawRate) <= 5.0f;
        if (millis() - platformBrakeTime >= 500 && quiet &&
            fabs(rawRelativePitch) <= platformLevelLimit && platformDownStart == 0) {
          if (platformLevelStart == 0 || leftCount != platformStationaryCount) {
            platformLevelStart = millis();
            platformStationaryCount = leftCount;
            platformPitchSum = 0;
            platformPitchSamples = 0;
          }
          platformPitchSum += rawRelativePitch;
          platformPitchSamples++;
          if (millis() - platformLevelStart >= platformSettleTime && platformPitchSamples >= 10) {
            relativePitch = platformPitchSum / platformPitchSamples;
            if (AUTO_PLATFORM_ROTATION) {
              phase = PH_TOPSTOP;
              topStopStart = millis();
              topTiltStart = 0;
            } else {
              clearanceTestDone = true;
              running = false;
            }
            stopCar();
          }
        } else {
          platformLevelStart = 0;
        }
        if (phase == PH_PLATFORM && !clearanceTestDone &&
            millis() - platformBrakeTime >= platformSettleTimeout) {
          platformFaultReason = fabs(rawRelativePitch) > platformLevelLimit ? "Crest: tilted" : "Crest: unstable";
          platformFault = true;
          running = false;
          stopCar();
        }
      }
    }

    // 4. Require sustained real downhill tilt AND wheel travel,
    // then both pitch estimates must return to level.
    else if (phase == PH_DESCEND) {
      float cmPerPulse = PI * wheelDiameter / pulsesPerRevolution;
      float afterTurnCm = (leftCount - descentEntryCount) * cmPerPulse;
      if (millis() - descentEntryTime < postTurnSettleMs) {
        descentStartTime = 0;
        levelStartTime = 0;
      } else if (!descentSeen) {
        if (relativePitch >= descentThreshold &&
            rawRelativePitch >= descentThreshold) {
          if (descentStartTime == 0) {
            descentStartTime = millis();
            descentSlopeCount = leftCount;
          }
          if (millis() - descentStartTime >= descentConfirmTime) {
            descentSeen = true;
            confirmedSlopeCount = descentSlopeCount;
            levelStartTime = 0;
          }
        } else {
          descentStartTime = 0;
        }
      } else {
        float fromSlopeCm = (leftCount - confirmedSlopeCount) * cmPerPulse;
        if (afterTurnCm >= minTravelAfterTurnCm &&
            fromSlopeCm >= minTravelFromSlopeCm &&
            fabs(relativePitch) <= bottomLevelThreshold &&
            fabs(rawRelativePitch) <= bottomRawLimit) {
          if (levelStartTime == 0) levelStartTime = millis();
          if (millis() - levelStartTime >= levelConfirmTime) {
            // Start BOTH distance and time only after confirmed ground.
            completeRamp(leftCount, millis());
          }
        } else {
          levelStartTime = 0;
        }
      }
    }
  }

  // ---------- IR SENSORS ----------
  // Reject very brief IR glitches without delaying normal steering significantly.
  const unsigned long irStableMs = 5;
  bool rawLeftBlack = (digitalRead(leftIR) == LEFT_BLACK_LEVEL);
  bool rawRightBlack = (digitalRead(rightIR) == RIGHT_BLACK_LEVEL);
  static bool leftBlack = rawLeftBlack, rightBlack = rawRightBlack;
  static bool leftCandidate = rawLeftBlack, rightCandidate = rawRightBlack;
  static unsigned long leftSince = millis(), rightSince = millis();
  unsigned long irNow = millis();
  if (rawLeftBlack != leftCandidate) {
    leftCandidate = rawLeftBlack;
    leftSince = irNow;
  }
  if (rawRightBlack != rightCandidate) {
    rightCandidate = rawRightBlack;
    rightSince = irNow;
  }
  // Restore the original immediate steering before and on the ramp.
  // Keep filtering only for Task I, where finish detection matters.
  if (phase != PH_DONE) {
    leftBlack = rawLeftBlack;
    rightBlack = rawRightBlack;
  } else {
    if (irNow - leftSince >= irStableMs) leftBlack = leftCandidate;
    if (irNow - rightSince >= irStableMs) rightBlack = rightCandidate;
  }

  // ---------- DISTANCE ----------
  if (rampFinished && !finished) {
    distance = (leftCount - taskDistanceOrigin) * (PI * wheelDiameter) / pulsesPerRevolution;
  }
  else if (!rampFinished) {
    distance = 0;
  }

  // ---------- TASK I: STOP AT 140 CM ----------
  if (running && rampFinished && !targetStopDone &&
      !timedStopping && distance >= targetDistance) {

    stopCar();
    timedStopping = true;
    lastTurn = 0;
    stopStartTime = millis();
  }

  // ---------- TASK I: STOP FOR 3 SECONDS ----------
  if (running && timedStopping) {

    stopCar();

    if (millis() - stopStartTime >= stopDuration) {
      timedStopping = false;
      targetStopDone = true;
      lastTurn = 0;
      // Force a genuine restart before accepting a new finish marker.
      resumeCount = leftCount;
      restartStart = millis();
      restarting = true;
      finishArmed = false;
      finishClearStart = 0;
      finishBlackStart = 0;
    }
  }

  // Keep the restart drive active until actual encoder movement is observed.
  if (running && restarting) {
    unsigned long restartElapsed = millis() - restartStart;
    if (restartElapsed >= restartDuration && leftCount - resumeCount >= restartMinPulses) {
      restarting = false;
    } else if (restartElapsed >= restartMaxMs) {
      restarting = false;
      restartFault = true;
      running = false;
      stopCar();
      if (taskTimerRunning) {
        totalTime += millis() - taskTimerStart;
        taskTimerRunning = false;
      }
    }
  }

  // ---------- MOVEMENT ----------
  if (running && !timedStopping) {

    // Keep uphill momentum while confirming the crest; brake on downhill risk.
    if ((phase == PH_CLIMB && downhillStart != 0) ||
        (phase == PH_PLATFORM && (platformBraking || platformDownStart != 0))) {
      stopCar();
      lastTurn = 0;
    }

    // Task II: stop 4 s at top of ramp
    else if (phase == PH_TOPSTOP) {

      stopCar();

      // Only evaluate tilt on a new measurement. Brief noise is not a fault.
      if (freshMPU) {
        bool levelNow = fabs(relativePitch) <= platformLevelLimit &&
                        fabs(rawRelativePitch) <= platformLevelLimit;
        if (!levelNow) {
          if (topTiltStart == 0) topTiltStart = millis();
          if (millis() - topTiltStart >= topTiltConfirmTime) {
            platformFaultReason = "Top tilt fault";
            platformFault = true;
            running = false;
          }
        } else {
          topTiltStart = 0;
          if (millis() - topStopStart >= topStopDuration) {
            phase = PH_ROTATE;
            rotationStart = millis();
            rotated = 0;
            signedRotation = 0;
            lastGyroTime = millis();
          }
        }
      }
    }

    // Task II: rotate 360 deg
    else if (phase == PH_ROTATE) {

      if (fabs(relativePitch) >= rotationTiltLimit) {
        platformFaultReason = "Turn tilt fault";
        platformFault = true;
        running = false;
        stopCar();
      } else if (millis() - rotationStart >= rotationTimeout) {
        stopCar();
        running = false;
        rotationFault = true;
      }
      else if (rotated >= targetRotation - rotateMargin) {

        stopCar();
        lastTurn = 0;

        // End the task on the crest after completing the rotation.
        running = false;
        finished = true;
        taskTimerRunning = false;
        timedStopping = false;
        restarting = false;
        phase = PH_DONE;

      } else {
        spinLeft();
      }
    }

    // Brake briefly after rotation; also periodically brake on the actual slope.
    else if (phase == PH_DESCEND &&
             (millis() - descentEntryTime < postTurnSettleMs ||
              (descentSeen && relativePitch >= descentThreshold &&
               (millis() - descentEntryTime) % downhillCycleMs < downhillBrakeMs))) {
      stopCar();
      lastTurn = 0;
    }

    // Line following
    else {

      // Require a clear sensor pattern after the restart before accepting a new finish.
      bool bothBlack = leftBlack && rightBlack;
      if (rampFinished && targetStopDone) {
        if (!finishArmed) {
          if (!bothBlack) {
            if (finishClearStart == 0) finishClearStart = millis();
            if (millis() - finishClearStart >= finishClearMs &&
                leftCount - resumeCount >= resumeMinPulses) finishArmed = true;
          } else {
            finishClearStart = 0;
          }
        }
        if (!restarting && finishArmed && bothBlack) {
          if (finishBlackStart == 0) finishBlackStart = millis();
        } else {
          finishBlackStart = 0;
        }
      } else {
        finishBlackStart = 0;
      }
      if (finishBlackStart != 0 &&
          millis() - finishBlackStart >= finishConfirmTime &&
          bothBlack && rampFinished && targetStopDone && finishArmed) {

        stopCar();

        if (taskTimerRunning) {
          totalTime += millis() - taskTimerStart;
          taskTimerRunning = false;
        }

        running = false;
        finished = true;
      }

      else if (leftBlack && !rightBlack) {
        sharpLeft();
        lastTurn = -1;
        lastTurnTime = millis();
      }

      else if (!leftBlack && rightBlack) {
        sharpRight();
        lastTurn = 1;
        lastTurnTime = millis();
      }

      else {   // both white (or both black before the finish is armed)

        if (lastTurn == -1 && millis() - lastTurnTime < ((phase == PH_FLAT && !isClimbing()) || phase == PH_DONE ? recoveryTime : 40UL)) {
          sharpLeft();
        }
        else if (lastTurn == 1 && millis() - lastTurnTime < ((phase == PH_FLAT && !isClimbing()) || phase == PH_DONE ? recoveryTime : 40UL)) {
          sharpRight();
        }
        else {
          forward();
          lastTurn = 0;
        }
      }
    }
  }
  else {
    stopCar();
  }

  // ---------- TIME ----------
  unsigned long elapsedTime = totalTime;

  if (taskTimerRunning) {
    elapsedTime += millis() - taskTimerStart;
  }

  unsigned long seconds = elapsedTime / 1000;

  // ---------- LCD ----------
  if (millis() - lastLCD >= 200) {
    lastLCD = millis();

    lcd.setCursor(0, 0);
    if (finished) {
      lcd.print("Ramp:"); lcd.print(rampAngle, 1); lcd.print("deg     ");
    } else if (platformFault || sensorFault) {
      lcd.print("T:"); lcd.print(relativePitch, 1);
      lcd.print(" A:"); lcd.print(rawRelativePitch, 1); lcd.print("    ");
    } else if (rampFinished) {
      lcd.print("Dist:");
      lcd.print(distance, 1);
      lcd.print("cm     ");
    } else if (phase == PH_PLATFORM) {
      if (platformFault || clearanceTestDone || platformBraking) {
        lcd.print("T:"); lcd.print(relativePitch, 1);
        lcd.print(" A:"); lcd.print(rawRelativePitch, 1); lcd.print("    ");
      } else {
        lcd.print(platformLimitReached ? "Limit:" : (platformLevelFound ? "Extra:" : "Seek:"));
        lcd.print(platformLimitReached ? platformDistance : (platformLevelFound ? platformExtraDistance : platformDistance), 1);
        lcd.print("cm      ");
      }
    } else if (phase == PH_TOPSTOP || phase == PH_ROTATE) {
      lcd.print("Ramp:");
      lcd.print(rampAngle, 1);
      lcd.print("deg     ");
    } else {
      lcd.print("T:");
      lcd.print(relativePitch, 1);
      lcd.print(" A:");
      lcd.print(rawRelativePitch, 1);
      lcd.print("    ");
    }

    lcd.setCursor(0, 1);
    if (sensorFault) {
      lcd.print("MPU read failed ");
    } else if (platformFault) {
      lcd.print("                ");
      lcd.setCursor(0, 1);
      lcd.print(platformFaultReason);
    } else if (clearanceTestDone) {
      lcd.print("SELECT if clear ");
    } else if (phase == PH_PLATFORM && platformBraking) {
      lcd.print(platformLimitReached ? "Limit: checking " : "P6 Level check  ");
    } else if (phase == PH_PLATFORM) {
      lcd.print(platformLevelFound ? "P6 Move L" : "P6 Seek L");
      lcd.print(leftBlack ? 1 : 0);
      lcd.print(" R"); lcd.print(rightBlack ? 1 : 0); lcd.print("   ");
    } else if (crestFault) {
      lcd.print("Missed:+");
      lcd.print(faultPitch, 1);
      lcd.print("deg   ");
    } else if (rotationFault) {
      lcd.print("Turn fail: reset");
    } else if (phase == PH_ROTATE) {
      lcd.print("Turn:");
      lcd.print(rotated, 1);
      lcd.print("deg     ");
    } else if (restartFault) {
      lcd.print("No encoder move ");
    } else if (timedStopping) {
      lcd.print("Stop 3s         ");
    } else if (finished) {
      lcd.print("360 done: STOP  ");
    } else if (!hasStarted && !running) {
      lcd.print("L"); lcd.print(startLeftBlack ? 1 : 0);
      lcd.print(" R"); lcd.print(startRightBlack ? 1 : 0);
      lcd.print(" SELECT   ");
    } else if (!running && !finished) {
      lcd.print("Paused: SELECT  ");
    } else if (phase == PH_DESCEND && debugIR) {
      if (millis() - descentEntryTime < postTurnSettleMs) lcd.print("P4 Turn settle  ");
      else if (!descentSeen) lcd.print("P4 Seek slope   ");
      else if ((leftCount - descentEntryCount) * (PI * wheelDiameter) / pulsesPerRevolution < minTravelAfterTurnCm ||
               (leftCount - confirmedSlopeCount) * (PI * wheelDiameter) / pulsesPerRevolution < minTravelFromSlopeCm) lcd.print("P4 Travel guard ");
      else lcd.print(levelStartTime ? "P4 Ground check " : "P4 Find level   ");
    } else if (rampFinished && targetStopDone && running) {
      lcd.print("L"); lcd.print(leftBlack ? 1 : 0);
      lcd.print(" R"); lcd.print(rightBlack ? 1 : 0);
      lcd.print(restarting ? " Restart   " : (finishArmed && leftCount - resumeCount >= resumeMinPulses ? " FIN ready " : " Resume    "));
    } else if (rampFinished && running && debugIR) {
      lcd.print("L"); lcd.print(leftBlack ? 1 : 0);
      lcd.print(" R"); lcd.print(rightBlack ? 1 : 0);
      lcd.print(" T:"); lcd.print(seconds); lcd.print("s   ");
    } else if (running && phase == PH_FLAT && rampEntryAssist) {
      lcd.print("L"); lcd.print(leftBlack ? 1 : 0);
      lcd.print(" R"); lcd.print(rightBlack ? 1 : 0);
      lcd.print(" UP ASSIST ");
    } else if (debugIR && !rampFinished && phase != PH_TOPSTOP) {
      lcd.print("L");
      lcd.print(leftBlack ? 1 : 0);
      lcd.print(" R");
      lcd.print(rightBlack ? 1 : 0);
      lcd.print(running ? " RUN" : " STP");
      lcd.print(" P");
      lcd.print(phase);
      lcd.print("    ");
    } else if (phase == PH_FLAT) {
      lcd.print("Flat ground     ");
    } else if (phase == PH_CLIMB) {
      lcd.print("Climbing        ");
    } else if (phase == PH_TOPSTOP) {
      lcd.print("Top: Stop 4s    ");
    } else if (phase == PH_DESCEND) {
      lcd.print("Descending      ");
    } else {
      lcd.print("Time:");
      lcd.print(seconds);
      lcd.print("s A:");
      lcd.print(rampAngle, 0);
      lcd.print("      ");
    }
  }
}
