#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// MOTOR PINS
// =====================================

int ENA = 3;
int IN1 = 12;
int IN2 = 13;

int ENB = 11;
int IN3 = A3;
int IN4 = A4;

// =====================================
// IR SENSOR PINS
// =====================================

int leftIR = A1;
int rightIR = A2;

// =====================================
// SPEED SENSOR
// =====================================

int leftSpeed = 2;

volatile unsigned long leftCount = 0;
volatile unsigned long lastPulseTime = 0;

volatile bool countEnabled = false;

const unsigned long pulseFilter = 5000;

// =====================================
// MOTOR SPEED SETTINGS
// =====================================

int straightSpeed = 105;
int sharpTurnSpeed = 140;

// =====================================
// TURNING SETTINGS
// =====================================

unsigned long turnHoldTime = 50;
unsigned long extendedHoldTime = 390;
unsigned long cornerConfirmTime = 30;
unsigned long extraSharpHoldTime = 145;

unsigned long activeHoldTime = 200;

// =====================================
// TURNING VARIABLES
// =====================================

// -1 = Left
//  0 = Straight
//  1 = Right

int turnDirection = 0;

unsigned long turnStartTime = 0;
unsigned long lastBlackTime = 0;

// =====================================
// DISTANCE SETTINGS
// =====================================

float wheelDiameter = 6.5;
float pulsesPerRevolution = 20;

float distance = 0;
float distanceCalibration = 1.0;

float stopDistance = 140.0;
float brakeCompensation = 0.0;

// =====================================
// AUTOMATIC STOP SETTINGS
// =====================================

unsigned long stopDuration = 3000;
unsigned long stopStartTime = 0;

bool hasStopped = false;
bool waitingAtStop = false;

// =====================================
// ROBOT STATUS
// =====================================

bool running = false;
bool finished = false;
bool started = false;

// =====================================
// BUTTON VARIABLES
// =====================================

bool oldSelect = false;

unsigned long lastButtonTime = 0;

// =====================================
// TIMER VARIABLES
// =====================================

unsigned long startTime = 0;
unsigned long totalTime = 0;

// =====================================
// FINISH LINE VARIABLES
// =====================================

bool checkingFinish = false;

unsigned long finishStartTime = 0;
unsigned long finishConfirmTime = 100;

// =====================================
// LCD VARIABLES
// =====================================

unsigned long lastLCD = 0;

// =====================================
// ENCODER INTERRUPT
// =====================================

void countPulse() {

  unsigned long now = micros();

  if (countEnabled &&
      now - lastPulseTime >= pulseFilter) {

    leftCount++;

    lastPulseTime = now;
  }
}

// =====================================
// MOVE FORWARD
// =====================================

void forward() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  countEnabled = true;

  analogWrite(ENA, straightSpeed);
  analogWrite(ENB, straightSpeed);
}

// =====================================
// SHARP LEFT
// =====================================

void sharpLeft() {

  countEnabled = false;

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, 205);
  analogWrite(ENB, sharpTurnSpeed);
}

// =====================================
// SHARP RIGHT
// =====================================

void sharpRight() {

  countEnabled = false;

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, sharpTurnSpeed);
  analogWrite(ENB, 205);
}

// =====================================
// STOP CAR
// =====================================

void stopCar() {

  countEnabled = false;

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// =====================================
// ACTIVE BRAKING
// =====================================

void brakeCar() {

  countEnabled = false;

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
}

// =====================================
// RESET TURNING VARIABLES
// =====================================

void resetTurn() {

  turnDirection = 0;

  activeHoldTime = turnHoldTime;
}

// =====================================
// EXECUTE REMEMBERED TURN
// =====================================

void executeTurn() {

  if (turnDirection == -1) {

    sharpLeft();
  }

  else if (turnDirection == 1) {

    sharpRight();
  }
}

// =====================================
// LINE FOLLOWING FUNCTION
// =====================================

void followLine(unsigned long now) {

  bool leftBlack =
    (digitalRead(leftIR) == HIGH);

  bool rightBlack =
    (digitalRead(rightIR) == LOW);

  bool bothWhite =
    !leftBlack && !rightBlack;

  // ===================================
  // PROTECTED EXTENDED TURN
  // ===================================

  if (turnDirection != 0 &&
      activeHoldTime == extendedHoldTime &&
      now - turnStartTime < extendedHoldTime) {

    if (leftBlack || rightBlack) {

      lastBlackTime = now;
    }

    checkingFinish = false;

    executeTurn();

    return;
  }

  // ===================================
  // BOTH BLACK = FINISH LINE
  // ===================================

  if (leftBlack && rightBlack) {

    if (!checkingFinish) {

      checkingFinish = true;

      finishStartTime = now;

      brakeCar();
    }

    if (now - finishStartTime >=
        finishConfirmTime) {

      totalTime += now - startTime;

      running = false;

      finished = true;

      resetTurn();

      stopCar();
    }

    return;
  }

  checkingFinish = false;

  // ===================================
  // LEFT BLACK = TURN LEFT
  // ===================================

  if (leftBlack && !rightBlack) {

    if (turnDirection != -1) {

      turnDirection = -1;

      turnStartTime = now;

      activeHoldTime = turnHoldTime;
    }

    lastBlackTime = now;

    if (now - turnStartTime >=
        cornerConfirmTime) {

      activeHoldTime = extendedHoldTime;
    }

    sharpLeft();
  }

  // ===================================
  // RIGHT BLACK = TURN RIGHT
  // ===================================

  else if (!leftBlack && rightBlack) {

    if (turnDirection != 1) {

      turnDirection = 1;

      turnStartTime = now;

      activeHoldTime = turnHoldTime;
    }

    lastBlackTime = now;

    if (now - turnStartTime >=
        cornerConfirmTime) {

      activeHoldTime = extendedHoldTime;
    }

    sharpRight();
  }

  // ===================================
  // BOTH WHITE
  // ===================================

  else if (bothWhite) {

    if (turnDirection != 0) {

      bool minimumTurnNotFinished =
        now - turnStartTime < activeHoldTime;

      bool extraTurnRequired =
        activeHoldTime == extendedHoldTime &&
        now - lastBlackTime < extraSharpHoldTime;

      if (minimumTurnNotFinished ||
          extraTurnRequired) {

        executeTurn();

        return;
      }
    }

    resetTurn();

    forward();
  }
}

// =====================================
// SETUP
// =====================================

void setup() {

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  stopCar();

  lcd.begin(16, 2);

  pinMode(leftIR, INPUT);
  pinMode(rightIR, INPUT);

  pinMode(leftSpeed, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(leftSpeed),
    countPulse,
    FALLING
  );

  lcd.print("Robot Ready");

  delay(1000);

  lcd.clear();
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  unsigned long now = millis();

  // ===================================
  // SELECT BUTTON
  // ===================================

  int button = analogRead(A0);

  bool selectPressed =
    (button > 600 && button < 850);

  if (selectPressed &&
      !oldSelect &&
      now - lastButtonTime > 50) {

    if (!finished) {

      if (!running) {

        if (!started) {

          noInterrupts();

          leftCount = 0;
          lastPulseTime = 0;

          interrupts();

          distance = 0;

          totalTime = 0;

          started = true;
        }

        startTime = now;

        running = true;

        resetTurn();

        checkingFinish = false;

        if (waitingAtStop) {

          brakeCar();
        }
      }

      else {

        totalTime += now - startTime;

        running = false;

        resetTurn();

        checkingFinish = false;

        stopCar();
      }
    }

    lastButtonTime = now;
  }

  oldSelect = selectPressed;

  // ===================================
  // READ ENCODER PULSES
  // ===================================

  noInterrupts();

  unsigned long pulses = leftCount;

  interrupts();

  // ===================================
  // DISTANCE CALCULATION
  // ===================================

  distance =
    (float)pulses *
    (PI * wheelDiameter) /
    pulsesPerRevolution *
    distanceCalibration;

  // ===================================
  // AUTOMATIC STOP AT 140CM
  // ===================================

  if (running &&
      !hasStopped &&
      distance >=
        stopDistance - brakeCompensation) {

    hasStopped = true;

    waitingAtStop = true;

    stopStartTime = now;

    checkingFinish = false;

    brakeCar();
  }

  // ===================================
  // WAIT FOR 3 SECONDS
  // ===================================

  if (waitingAtStop &&
      now - stopStartTime >= stopDuration) {

    waitingAtStop = false;

    if (turnDirection != 0) {

      turnStartTime += now - stopStartTime;

      lastBlackTime += now - stopStartTime;
    }

    checkingFinish = false;
  }

  // ===================================
  // MOTOR CONTROL
  // ===================================

  if (!running) {

    stopCar();
  }

  else if (waitingAtStop) {

    // Remain stopped for 3 seconds
  }

  else {

    followLine(now);
  }

  // ===================================
  // TIME CALCULATION
  // ===================================

  unsigned long elapsedTime = totalTime;

  if (running) {

    elapsedTime += now - startTime;
  }

  unsigned long seconds =
    elapsedTime / 1000;

  // ===================================
  // LCD DISPLAY
  // ===================================

  if (now - lastLCD >= 200) {

    lastLCD = now;

    // First row: Distance

    lcd.setCursor(0, 0);
    lcd.print("                ");

    lcd.setCursor(0, 0);

    lcd.print("Dist:");
    lcd.print(distance, 1);
    lcd.print("cm");

    // Second row

    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);

    // Finish line reached

    if (finished) {

      lcd.print("End Time:");
      lcd.print(seconds);
      lcd.print("s");
    }

    // Automatic 3-second stop

    else if (waitingAtStop) {

      unsigned long remaining =
        stopDuration -
        (now - stopStartTime);

      lcd.print("Waiting:");
      lcd.print((remaining + 999) / 1000);
      lcd.print("s");
    }

    // Manually paused

    else if (!running) {

      lcd.print("Press SELECT");
    }

    // Turning left

    else if (turnDirection == -1) {

      if (activeHoldTime ==
          extendedHoldTime) {

        if (now - turnStartTime >=
            extendedHoldTime) {

          lcd.print("Extra Left");
        }

        else {

          lcd.print("Extended Left");
        }
      }

      else {

        lcd.print("Normal Left");
      }
    }

    // Turning right

    else if (turnDirection == 1) {

      if (activeHoldTime ==
          extendedHoldTime) {

        if (now - turnStartTime >=
            extendedHoldTime) {

          lcd.print("Extra Right");
        }

        else {

          lcd.print("Extended Right");
        }
      }

      else {

        lcd.print("Normal Right");
      }
    }

    // Moving forward

    else {

      lcd.print("T:");
      lcd.print(seconds);
      lcd.print("s P:");
      lcd.print(pulses);
    }
  }
}
