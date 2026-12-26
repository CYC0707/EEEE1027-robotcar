
#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// MOTOR PINS
// =====================================

// Right motor
int ENA = 3;
int IN1 = 12;
int IN2 = 13;

// Left motor
int ENB = 11;
int IN3 = A3;
int IN4 = A4;

// =====================================
// IR SENSOR PINS
// =====================================

int leftIR = A1;
int rightIR = A2;

// =====================================
// WHEEL SPEED SENSOR PINS
// =====================================

int leftSpeed = 2;
int rightSpeed = A5;

// =====================================
// SPEED SETTINGS
// =====================================

int straightSpeed = 120;
int sharpTurnSpeed = 150;

// Minimum sharp-turn time
unsigned long turnHoldTime = 250;

// Time to confirm finish line
unsigned long finishConfirmTime = 100;

// =====================================
// DISTANCE VARIABLES
// =====================================

unsigned long leftCount = 0;
unsigned long rightCount = 0;

int oldLeft = HIGH;
int oldRight = HIGH;

float wheelDiameter = 6.5;
int pulsesPerRevolution = 20;

float distance = 0;

// =====================================
// ROBOT STATUS
// =====================================

bool running = false;
bool finished = false;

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
// TURNING VARIABLES
// =====================================

// 0 = No turn
// -1 = Left
// 1 = Right

int turnDirection = 0;
unsigned long turnStartTime = 0;

// =====================================
// FINISH CONFIRMATION VARIABLES
// =====================================

bool checkingFinish = false;
unsigned long finishStartTime = 0;

// =====================================
// LCD VARIABLE
// =====================================

unsigned long lastLCD = 0;

// =====================================
// MOTOR FUNCTIONS
// =====================================

void forward() {

  // Right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // Left motor forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, straightSpeed);
  analogWrite(ENB, straightSpeed);
}

// =====================================
// SHARP LEFT
// =====================================

void sharpLeft() {

  // Right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // Left motor backward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, sharpTurnSpeed);
  analogWrite(ENB, sharpTurnSpeed);
}

// =====================================
// SHARP RIGHT
// =====================================

void sharpRight() {

  // Right motor backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  // Left motor forward
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, sharpTurnSpeed);
  analogWrite(ENB, sharpTurnSpeed);
}

// =====================================
// STOP CAR
// =====================================

void stopCar() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// =====================================
// SETUP
// =====================================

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
  pinMode(rightSpeed, INPUT_PULLUP);

  oldLeft = digitalRead(leftSpeed);
  oldRight = digitalRead(rightSpeed);

  stopCar();

  lcd.print("Robot Ready");
  delay(1000);
  lcd.clear();
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  unsigned long now = millis();

  // =====================================
  // SELECT BUTTON
  // =====================================

  int button = analogRead(A0);

  bool selectPressed =
    (button > 600 && button < 850);

  if (selectPressed && !oldSelect &&
      now - lastButtonTime > 50) {

    if (!finished) {

      if (!running) {

        // Start / resume
        startTime = now;
        running = true;

        turnDirection = 0;
        checkingFinish = false;
      }

      else {

        // Pause
        totalTime += now - startTime;

        running = false;
        turnDirection = 0;
        checkingFinish = false;

        stopCar();
      }
    }

    lastButtonTime = now;
  }

  oldSelect = selectPressed;

  // =====================================
  // READ IR SENSORS
  // =====================================

  // Homemade:
  // Black = LOW
  // White = HIGH

  // Commercial:
  // Black = HIGH
  // White = LOW

  bool leftBlack =
    (digitalRead(leftIR) == LOW);

  bool rightBlack =
    (digitalRead(rightIR) == HIGH);

  // =====================================
  // LINE FOLLOWING
  // =====================================

  if (running) {

    // ---------------------------------
    // BOTH BLACK = CHECK FINISH
    // ---------------------------------

    if (leftBlack && rightBlack) {

      if (!checkingFinish) {
        checkingFinish = true;
        finishStartTime = now;
      }

      // Stop while checking the finish line
      stopCar();

      // Both black continuously for 100ms
      if (now - finishStartTime >=
          finishConfirmTime) {

        totalTime += now - startTime;

        running = false;
        finished = true;

        turnDirection = 0;
      }
    }

    else {

      // Reset finish check if not both black
      checkingFinish = false;

      // ---------------------------------
      // LEFT BLACK = SHARP LEFT
      // ---------------------------------

      if (leftBlack && !rightBlack) {

        if (turnDirection != -1) {
          turnDirection = -1;
          turnStartTime = now;
        }

        sharpLeft();
      }

      // ---------------------------------
      // RIGHT BLACK = SHARP RIGHT
      // ---------------------------------

      else if (!leftBlack && rightBlack) {

        if (turnDirection != 1) {
          turnDirection = 1;
          turnStartTime = now;
        }

        sharpRight();
      }

      // ---------------------------------
      // BOTH WHITE
      // ---------------------------------

      else {

        if (turnDirection != 0 &&
            now - turnStartTime < turnHoldTime) {

          if (turnDirection == -1) {
            sharpLeft();
          }
          else {
            sharpRight();
          }
        }

        else {

          turnDirection = 0;
          forward();
        }
      }
    }
  }

  else {

    stopCar();
    turnDirection = 0;
    checkingFinish = false;
  }

  // =====================================
  // WHEEL SPEED SENSOR COUNTING
  // =====================================

  int newLeft = digitalRead(leftSpeed);
  int newRight = digitalRead(rightSpeed);

  if (oldLeft == HIGH && newLeft == LOW) {
    leftCount++;
  }

  if (oldRight == HIGH && newRight == LOW) {
    rightCount++;
  }

  oldLeft = newLeft;
  oldRight = newRight;

  // =====================================
  // DISTANCE CALCULATION
  // =====================================

  float averagePulses =
    (leftCount + rightCount) / 2.0;

  distance =
    averagePulses *
    (3.14159 * wheelDiameter) /
    pulsesPerRevolution;

  // =====================================
  // TIME CALCULATION
  // =====================================

  unsigned long elapsedTime = totalTime;

  if (running) {
    elapsedTime += now - startTime;
  }

  unsigned long seconds = elapsedTime / 1000;

  // =====================================
  // LCD DISPLAY
  // =====================================

  if (now - lastLCD >= 200) {

    lastLCD = now;

    // First row: Distance
    lcd.setCursor(0, 0);

    lcd.print("Dist:");
    lcd.print(distance, 1);
    lcd.print("cm     ");

    // Second row: Time
    lcd.setCursor(0, 1);

    lcd.print("Time:");
    lcd.print(seconds);
    lcd.print("s       ");
  }
}
