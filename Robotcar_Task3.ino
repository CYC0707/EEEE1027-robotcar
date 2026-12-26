#include <LiquidCrystal.h>

// =====================================
// LCD KEYPAD SHIELD
// =====================================
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// =====================================
// L298N MOTOR PINS
// =====================================

// Right motor
const int ENA = 3;
const int IN1 = 12;
const int IN2 = 13;

// Left motor
const int ENB = 11;
const int IN3 = A3;
const int IN4 = 1;

// =====================================
// HC-SR04 ULTRASONIC SENSOR
// =====================================
const int TRIG_PIN = A4;
const int ECHO_PIN = A5;

// =====================================
// OBSTACLE SETTINGS
// =====================================
const float OBSTACLE_DISTANCE = 20.0;
const float CLEAR_DISTANCE = 23.0;

const unsigned long PING_INTERVAL = 60;
const unsigned long ECHO_TIMEOUT = 6000;

const int OBSTACLE_HITS = 2;
const int CLEAR_HITS = 3;

// =====================================
// MOTOR SPEED
// =====================================
const int straightSpeed = 90;

// =====================================
// ROBOT STATUS
// =====================================
bool running = false;
bool obstacleStopped = false;

// Ultrasonic variables
float obstacleDistance = -1;

int nearCount = 0;
int clearCount = 0;

unsigned long lastPing = 0;

// SELECT button
bool oldSelect = false;
unsigned long lastButtonTime = 0;

// LCD update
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

void stopCar() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// =====================================
// ULTRASONIC DISTANCE FUNCTION
// =====================================

float readObstacleDistance() {

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT);

  // No echo received
  if (duration == 0) {
    return -1;
  }

  // Distance in centimetres
  return (duration * 0.0343) / 2.0;
}

// =====================================
// SETUP
// =====================================

void setup() {

  lcd.begin(16, 2);

  // Motor outputs
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Ultrasonic sensor
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  // Start safely
  stopCar();

  lcd.clear();
  lcd.print("Task III Ready");
  lcd.setCursor(0, 1);
  lcd.print("Press SELECT");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  unsigned long now = millis();

  // -----------------------------------
  // SELECT BUTTON
  // -----------------------------------

  int button = analogRead(A0);

  bool selectPressed =
    (button > 600 && button < 850);

  if (selectPressed && !oldSelect &&
      now - lastButtonTime > 50) {

    running = !running;

    if (running) {

      nearCount = 0;
      clearCount = 0;
      lastPing = 0;

      lcd.clear();
      lcd.print("Robot Started");

    } else {

      stopCar();

      nearCount = 0;
      clearCount = 0;

      lcd.clear();
      lcd.print("Robot Paused");
    }

    lastButtonTime = now;
  }

  oldSelect = selectPressed;

  // -----------------------------------
  // IF PAUSED, STOP THE MOTORS
  // -----------------------------------

  if (!running) {

    stopCar();
    return;
  }

  // -----------------------------------
  // ULTRASONIC SENSOR CHECK
  // -----------------------------------

  if (now - lastPing >= PING_INTERVAL) {

    lastPing = now;

    obstacleDistance = readObstacleDistance();

    // Check for an obstacle
    if (!obstacleStopped) {

      if (obstacleDistance > 0 &&
          obstacleDistance <= OBSTACLE_DISTANCE) {

        nearCount++;

      } else {

        nearCount = 0;
      }

      // Two consecutive close readings
      if (nearCount >= OBSTACLE_HITS) {

        obstacleStopped = true;

        nearCount = 0;
        clearCount = 0;

        stopCar();

        lcd.clear();
        lcd.print("OBSTACLE FOUND");
        lcd.setCursor(0, 1);
        lcd.print("ROBOT STOPPED");
      }
    }

    // Check whether the obstacle is removed
    else {

      if (obstacleDistance > CLEAR_DISTANCE) {

        clearCount++;

      } else {

        // Invalid or close readings do not count
        clearCount = 0;
      }

      // Three consecutive clear readings
      if (clearCount >= CLEAR_HITS) {

        obstacleStopped = false;

        clearCount = 0;
        nearCount = 0;

        lcd.clear();
        lcd.print("PATH CLEAR");
        lcd.setCursor(0, 1);
        lcd.print("MOVING AGAIN");
      }
    }
  }

  // -----------------------------------
  // ROBOT MOVEMENT CONTROL
  // -----------------------------------

  if (obstacleStopped) {

    stopCar();

  } else {

    forward();
  }

  // -----------------------------------
  // LCD DISPLAY
  // -----------------------------------

  if (millis() - lastLCD >= 200) {

    lastLCD = millis();

    if (obstacleStopped) {

      lcd.setCursor(0, 0);
      lcd.print("ROBOT STOPPED   ");

      lcd.setCursor(0, 1);
      lcd.print("Obstacle Ahead  ");

    } else {

      lcd.setCursor(0, 0);
      lcd.print("Distance:");

      if (obstacleDistance < 0) {

        lcd.print("---");

      } else {

        lcd.print(obstacleDistance, 1);
      }

      lcd.print("cm   ");

      lcd.setCursor(0, 1);
      lcd.print("MOVING FORWARD  ");
    }
  }
}
