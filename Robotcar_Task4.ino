#include <SoftwareSerial.h>
#include <LiquidCrystal.h>

// ================================
// LCD
// ================================

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ================================
// Bluetooth
// ================================

SoftwareSerial BT(A4, A5); // RX, TX

// ================================
// Motor driver pins
// ================================

const int ENA = 3;
const int IN1 = 12;
const int IN2 = 13;

const int ENB = 11;
const int IN3 = A3;
const int IN4 = 1;

// ================================
// Motor speed
// ================================

int straightSpeed = 130;
int turnSpeed = 120;

// ================================
// Safety timeout
// ================================

unsigned long lastCommandTime = 0;
const unsigned long commandTimeout = 1000;

char currentCommand = 'S';

// ================================
// Setup
// ================================

void setup() {

    pinMode(ENA, OUTPUT);
    pinMode(ENB, OUTPUT);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    stopMotors();

    BT.begin(9600);

    lcd.begin(16, 2);

    lcd.setCursor(0, 0);
    lcd.print("Bluetooth Mode");

    lcd.setCursor(0, 1);
    lcd.print("Waiting...");
}

// ================================
// Main loop
// ================================

void loop() {

    while (BT.available() > 0) {

        char command = BT.read();

        // Convert lowercase to uppercase
        if (command >= 'a' && command <= 'z') {
            command = command - 'a' + 'A';
        }

        // Ignore line endings and spaces
        if (command == '\n' ||
            command == '\r' ||
            command == ' ') {

            continue;
        }

        switch (command) {

            case 'F':
                moveForward();
                showStatus(command, "Moving Forward");
                break;

            case 'B':
                moveBackward();
                showStatus(command, "Moving Backward");
                break;

            case 'L':
                turnLeft();
                showStatus(command, "Turning Left");
                break;

            case 'R':
                turnRight();
                showStatus(command, "Turning Right");
                break;

            case 'S':
                stopMotors();
                showStatus(command, "Stopped");
                break;

            default:
                stopMotors();
                showStatus('S', "Invalid Command");
                break;
        }
    }

    // Stop if commands stop arriving
    if (currentCommand != 'S' &&
        millis() - lastCommandTime >= commandTimeout) {

        stopMotors();

        currentCommand = 'S';

        lcd.setCursor(0, 1);
        lcd.print("Signal Timeout  ");

        BT.println("Safety Stop");
    }
}


// ================================
// Move forward
// ================================

void moveForward() {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENA, straightSpeed);
    analogWrite(ENB, straightSpeed);
}

// ================================
// Move backward
// ================================

void moveBackward() {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, straightSpeed);
    analogWrite(ENB, straightSpeed);
}


// ================================
// Turn left
// ================================

void turnLeft() {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    // Right motor backward
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    // Left motor forward
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);

    analogWrite(ENA, turnSpeed);
    analogWrite(ENB, turnSpeed);
}

// ================================
// Turn right
// ================================

void turnRight() {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    // Right motor forward
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    // Left motor backward
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);

    analogWrite(ENA, turnSpeed);
    analogWrite(ENB, turnSpeed);
}

// ================================
// Stop motors
// ================================

void stopMotors() {

    analogWrite(ENA, 0);
    analogWrite(ENB, 0);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

// ================================
// LCD and Bluetooth feedback
// ================================

void showStatus(char command, const char* message) {

    lastCommandTime = millis();

    // Update LCD only when command changes
    if (command != currentCommand) {

        currentCommand = command;

        BT.println(message);
    }

    lcd.setCursor(0, 1);
    lcd.print("                ");

    lcd.setCursor(0, 1);
    lcd.print(message);
}
