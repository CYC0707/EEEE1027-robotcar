#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int ENA = 3;
const int IN1 = 12;
const int IN2 = 13;
const int IN3 = A3;
const int IN4 = 1;
const int ENB = 11;

void stopCar() {
  // Gear lever in neutral: this stops the motors even if the jumpers are on
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  stopCar();            // make sure the car is stopped at power-on

  lcd.begin(16, 2);
  lcd.print("Press SELECT");
}

void loop() {
  int button = analogRead(A0);

  if (button > 650 && button < 850) {   // SELECT pressed
    lcd.clear();
    lcd.print("Moving...");

    // All wheels forward
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENA, 200);
    analogWrite(ENB, 200);

    for (int sec = 1; sec <= 10; sec++) {
      lcd.setCursor(0, 1);              // second row of the screen
      lcd.print("Time: ");
      lcd.print(sec);
      lcd.print(" s   ");               // spaces clear leftover characters
      delay(1000);                      // wait 1 second
    }

    stopCar();

    lcd.clear();
    lcd.print("Stopped");
    delay(1000);

    // Wait until the button is released so it doesn't restart by itself
    while (analogRead(A0) < 850) {
      delay(10);
    }

    lcd.clear();
    lcd.print("Press SELECT");
  }
}
