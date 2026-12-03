#include <HX711.h>
#include <Servo.h>
#include <math.h>

const byte DT = 3;
const byte HX711_SCK_PIN = 2;
const byte BUTTON = 4;

const byte GREEN = 6;
const byte YELLOW = 7;
const byte RED = 8;
const byte SERVO_PIN = 9;

// FOR SERVO

const int HOME_ANGLE = 45;
const int PRESS_DIRECTION = -1;  // Clockwise
const int MAX_TRAVEL_DEG = 35;
const int PRESS_DEG = 1;
const int STEP_DELAY = 300;

// FOR LOAD CELL HX711

const float CAL_MASS = 178.0; // depends on the material for calibration (1 pear is 178.0 grams)
const float CONTACT = 15.0;
const float MAX_FORCE = 150.0;

// RIPENESS THRESHOLD (subject to changes)

const float SOFT_LIMIT = 45.0;
const float FIRM_LIMIT = 90.0;

HX711 scale;
Servo arm;

float zeroRaw = 0;
float factor = 0;

bool zeroed = false;
bool calibrated = false;
bool buttonArmed = true;

int currentAngle = HOME_ANGLE;

// LED SYMBOLS

void ledsOff() {
  digitalWrite(RED, LOW);
  digitalWrite(YELLOW, LOW);
  digitalWrite(GREEN, LOW);
}

// SENSORS

bool readRaw(float &value, byte samples = 3) {

  double total = 0;

  for (byte i = 0; i < samples; i++) {

    if (!scale.wait_ready_timeout(1000)) {
      return false;
    }

    total += scale.read();
  }

  value = total / samples;
  return true;
}

bool readWeight(float &grams) {

  float rawValue;

  if (!calibrated || !readRaw(rawValue, 5)) {
    return false;
  }

  grams = (rawValue - zeroRaw) / factor;

  return isfinite(grams);
}

// SERVO REFERENCE POSITION: HORIZONTAL ORIENTATION

void moveHome() {

  while (currentAngle != HOME_ANGLE) {

    if (currentAngle < HOME_ANGLE) {
      currentAngle++;
    } else {
      currentAngle--;
    }

    arm.write(currentAngle);
    delay(15);
  }
}

// ERROR/STOP

void stopTest(const char *message) {

  moveHome();
  ledsOff();

  Serial.print("STOP: ");
  Serial.println(message);

  Serial.println("Servo returned HOME.");
  Serial.println("All LEDs OFF.");
}

// STOP COMMAND

bool stopRequested() {

  while (Serial.available()) {

    char c = Serial.read();

    if (c == 'x' || c == 'X') {
      return true;
    }
  }

  return false;
}

// EMPTYING PLATFORM FOR CALIBRATION

void zeroScale() {

  moveHome();
  calibrated = false;

  float value;

  Serial.println("Zeroing empty platform...");

  if (!readRaw(value, 10)) {
    Serial.println("HX711 ERROR.");
    return;
  }

  zeroRaw = value;
  zeroed = true;

  Serial.println("ZERO SUCCESSFUL.");
  Serial.println("Place calibration weight.");
  Serial.println("Send c to calibrate.");
}

// CALIBRATION TESTING

void calibrateScale() {

  if (!zeroed) {
    Serial.println("Send z first.");
    return;
  }

  calibrated = false;

  float value;

  Serial.println("Calibrating...");

  if (!readRaw(value, 10)) {
    Serial.println("HX711 ERROR.");
    return;
  }

  float difference = value - zeroRaw;

  if (fabs(difference) < 10) {
    Serial.println("Calibration failed.");
    Serial.println("Check calibration weight.");
    return;
  }

  factor = difference / CAL_MASS;
  calibrated = true;

  Serial.print("Calibration factor: ");
  Serial.println(factor, 3);

  Serial.println("CALIBRATION SUCCESSFUL!");
  Serial.println("Remove calibration weight.");
  Serial.println("Place avocado.");
}

// RIPENESS CLASSIFICATION

void classify(float force) {

  ledsOff();

  Serial.println();
  Serial.println("======================");

  Serial.print("FINAL FORCE: ");
  Serial.print(force, 1);
  Serial.println(" gf");

  if (force >= FIRM_LIMIT) {

    digitalWrite(RED, HIGH);

    Serial.println("RESULT: UNRIPE");
    Serial.println("LED INDICATOR: RED");

  }

  else if (force >= SOFT_LIMIT) {

    digitalWrite(GREEN, HIGH);

    Serial.println("RESULT: RIPE");
    Serial.println("LED INDICATOR: GREEN");

  }

  else {

    digitalWrite(YELLOW, HIGH);

    Serial.println("RESULT: POSSIBLY OVERRIPE");
    Serial.println("LED INDICATOR: YELLOW");

  }

  Serial.println("======================");
}

// AVOCADO TEST WITH PUSHBUTTON

void testFruit() {

  if (!calibrated) {

    Serial.println("PLEASE CALIBRATE FIRST.");
    Serial.println("Send z, then c.");

    return;
  }

  // Clear previous LED result.

  ledsOff();
  moveHome();

  delay(300);

  float baseRaw;

  if (!readRaw(baseRaw, 5)) {
    stopTest("HX711 ERROR");
    return;
  }

  float fruitMass = (baseRaw - zeroRaw) / factor;

  if (!isfinite(fruitMass) || fruitMass < 5.0) {
    stopTest("No fruit or invalid weight.");
    return;
  }

  Serial.println();
  Serial.println("STARTING AVOCADO TEST");

  Serial.print("Fruit weight: ");
  Serial.print(fruitMass, 1);
  Serial.println(" g");

  Serial.println("Servo moving CLOCKWISE...");

  int contactAngle = -999;
  float finalForce = 0;

  bool detected = false;

  // Clockwise movement for servo motor.

  for (int step = 1; step <= MAX_TRAVEL_DEG; step++) {

    if (stopRequested()) {
      stopTest("USER STOP");
      return;
    }

    int angle = HOME_ANGLE +
                PRESS_DIRECTION * step;

    if (angle < 0 || angle > 180) {
      stopTest("Invalid servo angle");
      return;
    }

    arm.write(angle);
    currentAngle = angle;

    delay(STEP_DELAY);

    float currentRaw;

    if (!readRaw(currentRaw, 3)) {
      stopTest("HX711 ERROR");
      return;
    }

    // Calculate additional pressing force.

    float force = (currentRaw - baseRaw) / factor;

    if (force < -15.0) {
      stopTest("Negative force. Check calibration.");
      return;
    }

    if (force < 0) {
      force = 0;
    }

    Serial.print("Angle: ");
    Serial.print(angle);

    Serial.print(" | Force: ");
    Serial.print(force, 1);
    Serial.println(" gf");

    // Maximum force protection.

    if (force >= MAX_FORCE) {
      stopTest("MAXIMUM FORCE REACHED");
      return;
    }

    // Detect fruit contact.

    if (contactAngle == -999 && force >= CONTACT) {

      contactAngle = angle;

      Serial.println("FRUIT CONTACT DETECTED!");

      Serial.print("Contact angle: ");
      Serial.println(contactAngle);
    }

    else if (contactAngle != -999 &&
             abs(angle - contactAngle) >= PRESS_DEG) {

      finalForce = force;
      detected = true;
      break;
    }
  }

  if (!detected || finalForce < CONTACT) {
    stopTest("Not enough travel or unstable contact.");
    return;
  }

  Serial.println("MEASUREMENT COMPLETE");
  Serial.println("Servo returning HOME...");

  moveHome();

  classify(finalForce);

  Serial.println("SERVO AT HOME.");
  Serial.println("READY FOR NEXT TEST.");
  Serial.println("Press START again.");
}

// TEST FOR LED FUNCTIONALITY

void testLEDs() {

  const byte pins[] = {RED, YELLOW, GREEN};

  const char *names[] = {"RED", "YELLOW", "GREEN"};

  ledsOff();

  Serial.println("LED TEST STARTED");

  for (byte i = 0; i < 3; i++) {

    digitalWrite(pins[i], HIGH);

    Serial.print(names[i]);
    Serial.println(" LED ON");

    delay(700);

    digitalWrite(pins[i], LOW);
  }

  Serial.println("ALL LEDS OFF");
}

// MOTOR TEST (SERVO)

void testServo() {

  ledsOff();
  moveHome();

  Serial.println("SERVO TEST STARTED.");
  Serial.println("Keep platform empty.");

  for (int step = 1; step <= MAX_TRAVEL_DEG; step++) {

    if (stopRequested()) {
      stopTest("USER STOP");
      return;
    }

    int angle = HOME_ANGLE +
                PRESS_DIRECTION * step;

    arm.write(angle);
    currentAngle = angle;

    Serial.print("Servo angle: ");
    Serial.println(angle);

    delay(STEP_DELAY);
  }

  Serial.println("Returning HOME...");
  moveHome();

  Serial.println("SERVO TEST COMPLETE.");
}

// DISPLAY COMMANDS FOR TESTING IN SERIAL MONITOR

void showMenu() {

  Serial.println();
  Serial.println("===== COMMAND MENU =====");
  Serial.println("l = Test LEDs");
  Serial.println("m = Test servo");
  Serial.println("z = Zero empty platform");
  Serial.println("c = Calibrate load cell");
  Serial.println("w = Read weight");
  Serial.println("s = Start avocado test");
  Serial.println("x = Stop test");
  Serial.println("? = Show menu");
  Serial.println("========================");
}

void setup() {

  Serial.begin(9600);

  pinMode(BUTTON, INPUT_PULLUP);

  pinMode(RED, OUTPUT);
  pinMode(YELLOW, OUTPUT);
  pinMode(GREEN, OUTPUT);

  ledsOff();

  scale.begin(DT, HX711_SCK_PIN);

  arm.attach(SERVO_PIN);
  arm.write(HOME_ANGLE);

  currentAngle = HOME_ANGLE;

  delay(500);

  Serial.println("========================");
  Serial.println("AVOCADO RIPENESS TESTER");
  Serial.println("========================");

  Serial.println("SYSTEM READY.");
  Serial.println("SERVO AT HOME.");
  Serial.println("ALL LEDS OFF.");

  showMenu();
}

void loop() {

  if (Serial.available()) {

    char command = Serial.read();

    if (command != '\n' &&
        command != '\r' &&
        command != ' ') {

      switch (command) {

        case 'l':
          testLEDs();
          break;

        case 'm':
          testServo();
          break;

        case 'z':
          zeroScale();
          break;

        case 'c':
          calibrateScale();
          break;

        case 'w': {

          float grams;

          if (readWeight(grams)) {

            Serial.print("WEIGHT: ");
            Serial.print(grams, 1);
            Serial.println(" g");

          } else {

            Serial.println("HX711 ERROR / NOT CALIBRATED.");
          }

          break;
        }

        case 's':
          testFruit();
          break;

        case 'x':
          stopTest("USER STOP");
          break;

        case '?':
          showMenu();
          break;
      }
    }
  }

  // PUSH BUTTON TO START AVOCADO TEST

  if (digitalRead(BUTTON) == HIGH) {
    buttonArmed = true;
  }

  if (digitalRead(BUTTON) == LOW && buttonArmed) {

    delay(30);

    if (digitalRead(BUTTON) == LOW) {

      buttonArmed = false;

      Serial.println();
      Serial.println("START BUTTON PRESSED!");

      testFruit();
    }
  }
}
