#include <Arduino.h>
#include <AccelStepper.h>

// --------------------------------------
// MOTOR 1–3: NEMA 17 USING AccelStepper (Driver mode)
// --------------------------------------

#define MOTOR1_STEPS_PER_REV (200 * 5.18)
#define MOTOR2_STEPS_PER_REV 200
#define MOTOR3_STEPS_PER_REV 200

// Motor 1 pins
#define DIR_PIN_1 2
#define STEP_PIN_1 3

// Motor 2 pins
#define DIR_PIN_2 4
#define STEP_PIN_2 5

// Motor 3 pins
#define DIR_PIN_3 6
#define STEP_PIN_3 7

// Create AccelStepper objects (DRIVER mode)
AccelStepper stepper1(AccelStepper::DRIVER, STEP_PIN_1, DIR_PIN_1);
AccelStepper stepper2(AccelStepper::DRIVER, STEP_PIN_2, DIR_PIN_2);
AccelStepper stepper3(AccelStepper::DRIVER, STEP_PIN_3, DIR_PIN_3);

// --------------------------------------
// MOTOR 4: 28BYJ-48 USING 4-WIRE HALF-STEP
// --------------------------------------
#define M4_PIN1 8
#define M4_PIN2 9
#define M4_PIN3 10
#define M4_PIN4 11

#define MOTOR4_STEPS_PER_REV 4096  // 28BYJ-48

AccelStepper stepper4(AccelStepper::HALF4WIRE, M4_PIN1, M4_PIN3, M4_PIN2, M4_PIN4);

// --------------------------------------
// SETUP
// --------------------------------------
void setup() {
  Serial.begin(9600);

  // Setup AccelStepper motors
  stepper1.setMaxSpeed(800);
  stepper2.setMaxSpeed(800);
  stepper3.setMaxSpeed(800);
  stepper4.setMaxSpeed(300);  

  stepper1.setAcceleration(400);
  stepper2.setAcceleration(400);
  stepper3.setAcceleration(400);
  stepper4.setAcceleration(100);

  Serial.println("All motors ready");
}

// --------------------------------------
// LOOP
// --------------------------------------
void loop() {

  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    // Parse delta angles from CSV: delta1,delta2,delta3,delta4
    float delta1 = input.substring(0, input.indexOf(',')).toFloat();
    input = input.substring(input.indexOf(',') + 1);
    float delta2 = input.substring(0, input.indexOf(',')).toFloat();
    input = input.substring(input.indexOf(',') + 1);
    float delta3 = input.substring(0, input.indexOf(',')).toFloat();
    input = input.substring(input.indexOf(',') + 1);
    float delta4 = input.toFloat();

    Serial.print("Delta Angles: M1="); Serial.print(delta1);
    Serial.print(", M2="); Serial.print(delta2);
    Serial.print(", M3="); Serial.print(delta3);
    Serial.print(", M4="); Serial.println(delta4);

    // Convert angles → steps
    long steps1 = round((delta1 / 360.0) * MOTOR1_STEPS_PER_REV);
    long steps2 = round((delta2 / 360.0) * MOTOR2_STEPS_PER_REV);
    long steps3 = round((delta3 / 360.0) * MOTOR3_STEPS_PER_REV);
    long steps4 = round((delta4 / 360.0) * MOTOR4_STEPS_PER_REV); // negative to match direction

    // Queue relative moves
    stepper1.move(steps1);
    stepper2.move(steps2);
    stepper3.move(steps3);
    stepper4.move(steps4);

    // Run all motors concurrently until all finish
    while (stepper1.isRunning() || stepper2.isRunning() || stepper3.isRunning() || stepper4.isRunning()) {
      stepper1.run();
      stepper2.run();
      stepper3.run();
      stepper4.run();
    }

    Serial.println("Movement done");
  }
}

