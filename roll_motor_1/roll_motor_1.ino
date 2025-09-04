#include <SoftwareSerial.h>
#include <DFRobot_WT61PC.h>

// --- Motor pins & parameters ---
const int dirPin = 8;
const int stepPin = 9;
const int stepsPerRevolution = 3200;
const int stepDelay = 500;

// --- IMU communication ---
SoftwareSerial mySerial(5, 4); // RX = D5, TX = D4
DFRobot_WT61PC sensor(&mySerial);

// --- Control parameters ---
const float deadzone = 1.3;
const float maxCorrectionAngle = 2.0;

// --- PID Constants ---
const float Kp = 61;
const float Ki = 0.4987;
const float Kd = 1.1657;

// --- PID State ---
float prevError = 0.0;
float integral = 0.0;
unsigned long lastTime = 0;

void setup() {
  Serial.begin(115200);
  mySerial.begin(9600);

  pinMode(stepPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  digitalWrite(stepPin, LOW);
  digitalWrite(dirPin, LOW);

  sensor.modifyFrequency(FREQUENCY_10HZ);  // 10Hz output
  delay(100);

  lastTime = millis();
}

void stepMotorAngle(float correctionAngle) {
  // Limit correction angle
  if (correctionAngle > maxCorrectionAngle) correctionAngle = maxCorrectionAngle;
  if (correctionAngle < -maxCorrectionAngle) correctionAngle = -maxCorrectionAngle;

  int steps = abs(correctionAngle) * stepsPerRevolution / 360;
  if (steps == 0) return;

  // Inverse direction logic
  if (correctionAngle > 0) {
    digitalWrite(dirPin, HIGH);  // CW
    Serial.println("Motor → CW (LOW) to reduce negative angle");
  } else {
    digitalWrite(dirPin, LOW); // CCW
    Serial.println("Motor → CCW (HIGH) to reduce positive angle");
  }

  for (int i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(stepDelay);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(stepDelay);
  }
}

void loop() {
  if (!sensor.available()) {
    delay(10);
    return;
  }

  float rawAngle = sensor.Angle.X;
  float currentAngle = (rawAngle > 180.0) ? rawAngle - 360.0 : rawAngle;

  // Error = target(0) - measured
  float error = -currentAngle;

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  integral += error * dt;
  float derivative = (error - prevError) / dt;
  prevError = error;

  float pidOutput = Kp * error + Ki * integral + Kd * derivative;

  // Invert correction direction:
  // Positive error → rotate negative → motor rotates CW (LOW)
  // Negative error → rotate positive → motor rotates CCW (HIGH)
  if (abs(error) > deadzone) {
    Serial.print("Angle: ");
    Serial.print(currentAngle, 2);
    Serial.print(" | Error: ");
    Serial.print(error, 2);
    Serial.print(" | PID output: ");
    Serial.println(pidOutput, 2);

    stepMotorAngle(pidOutput);  // Already inverts correction properly
  } else {
    Serial.println("Stable (within deadzone)");
  }

  delay(100);  // match 10Hz IMU update rate
}
