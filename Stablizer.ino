  // rawAx= rawAx-2.48;
  // rawAy = rawAy+1.15;

#include <Wire.h>
#include <FaBo9Axis_MPU9250.h>
 
#define stepPinX 6
#define dirPinX 7
#define stepPinY 9
#define dirPinY 8
 
FaBo9Axis mpu;
 
// PID Constants for x-axis
#define Kp_x 315.0
#define Ki_x 89.0
#define Kd_x 42.0
 
// PID Constants for y-axis
#define Kp_y 315.0
#define Ki_y 89.0
#define Kd_y 42.0
//#define Target_x 6.40
//#define Target_y -0.88

 
// PID variables for x-axis
float prevErrorX = 0, integralX = 0;
 
// PID variables for y-axis
float prevErrorY = 0, integralY = 0;
 
// Maximum tilt limits
const float maxTilt = 20.0; // ±20 degrees
const float deadZone = 0.8;   // No movement within ±0.89 degrees
const int minSpeed = 17;    // Minimum speed to avoid stalling
const int maxSpeed = 1000;  // Maximum speed limit
const float integralLimit = 1000.0; // Limit for integral term
 
// Smoothed PID output
float smoothedOutputX = 0, smoothedOutputY = 0;
const float smoothingFactor = 0.2; // Low-pass filter constant
 
// Buffer size for averaging
#define BUFFER_SIZE 8
 
// Buffers for storing recent IMU values
float axBuffer[BUFFER_SIZE] = {0};
float ayBuffer[BUFFER_SIZE] = {0};
int bufferIndex = 0;
 
void setup() {
   Serial.begin(115200);
  Serial.println("RESET");
  Serial.println();
 
 
  Serial.println("configuring device.");
 
  if (mpu.begin()) {
    Serial.println("configured FaBo 9Axis I2C Brick");
  } else {
    Serial.println("device error");
    while(1);
  }
 
  // Configure stepper motor pins
  pinMode(stepPinX, OUTPUT);
  pinMode(dirPinX, OUTPUT);
  pinMode(stepPinY, OUTPUT);
  pinMode(dirPinY, OUTPUT);
}
 
void loop() {
  // Serial.println("----------------------------------------------------------------------");
 
 // Read accelerometer data
  float rawAx, rawAy, rawAz;
  mpu.readAccelXYZ(&rawAx, &rawAy, &rawAz); // Call the function to read accelerometer data
 
  // Check for invalid accelerometer values (e.g., values too high/low indicating a read error)
  if (isnan(rawAx) || isnan(rawAy) || isnan(rawAz)) {
    Serial.println("Invalid accelerometer data received. Attempting to reset IMU...");
    // resetIMU(); // Reset the IMU if invalid data is received
    return; // Skip the rest of the loop if data is invalid
  }
 
  // Convert raw values to angles (assuming flat surface is zero)
  rawAx *= 57.3; // Convert to degrees
  rawAy *= 57.3;

   rawAx= rawAx-4.50;
   rawAy = rawAy+3.20;




 
  // Update buffers with new readings
  updateBuffer(axBuffer, rawAx);
  updateBuffer(ayBuffer, rawAy);
 
  // Get averaged values
  float ax = calculateAverage(axBuffer);
  float ay = calculateAverage(ayBuffer);
 
//  float ax,ay;
  // Clamp tilt to ±20 degrees
  Serial.print(" ax: ");
  Serial.println(ax);
  Serial.print(" ay: ");
  Serial.println(ay);
  ax = constrain(ax, -maxTilt, maxTilt);
  ay = constrain(ay, -maxTilt, maxTilt);
 
  Serial.print("Averaged ax: ");
  Serial.println(ax);
  Serial.print("Averaged ay: ");
  Serial.println(ay);
 
  stabilizeAxes(ax, ay, deadZone);
  // delayMicroseconds(5);
}
 
float stabilizeAxis(float angle, float* prevError, float* integral, float Kp, float Ki, float Kd) {
  float target = 0; // Target is 0 degrees
  float error = target - angle;
 
  // Proportional term
  float Pout = Kp * error;
 
  // Integral term with clamping
  *integral += error;
  *integral = constrain(*integral, -integralLimit, integralLimit);
  float Iout = Ki * (*integral);
 
  // Derivative term
  float derivative = error - (*prevError);
  float Dout = Kd * derivative;
 
  // Calculate PID output
  float output = Pout + Iout + Dout;
 
  // Update previous error
  *prevError = error;
 
  // Map output to motor speed range
  output = constrain(output, -maxSpeed, maxSpeed);
 
  // Serial.print("PID Output: ");
  // Serial.println(output);
 
  return output;
}
 
void stabilizeAxes(float ax, float ay, float deadZone) {
  bool xAxisActive = abs(ax) > deadZone;
  bool yAxisActive = abs(ay) > deadZone;
 
  float motorSpeedX = 0, motorSpeedY = 0;
 
  // Compute motor speeds only if active
  if (xAxisActive) {
    motorSpeedX = stabilizeAxis(ax,  &prevErrorX, &integralX, Kp_x, Ki_x, Kd_x);
    smoothedOutputX = smoothOutput(smoothedOutputX, motorSpeedX);
  } else {
    stopMotor(stepPinX);
    resetPID(&integralX); // Reset PID terms
  }
 
  if (yAxisActive) {
    motorSpeedY = stabilizeAxis(ay,  &prevErrorY, &integralY, Kp_y, Ki_y, Kd_y);
    smoothedOutputY = smoothOutput(smoothedOutputY, motorSpeedY);
  } else {
    stopMotor(stepPinY);
    resetPID(&integralY); // Reset PID terms
  }
 
  // Move motors if at least one axis is active
  if (xAxisActive || yAxisActive) {
    if (xAxisActive) moveMotor(stepPinX, dirPinX, smoothedOutputX);
    if (yAxisActive) moveMotor(stepPinY, dirPinY, smoothedOutputY);
  } else {
    //Serial.println("Both axes are within the dead zone. Stopping motors.");
  }
}
 
void moveMotor(int stepPin, int dirPin, float speed) {
  if (speed > 0) {
    digitalWrite(dirPin, HIGH); // Forward
  } else {
    digitalWrite(dirPin, LOW);  // Reverse
    speed = -speed; // Convert to positive for delay
  }
 
  // Generate step pulses with reduced delay for higher speed
  int delayTime = map(speed, minSpeed, maxSpeed, 200, 20); // Faster speeds
  delayTime = constrain(delayTime, 20, 200); // Minimum delay set to 20 µs
 
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(delayTime);
  digitalWrite(stepPin, LOW);
  delayMicroseconds(delayTime);
}
 
void stopMotor(int stepPin) {
  digitalWrite(stepPin, LOW);
}
 
void resetPID(float* integral) {
  *integral = 0; // Reset integral term
}
 
float smoothOutput(float previous, float current) {
  return previous + smoothingFactor * (current - previous);
}
 
// Function to update the buffer with a new value
void updateBuffer(float* buffer, float newValue) {
  buffer[bufferIndex] = newValue;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE; // Wrap around
}
 
// Function to calculate the average of the buffer
float calculateAverage(float* buffer) {
  float sum = 0;
  for (int i = 0; i < BUFFER_SIZE; i++) {
    sum += buffer[i];
  }
  return sum / BUFFER_SIZE;
}