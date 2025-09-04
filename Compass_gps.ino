// #include <TinyGPS++.h>
// #include <TinyGPSPlus.h>

#include "TinyGPS++.h"
#include "SoftwareSerial.h"
#include <Wire.h>
#include <Math.h>

// IST8310 Compass setup
#define IST8310_ADDRESS 0x0E
#define OUTPUT_X_L_REG 0x03
#define CNTL1_REG 0x0A
#define CNTL1_VAL_SINGLE_MEASUREMENT_MODE 0x01

SoftwareSerial serial_connection(3, 4); // TX=3, RX=4
TinyGPSPlus gps;

// Timers for non-blocking delays
unsigned long gpsPreviousMillis = 0;
unsigned long compassPreviousMillis = 0;
const long gpsInterval = 10;     // Read GPS every 100ms
const long compassInterval = 1000; // Read compass every 1s

void setup() {
  Serial.begin(115200);
  serial_connection.begin(115200);
  Wire.begin();
  initializeCompass();
}

void loop() {
  unsigned long currentMillis = millis();

  // Read GPS continuously without delays
  if (currentMillis - gpsPreviousMillis >= gpsInterval) {
    gpsPreviousMillis = currentMillis;
    readGPS();
  }

  // Read compass less frequently
  if (currentMillis - compassPreviousMillis >= compassInterval) {
    compassPreviousMillis = currentMillis;
    readCompass();
  }
}

void readGPS() {
  while (serial_connection.available()) {
    char c = serial_connection.read();
    if (gps.encode(c)) { // Process data as it arrives
      printGPSData();
    }
  }
}

void printGPSData() {
  if (gps.location.isValid()) {
    Serial.print("Latitude: ");
    Serial.println(gps.location.lat(), 6);
    Serial.print("Longitude: ");
    Serial.println(gps.location.lng(), 6);
  }
}

void readCompass() {
  // Minimize I2C blocking time
  Wire.beginTransmission(IST8310_ADDRESS);
  Wire.write(CNTL1_REG);
  Wire.write(CNTL1_VAL_SINGLE_MEASUREMENT_MODE);
  Wire.endTransmission();
  delay(50); // Reduced delay

  Wire.beginTransmission(IST8310_ADDRESS);
  Wire.write(OUTPUT_X_L_REG);
  Wire.endTransmission();
  Wire.requestFrom(IST8310_ADDRESS, 6);

  if (Wire.available() == 6) {
    int x = Wire.read() | (Wire.read() << 8);
    int y = Wire.read() | (Wire.read() << 8);
    x = (x > 32767) ? x - 65536 : x;
    y = (y > 32767) ? y - 65536 : y;
    float heading = atan2(y, x) * 180 / M_PI;
    heading = heading < 0 ? heading + 360 : heading;
    Serial.print("Compass Heading: ");
    Serial.println(heading);
    // delay(2000);
  }
  // noInterrupts();
}

void initializeCompass() {
  Wire.beginTransmission(IST8310_ADDRESS);
  Wire.write(CNTL1_REG);
  Wire.write(CNTL1_VAL_SINGLE_MEASUREMENT_MODE);
  Wire.endTransmission();
  delay(100);
}