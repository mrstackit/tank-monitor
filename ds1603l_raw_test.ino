/*
  Minimal DS1603L raw test for ESP32.

  Wiring:
  - DS1603L VCC -> ESP32 5V/VIN or suitable external sensor supply
  - DS1603L GND -> ESP32 GND
  - DS1603L TX  -> ESP32 GPIO16
  - DS1603L RX  -> not connected

  Serial Monitor: 115200 baud.
*/

#include <Arduino.h>
#include <DS1603L.h>

static constexpr int RAW_TEST_SENSOR_RX_PIN = 4;
static constexpr int RAW_TEST_SENSOR_TX_PIN = 17; // Not connected.
static constexpr uint32_t RAW_TEST_SENSOR_BAUD = 9600;

HardwareSerial SensorSerial(2);
DS1603L tankSensor(SensorSerial);

void setup()
{
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println(F("DS1603L raw library test"));
  Serial.println(F("Sensor TX -> ESP32 GPIO16, common GND required"));

  SensorSerial.begin(RAW_TEST_SENSOR_BAUD, SERIAL_8N1, RAW_TEST_SENSOR_RX_PIN, RAW_TEST_SENSOR_TX_PIN);
  tankSensor.begin();
}

void loop()
{
  const uint16_t levelMm = tankSensor.readSensor();
  Serial.print(F("readSensor() = "));
  Serial.print(levelMm);
  Serial.println(F(" mm"));
  delay(500);
}
