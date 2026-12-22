/*
REQUIRES the Arduino libraries:
- DHT Sensor Library: https://github.com/adafruit/DHT-sensor-library
- Adafruit Unified Sensor Lib: https://github.com/adafruit/Adafruit_Sensor
- OneWire Library: https://github.com/PaulStoffregen/OneWire
- DallasTemperature: https://github.com/milesburton/Arduino-Temperature-Control-Library

PH Sensor Connections:
- Red Wire to 5V
- Yellow Wire to phPin (A0 by default)
- Black Wire to GND

Humidity Sensor (DHT11) Connections:
- VCC to 5V
- DATA to DHTPIN (Digital Pin 3 by default)
- GND to GND

Flow Sensor (GR108) Connections:
- Red Wire (VCC+) to 5V
- Yellow Wire (of sensor 1) to flowPin_1 (Digital Pin 5 by default)
- Yellow Wire (of sensor 2) to flowPin_2 (Digital Pin 6 by default)
- Yellow Wire (of sensor 3) to flowPin_3 (Digital Pin 7 by default)
- Yellow Wire (of sensor 4) to flowPin_4 (Digital Pin 8 by default)
- Black Wire (GND-) to GND

Flow Rate (Amazon Datasheet):
- F=(5.5*Q)±2%
  Where:
- F is frequency in Hz
- Q is L/Min
- 5.5 is Sensor Constant

High Water Level Sensor (XKC-Y25-V):
- Brown Wire (VCC) to 5V
- Blue Wire (GND) to GND
- Yellow Wire (OUT) to HIGH_LEVEL_PIN (Digital Pin 9 by default)
- Black Wire (MODE) disconnected (floating = HIGH when wet)

TDs sensor:
- Yellow wire to A3
- Black wire to GND
- Red wire to 5V

Temperature sensor:
- Dat to (Digtal Pin 2)
- GND to GND
- VCC to 5V

Warning LED:
- Input to Digital Pin 15

Pump Shutoff:
- Input to Digital Pin 16

*/

enum LevelState
{
  Normal = 0,
  Warn = 1,
  Shutoff = 2
};

#include "DHT.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#define ONE_WIRE_BUS 2 // digital pin connected to DAT on sensor
#define DHTPIN 3       // alternatively, use pins 3, 4, 5, 12, 13, or 14
#define DHTTYPE DHT11
#define HIGH_LEVEL_PIN 9 // XKC-Y25-V yellow signal wire (replaces ultrasonic sensors)

bool printLabels = true;    // if CSV header should be included
bool humanReadable = true;  // true = single-row formatted output, false = CSV
bool overwriteLine = false; // true = overwrite same line in place (ANSI terminal required)

LevelState levelState = Normal;
// FOR JACOB: Determine these values
const int warnLEDPin = 15;
const int pumpShutoffPin = 16;
const unsigned long dryResetMs = 5000; // must stay dry 5 s before pump restarts

int phPin = A0;
float phVolt;
float ph = 0;
// calibration constants
float slope = 4.87012897;
float offset = -2.306816462;

DHT dht(DHTPIN, DHTTYPE);
float humPercent;
float ambTemp;

int flowPin_1 = 5;              // pin can be modified as desired
int flowPin_2 = 6;              // pin can be modified as desired
int flowPin_3 = 7;              // pin can be modified as desired
int flowPin_4 = 8;              // pin can be modified as desired
double flowRate_1;              // main value to record
double flowRate_2;              // main value to record
double flowRate_3;              // main value to record
double flowRate_4;              // main value to record
float flowSensorConstant = 5.5; // according to datasheet, should be 5.5 (uncalibrated)
volatile int flowCount_1;
volatile int flowCount_2;
volatile int flowCount_3;
volatile int flowCount_4;
void Flow1();
void Flow2();
void Flow3();
void Flow4();

int recordPeriod = 2; // delay between data readings, in seconds

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

int tdsPin = A3;
int tdsOutput = 0;

float tempC = 0;

float voltagetds = 0;
float ppm = 0;

void setup()
{
  // Initialize the flow sensors
  pinMode(flowPin_1, INPUT); // set input pins
  pinMode(flowPin_2, INPUT);
  pinMode(flowPin_3, INPUT);
  pinMode(flowPin_4, INPUT);
  pinMode(warnLEDPin, OUTPUT);
  pinMode(pumpShutoffPin, OUTPUT);
  digitalWrite(warnLEDPin, LOW);
  digitalWrite(pumpShutoffPin, LOW); // initialize pump shutoff and LED as off
  Serial.begin(9600);
  attachInterrupt(digitalPinToInterrupt(flowPin_1), Flow1, RISING);
  attachInterrupt(digitalPinToInterrupt(flowPin_2), Flow2, RISING);
  attachInterrupt(digitalPinToInterrupt(flowPin_3), Flow3, RISING);
  attachInterrupt(digitalPinToInterrupt(flowPin_4), Flow4, RISING);
  //  Initialize the DHT sensor
  dht.begin();
  // initialize tds
  sensors.begin();
  // high water level switch (XKC-Y25-V drives HIGH/LOW actively, so plain INPUT)
  pinMode(HIGH_LEVEL_PIN, INPUT);
  // pullup resistor temp sensor
  pinMode(ONE_WIRE_BUS, INPUT_PULLUP);
  if (printLabels && !humanReadable)
    Serial.println("Time (ms), PH, Humidity (%), Ambient Temp (C), Liquid Temp (C), TDS (ppm), High Water (0/1), Flow Rate 1 (L/min), Flow Rate 2 (L/min), Flow Rate 3 (L/min), Flow Rate 4 (L/min)"); // CSV header
}

unsigned long lastWetTime = 0; // last time XKC-Y25-V detected liquid
void loop()
{
  // Check high-water sensor first so a failed DHT11 read cannot block shutoff
  bool waterTooHigh = (digitalRead(HIGH_LEVEL_PIN) == HIGH);
  if (waterTooHigh)
  {
    levelState = Shutoff;
    lastWetTime = millis();
    digitalWrite(warnLEDPin, HIGH);
    digitalWrite(pumpShutoffPin, HIGH); // flip HIGH/LOW if your relay is active-LOW
  }
  else if (levelState == Shutoff && (millis() - lastWetTime >= dryResetMs))
  {
    levelState = Normal;
    digitalWrite(warnLEDPin, LOW);
    digitalWrite(pumpShutoffPin, LOW);
  }

  humPercent = dht.readHumidity();
  ambTemp = dht.readTemperature();
  bool dhtOk = !(isnan(humPercent) || isnan(ambTemp));

  // ph
  int sensorValue = analogRead(phPin);
  phVolt = sensorValue * (5.0 / 1023.0); // convert reading to voltage
  ph = slope * phVolt + offset;

  // flow
  noInterrupts();
  flowCount_1 = 0;
  flowCount_2 = 0;
  flowCount_3 = 0;
  flowCount_4 = 0;
  interrupts();
  unsigned long flowStartTime = millis();

  // temp sensor
  sensors.requestTemperatures();
  tempC = sensors.getTempCByIndex(0); // read first sensor

  // analog tds sensor
  tdsOutput = analogRead(tdsPin);
  voltagetds = tdsOutput * (5.0 / 1023.0);
  ppm = (voltagetds * 1000 / 500) * 1.1;

  delay(1000UL * recordPeriod); // delay for some number of seconds
  noInterrupts();               // disable interrupts again
  int count_1 = flowCount_1;
  int count_2 = flowCount_2;
  int count_3 = flowCount_3;
  int count_4 = flowCount_4;
  interrupts(); // enable interrupt for recordDelay
  double flowElapsedSec = (millis() - flowStartTime) / 1000.0;

  // since F=(5.5*Q), Q = F/5.5, where Q is in L/min and F is in Hz
  flowRate_1 = (count_1 / flowElapsedSec) / flowSensorConstant;
  flowRate_2 = (count_2 / flowElapsedSec) / flowSensorConstant;
  flowRate_3 = (count_3 / flowElapsedSec) / flowSensorConstant;
  flowRate_4 = (count_4 / flowElapsedSec) / flowSensorConstant;

  unsigned long currTime = millis(); // current time at end of this iteration

  if (humanReadable)
  {
    unsigned long totalSec = currTime / 1000;
    unsigned int hrs = totalSec / 3600;
    unsigned int mins = (totalSec % 3600) / 60;
    unsigned int secs = totalSec % 60;

    if (overwriteLine)
      Serial.print("\033[2K\r");

    if (hrs < 10)
      Serial.print('0');
    Serial.print(hrs);
    Serial.print(':');
    if (mins < 10)
      Serial.print('0');
    Serial.print(mins);
    Serial.print(':');
    if (secs < 10)
      Serial.print('0');
    Serial.print(secs);

    Serial.print(" | ");
    Serial.print(levelState == Normal ? "NORMAL " : "SHUTOFF");
    Serial.print(" | pH ");
    Serial.print(ph, 2);
    Serial.print(" | H ");
    if (dhtOk)
    {
      Serial.print(humPercent, 0);
      Serial.print('%');
    }
    else
      Serial.print("NA");
    Serial.print(" | AT ");
    if (dhtOk)
      Serial.print(ambTemp, 1);
    else
      Serial.print("NA");
    Serial.print(" | LT ");
    Serial.print(tempC, 2);
    Serial.print(" | TDS ");
    Serial.print(ppm, 0);
    Serial.print(" | HW ");
    Serial.print(waterTooHigh ? "WET" : "DRY");
    Serial.print(" | F ");
    Serial.print(flowRate_1, 2);
    Serial.print(',');
    Serial.print(flowRate_2, 2);
    Serial.print(',');
    Serial.print(flowRate_3, 2);
    Serial.print(',');
    Serial.print(flowRate_4, 2);

    if (!overwriteLine)
      Serial.println();
  }
  else
  {
    Serial.print(currTime);
    Serial.print(",");
    Serial.print(ph);
    Serial.print(",");
    if (dhtOk)
      Serial.print(humPercent);
    else
      Serial.print("NA");
    Serial.print(",");
    if (dhtOk)
      Serial.print(ambTemp);
    else
      Serial.print("NA");
    Serial.print(",");
    Serial.print(tempC);
    Serial.print(",");
    Serial.print(ppm);
    Serial.print(",");
    Serial.print(waterTooHigh ? 1 : 0);
    Serial.print(",");
    Serial.print(flowRate_1);
    Serial.print(",");
    Serial.print(flowRate_2);
    Serial.print(",");
    Serial.print(flowRate_3);
    Serial.print(",");
    Serial.println(flowRate_4);
  }
}

void Flow1()
{
  flowCount_1++;
}
void Flow2()
{
  flowCount_2++;
}
void Flow3()
{
  flowCount_3++;
}
void Flow4()
{
  flowCount_4++;
}