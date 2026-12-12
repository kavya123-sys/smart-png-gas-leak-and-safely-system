#include <Arduino.h>
#include <BluetoothSerial.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <math.h>

// =====================================================
// SMART PNG GAS LEAK & FIRE SAFETY SYSTEM
// ESP32 + 3 MQ-4 + DHT11 + HX710B + OLED + BLUETOOTH
//
// Educational prototype only. Not a certified gas alarm.
// =====================================================

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth requires a compatible Classic ESP32 board.
#endif

BluetoothSerial SerialBT;

const char* BT_DEVICE_NAME = "GasMonitor_ESP32";
bool previousBTClient = false;

// ---------------- OLED ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
bool oledOK = false;

// ---------------- PINS ----------------
const int mqPins[3] = {34, 35, 32};

// IMPORTANT: This code assumes DHT11 DATA is connected to GPIO 23.
// If your actual wire is on GPIO 33, change 23 to 33 here.
#define DHT_PIN 23
#define DHT_TYPE DHT11
DHT dht(DHT_PIN, DHT_TYPE);

// HX710B
const int HX_SCK = 18;
const int HX_DOUT = 19;

// LEDs
const int greenLEDs[3] = {13, 16, 25};
const int redLEDs[3] = {14, 17, 26};

// Buzzer
const int BUZZER_PIN = 2;

// ---------------- BUZZER TYPE ----------------
// Set true for an active buzzer, false for a passive buzzer.
const bool BUZZER_ACTIVE = true;
const bool BUZZER_ACTIVE_LOW = false;
const int PASSIVE_FREQ_HZ = 2500;

// ---------------- THRESHOLDS ----------------
// These are prototype ADC thresholds, NOT validated gas concentration limits.
const int GAS_THRESHOLD = 2500;
const int GAS_HYSTERESIS = 100;
const float TEMP_DANGER_C = 40.0;

const int MQ_FAULT_LOW = 20;

// ---------------- PRESSURE ----------------
// This is a raw-count change threshold, not a pressure value in physical units.
const long PRESSURE_DELTA_THRESHOLD = 50000;
const long PRESSURE_HYSTERESIS = 5000;
const int HX_BASELINE_SAMPLES = 10;
const int HX_FAIL_LIMIT = 6;

// ---------------- TIMING ----------------
const unsigned long SENSOR_INTERVAL = 1000;
const unsigned long DHT_INTERVAL = 2000;
const unsigned long REPORT_INTERVAL = 1000;
const unsigned long OLED_INTERVAL = 250;
const unsigned long PAGE_INTERVAL = 5000;
const unsigned long BEEP_ON_MS = 300;
const unsigned long BEEP_OFF_MS = 300;
const unsigned long FAULT_BLINK_MS = 500;

// ---------------- STATE ----------------
enum FloorState {
  ST_SAFE = 0,
  ST_DANGER = 1,
  ST_FAULT = 2
};

int gasRaw[3] = {0, 0, 0};
float gasRs[3] = {NAN, NAN, NAN};

bool gasDanger[3] = {false, false, false};
bool gasFault[3] = {true, true, true};
bool floorDanger[3] = {false, false, false};

FloorState floorState[3] = {
  ST_FAULT, ST_FAULT, ST_FAULT
};

// DHT11 temperature
float temperatureC = NAN;
bool tempDanger = false;
bool tempFault = true;
bool dhtHasBeenRead = false;
unsigned long lastDHTTime = 0;

// Pressure
long hxRaw = 0;
bool hxReady = false;
int hxFailCount = 0;
bool hxFault = false;
bool pressureCalibrated = false;

double baselineSum = 0;
int baselineCount = 0;

long hxBaseline = 0;
long pressureDelta = 0;
bool pressureDanger = false;

// Alarm
bool alarmRequested = false;
int dangerCount = 0;

bool beepPhaseOn = false;
bool buzzerOutOn = false;
bool alarmWasActive = false;

unsigned long lastToggle = 0;

unsigned long lastSensorTime = 0;
unsigned long lastReportTime = 0;
unsigned long lastOledTime = 0;
unsigned long lastPageTime = 0;

int currentPage = 0;

// =====================================================
// STATE TEXT
// =====================================================

const char* stateText(FloorState s) {
  if (s == ST_DANGER) return "DANGER";
  if (s == ST_FAULT) return "FAULT";
  return "SAFE";
}

// =====================================================
// BUZZER
// =====================================================

void buzzerBegin() {
  if (BUZZER_ACTIVE) {
    pinMode(BUZZER_PIN, OUTPUT);
  } else {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(BUZZER_PIN, PASSIVE_FREQ_HZ, 8);
#else
    ledcSetup(0, PASSIVE_FREQ_HZ, 8);
    ledcAttachPin(BUZZER_PIN, 0);
#endif
  }
}

void buzzerWrite(bool on) {
  buzzerOutOn = on;

  if (BUZZER_ACTIVE) {
    bool level = BUZZER_ACTIVE_LOW ? !on : on;
    digitalWrite(BUZZER_PIN, level ? HIGH : LOW);
  } else {
    int duty = on ? 128 : 0;

    if (BUZZER_ACTIVE_LOW) {
      duty = on ? 127 : 255;
    }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(BUZZER_PIN, duty);
#else
    ledcWrite(0, duty);
#endif
  }
}

// =====================================================
// ADC AVERAGE
// =====================================================

int readAverage(int pin) {
  uint32_t total = 0;

  for (int i = 0; i < 8; i++) {
    total += analogRead(pin);
    delayMicroseconds(150);
  }

  return total / 8;
}

// =====================================================
// DHT11 TEMPERATURE
// =====================================================

void updateTemperature(unsigned long now) {
  if (dhtHasBeenRead && now - lastDHTTime < DHT_INTERVAL) {
    return;
  }

  lastDHTTime = now;
  dhtHasBeenRead = true;

  float temperature = dht.readTemperature();

  if (isnan(temperature)) {
    temperatureC = NAN;
    tempFault = true;
  } else {
    temperatureC = temperature;
    tempFault = false;
  }
}

// =====================================================
// HX710B PRESSURE SENSOR
// =====================================================

bool readHX710(long &reading) {
  digitalWrite(HX_SCK, LOW);

  if (digitalRead(HX_DOUT) == HIGH) {
    return false;
  }

  uint32_t value = 0;

  for (int i = 0; i < 24; i++) {
    digitalWrite(HX_SCK, HIGH);
    delayMicroseconds(1);

    value = (value << 1) |
      (digitalRead(HX_DOUT) ? 1UL : 0UL);

    digitalWrite(HX_SCK, LOW);
    delayMicroseconds(1);
  }

  // Preserve the original module's 3-pulse selection sequence.
  for (int i = 0; i < 3; i++) {
    digitalWrite(HX_SCK, HIGH);
    delayMicroseconds(1);

    digitalWrite(HX_SCK, LOW);
    delayMicroseconds(1);
  }

  // Sign-extend the 24-bit two's-complement reading.
  if (value & 0x800000UL) {
    value |= 0xFF000000UL;
  }

  reading = (int32_t)value;
  return true;
}

// =====================================================
// READ ALL SENSORS
// =====================================================

void readSensors(unsigned long now) {
  // MQ-4 sensors
  for (int i = 0; i < 3; i++) {
    gasRaw[i] = readAverage(mqPins[i]);
    gasFault[i] = gasRaw[i] <= MQ_FAULT_LOW;

    // Diagnostic estimate only; it is not calibrated gas concentration.
    if (gasRaw[i] > 0) {
      gasRs[i] =
        10000.0 * (4095.0 - gasRaw[i]) / gasRaw[i];
    } else {
      gasRs[i] = NAN;
    }

    if (gasFault[i]) {
      gasDanger[i] = false;
    } else if (gasRaw[i] >= GAS_THRESHOLD) {
      gasDanger[i] = true;
    } else if (gasRaw[i] < GAS_THRESHOLD - GAS_HYSTERESIS) {
      gasDanger[i] = false;
    }
  }

  // DHT11 is sampled on its own 2-second interval.
  updateTemperature(now);

  // HX710B
  long r;

  if (readHX710(r)) {
    hxRaw = r;
    hxReady = true;
    hxFailCount = 0;
    hxFault = false;

    if (!pressureCalibrated) {
      baselineSum += (double)r;
      baselineCount++;

      if (baselineCount >= HX_BASELINE_SAMPLES) {
        hxBaseline = (long)(baselineSum / baselineCount);
        pressureCalibrated = true;

        Serial.print("HX710B baseline set: ");
        Serial.println(hxBaseline);
      }
    } else {
      pressureDelta = hxRaw - hxBaseline;
      long absDelta = labs(pressureDelta);

      if (absDelta >= PRESSURE_DELTA_THRESHOLD) {
        pressureDanger = true;
      } else if (
        absDelta <
        PRESSURE_DELTA_THRESHOLD - PRESSURE_HYSTERESIS
      ) {
        pressureDanger = false;
      }
    }
  } else {
    hxReady = false;

    if (hxFailCount < 1000) {
      hxFailCount++;
    }

    if (hxFailCount >= HX_FAIL_LIMIT) {
      hxFault = true;
      pressureDanger = false;
    }
  }
}

// =====================================================
// FLOOR STATUS LOGIC
// =====================================================

void updateStatuses() {
  tempFault = !isfinite(temperatureC);
  tempDanger = !tempFault && temperatureC >= TEMP_DANGER_C;

  dangerCount = 0;

  for (int i = 0; i < 3; i++) {
    bool danger = gasDanger[i];
    bool fault = gasFault[i];

    // Temperature and pressure are assigned to Floor 2.
    if (i == 1) {
      if (tempDanger) danger = true;
      if (pressureDanger) danger = true;
      if (tempFault) fault = true;
      if (hxFault) fault = true;
    }

    floorDanger[i] = danger;

    // Danger takes display priority over a simultaneous sensor fault.
    if (danger) {
      floorState[i] = ST_DANGER;
    } else if (fault) {
      floorState[i] = ST_FAULT;
    } else {
      floorState[i] = ST_SAFE;
    }

    if (danger) {
      dangerCount++;
    }
  }

  // This prototype sounds the alarm for configured danger conditions.
  // Faults are indicated by the floor's blinking red LED.
  alarmRequested = dangerCount > 0;
}

// =====================================================
// FLOOR LEDS + SHARED BUZZER
// =====================================================

void updateFloorOutputs(unsigned long now) {
  if (alarmRequested) {
    if (!alarmWasActive) {
      alarmWasActive = true;
      beepPhaseOn = true;
      lastToggle = now;
    } else {
      unsigned long width =
        beepPhaseOn ? BEEP_ON_MS : BEEP_OFF_MS;

      if (now - lastToggle >= width) {
        beepPhaseOn = !beepPhaseOn;
        lastToggle = now;
      }
    }

    buzzerWrite(beepPhaseOn);
  } else {
    alarmWasActive = false;
    beepPhaseOn = false;
    buzzerWrite(false);
  }

  for (int i = 0; i < 3; i++) {
    if (floorState[i] == ST_DANGER) {
      digitalWrite(greenLEDs[i], LOW);

      if (dangerCount == 1) {
        digitalWrite(redLEDs[i], HIGH);
      } else {
        digitalWrite(
          redLEDs[i],
          beepPhaseOn ? HIGH : LOW
        );
      }
    } else if (floorState[i] == ST_FAULT) {
      digitalWrite(greenLEDs[i], LOW);
      digitalWrite(
        redLEDs[i],
        ((now / FAULT_BLINK_MS) % 2) ? HIGH : LOW
      );
    } else {
      digitalWrite(redLEDs[i], LOW);
      digitalWrite(greenLEDs[i], HIGH);
    }
  }
}

// =====================================================
// BLUETOOTH
// =====================================================

void startBluetooth() {
  if (SerialBT.begin(BT_DEVICE_NAME)) {
    Serial.print("Bluetooth ready: ");
    Serial.println(BT_DEVICE_NAME);
  } else {
    Serial.println("Bluetooth startup failed");
  }
}

void maintainBluetooth() {
  bool connected = SerialBT.hasClient();

  if (connected && !previousBTClient) {
    Serial.println("Phone connected");
  }

  if (!connected && previousBTClient) {
    Serial.println("Phone disconnected");
  }

  previousBTClient = connected;

  // Discard incoming bytes because this project only transmits data.
  while (SerialBT.available()) {
    SerialBT.read();
  }
}

// =====================================================
// SEND BLUETOOTH JSON DATA
// =====================================================

void sendBluetoothData() {
  if (!SerialBT.hasClient()) return;

  String json;
  json.reserve(1000);

  json += "{\"device\":\"ESP32-3Floor-Gas\",\"floors\":[";

  for (int i = 0; i < 3; i++) {
    if (i > 0) json += ",";

    json += "{\"floor\":";
    json += String(i + 1);

    json += ",\"gas\":";
    json += String(gasRaw[i]);

    json += ",\"gasRs\":";
    json += isfinite(gasRs[i])
      ? String(gasRs[i], 0)
      : String("null");

    json += ",\"gasDanger\":";
    json += gasDanger[i] ? "true" : "false";

    json += ",\"gasFault\":";
    json += gasFault[i] ? "true" : "false";

    json += ",\"danger\":";
    json += floorDanger[i] ? "true" : "false";

    json += ",\"state\":\"";
    json += stateText(floorState[i]);
    json += "\"}";
  }

  json += "],\"temperature\":";
  json += isfinite(temperatureC)
    ? String(temperatureC, 1)
    : String("null");

  json += ",\"tempFloor\":2";

  json += ",\"tempDanger\":";
  json += tempDanger ? "true" : "false";

  json += ",\"tempFault\":";
  json += tempFault ? "true" : "false";

  json += ",\"hx710\":{\"ready\":";
  json += hxReady ? "true" : "false";

  json += ",\"raw\":";
  json += String(hxRaw);

  json += ",\"calibrated\":";
  json += pressureCalibrated ? "true" : "false";

  json += ",\"delta\":";
  json += String(pressureDelta);

  json += ",\"danger\":";
  json += pressureDanger ? "true" : "false";

  json += ",\"fault\":";
  json += hxFault ? "true" : "false";

  json += "}";

  json += ",\"alarm\":";
  json += alarmRequested ? "true" : "false";

  json += ",\"buzzer\":";
  json += buzzerOutOn ? "true" : "false";

  json += ",\"gasThreshold\":";
  json += String(GAS_THRESHOLD);

  json += ",\"tempThreshold\":";
  json += String(TEMP_DANGER_C, 1);

  json += ",\"uptime\":";
  json += String(millis());

  json += "}\n";

  SerialBT.print(json);
}

// =====================================================
// OLED FLOOR PAGE
// =====================================================

void drawFloorPage(int floor) {
  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);

  display.println("3-FLOOR GAS MONITOR");
  display.println("--------------------");

  display.print("Floor: ");
  display.println(floor + 1);

  display.print("Gas ADC: ");
  display.println(gasRaw[floor]);

  display.print("Status: ");
  display.println(stateText(floorState[floor]));

  display.print("BT: ");
  display.println(
    SerialBT.hasClient() ? "CONNECTED" : "WAITING"
  );

  if (floor == 1) {
    display.print("Temp: ");

    if (tempFault) {
      display.println("CHECK DHT11");
    } else {
      display.print(temperatureC, 1);
      display.println(" C");
    }

    display.print("Press: ");

    if (hxFault) {
      display.println("FAULT");
    } else if (!pressureCalibrated) {
      display.println("CALIBRATING");
    } else {
      display.print("dP ");
      display.println(pressureDelta);
    }
  }

  display.display();
}

// =====================================================
// OLED DANGER PAGE
// =====================================================

void drawDangerPage() {
  display.clearDisplay();

  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);

  display.println("!! DANGER ALERT !!");

  for (int i = 0; i < 3; i++) {
    display.print("Floor ");
    display.print(i + 1);
    display.print(": ");
    display.println(stateText(floorState[i]));
  }

  display.println("--------------------");
  display.print("Temp: ");

  if (tempFault) {
    display.println("CHECK DHT11");
  } else {
    display.print(temperatureC, 1);
    display.println(" C");
  }

  display.print("Press dP: ");

  if (hxFault) {
    display.println("FAULT");
  } else if (!pressureCalibrated) {
    display.println("CAL");
  } else {
    display.println(pressureDelta);
  }

  display.display();
}

// =====================================================
// OLED UPDATE
// =====================================================

void updateOLED(unsigned long now) {
  if (!oledOK) return;
  if (now - lastOledTime < OLED_INTERVAL) return;

  lastOledTime = now;

  if (alarmRequested) {
    drawDangerPage();
    return;
  }

  if (now - lastPageTime >= PAGE_INTERVAL) {
    lastPageTime = now;
    currentPage = (currentPage + 1) % 3;
  }

  drawFloorPage(currentPage);
}

// =====================================================
// SERIAL MONITOR
// =====================================================

void printReadings() {
  Serial.println();
  Serial.println("========== MONITOR ==========");

  for (int i = 0; i < 3; i++) {
    Serial.printf(
      "Floor %d | Gas ADC: %d | Rs: ",
      i + 1,
      gasRaw[i]
    );

    if (isfinite(gasRs[i])) {
      Serial.print(gasRs[i], 0);
    } else {
      Serial.print("n/a");
    }

    Serial.printf(
      " | %s\n",
      stateText(floorState[i])
    );
  }

  Serial.print("DHT11 Temperature: ");

  if (tempFault) {
    Serial.println("INVALID - CHECK DHT11 WIRING");
  } else {
    Serial.print(temperatureC, 1);
    Serial.println(" C");
  }

  Serial.print("HX710B raw: ");

  if (hxFault) {
    Serial.print("FAULT");
  } else if (hxReady) {
    Serial.print(hxRaw);
  } else {
    Serial.print("NOT READY");
  }

  Serial.print(" | baseline: ");

  if (pressureCalibrated) {
    Serial.print(hxBaseline);
  } else {
    Serial.print("calibrating");
  }

  Serial.print(" | dP: ");
  Serial.print(pressureDelta);

  Serial.print(" | limit: ");
  Serial.println(PRESSURE_DELTA_THRESHOLD);

  Serial.print("Alarm: ");
  Serial.print(alarmRequested ? "ACTIVE" : "NORMAL");

  Serial.print(" | shared buzzer: ");
  Serial.println(buzzerOutOn ? "ON" : "off");

  Serial.println("=============================");
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(500);

  analogReadResolution(12);

  // MQ-4 setup
  for (int i = 0; i < 3; i++) {
    pinMode(mqPins[i], INPUT);

    analogSetPinAttenuation(
      mqPins[i],
      ADC_11db
    );

    pinMode(greenLEDs[i], OUTPUT);
    pinMode(redLEDs[i], OUTPUT);

    digitalWrite(greenLEDs[i], LOW);
    digitalWrite(redLEDs[i], LOW);
  }

  // DHT11 initialization
  dht.begin();

  // Buzzer
  buzzerBegin();
  buzzerWrite(false);

  // HX710B
  pinMode(HX_DOUT, INPUT);
  pinMode(HX_SCK, OUTPUT);
  digitalWrite(HX_SCK, LOW);

  // OLED
  Wire.begin(21, 22);
  Wire.setClock(400000);

  oledOK = display.begin(
    SSD1306_SWITCHCAPVCC,
    OLED_ADDRESS
  );

  if (oledOK) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);

    display.println("3-Floor Gas Monitor");
    display.println("Starting sensors...");
    display.display();
  } else {
    Serial.println("OLED not found. Check wiring.");
  }

  Serial.println();
  Serial.println("Smart PNG Gas Safety System Starting");
  Serial.println("Serial baud: 115200");
  Serial.println("MQ-4 sensors: GPIO 34, 35, 32");
  Serial.println("DHT11 connected to GPIO 23");
  Serial.println("HX710B: SCK 18, DOUT 19");
  Serial.println("OLED: SDA 21, SCL 22");
  Serial.println("Keep pressure sensor undisturbed during calibration.");
  Serial.println("Allow MQ-4 sensors to warm up as specified by their manufacturer.");
  Serial.println("Prototype thresholds require calibration and validation.");

  startBluetooth();

  lastSensorTime = millis() - SENSOR_INTERVAL;
  lastReportTime = millis();
  lastPageTime = millis();
  lastDHTTime = millis() - DHT_INTERVAL;
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  unsigned long now = millis();

  if (now - lastSensorTime >= SENSOR_INTERVAL) {
    lastSensorTime = now;

    readSensors(now);
    updateStatuses();
  }

  updateFloorOutputs(now);

  if (now - lastReportTime >= REPORT_INTERVAL) {
    lastReportTime = now;

    printReadings();
    sendBluetoothData();
  }

  maintainBluetooth();
  updateOLED(now);

  delay(1);
}
