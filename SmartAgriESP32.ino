#include <BluetoothSerial.h>
#include <DHT.h>

// =============================
// Pin Configuration
// =============================
const int DHT_PIN = 4;
const int SOIL1_PIN = 34;
const int SOIL2_PIN = 35;
const int SOIL1_POWER_PIN = 25;
const int SOIL2_POWER_PIN = 26;

const int RELAY1_PIN = 32; // Pump 1
const int RELAY2_PIN = 33; // Pump 2
const int RELAY3_PIN = 27; // Pump 3 (sprinkler/cooling)

// =============================
// Relay Logic
// LOW = ON, HIGH = OFF
// =============================
const int RELAY_ON = LOW;
const int RELAY_OFF = HIGH;

// =============================
// DHT22 Setup
// =============================
#define DHTTYPE DHT22
DHT dht(DHT_PIN, DHTTYPE);

// =============================
// Bluetooth
// =============================
BluetoothSerial SerialBT;

const char *BT_DEVICE_NAME = "AgriESP32";

// =============================
// Soil Calibration & Logic
// =============================
const int DRY_VALUE_1 = 3300;
const int WET_VALUE_1 = 700;
const int DRY_VALUE_2 = 3300;
const int WET_VALUE_2 = 700;

const int SOIL_HYSTERESIS = 5;
int soil1MoistureThreshold = 35; // ON below this
int soil2MoistureThreshold = 35; // ON below this

// =============================
// Pump3 temperature logic
// =============================
float tempOnThreshold = 35.0f;
float tempOffThreshold = 32.0f;

// =============================
// Timing / Safety
// =============================
const unsigned long STATUS_PRINT_INTERVAL_MS = 5000;
const unsigned long DHT_READ_INTERVAL_MS = 2000;

const unsigned long SOIL_IDLE_CHECK_INTERVAL_MS = 60000; // 1 min
const unsigned long SOIL_IRRIGATION_CHECK_INTERVAL_MS = 60000; // 1 min (same behavior during irrigation)
const unsigned long SOIL_POWER_STABILIZE_MS = 10000; // 10 sec sensing window
const int SOIL_SAMPLES = 5;

const unsigned long MIN_PUMP_SWITCH_INTERVAL_MS = 5000;
const unsigned long AUTO_WATER_DURATION_MS = 10000;

unsigned long lastStatusPrintMs = 0;
unsigned long lastDhtReadMs = 0;

unsigned long lastPump1SwitchMs = 0;
unsigned long lastPump2SwitchMs = 0;
unsigned long lastPump3SwitchMs = 0;

unsigned long pump1OnSinceMs = 0;
unsigned long pump2OnSinceMs = 0;

// Irrigation scheduler state
unsigned long nextSoilCheckMs = 0;
bool soilReadPending = false;
bool soilSensorsPowered = false;
unsigned long soilPowerOnMs = 0;
bool soilDecisionReady = false;

// =============================
// System State
// =============================
bool autoMode = true;

float temperatureC = NAN;
float humidityPct = NAN;

int soil1Raw = 0;
int soil2Raw = 0;
int soil1Pct = 0;
int soil2Pct = 0;

bool pump1On = false;
bool pump2On = false;
bool pump3On = false;

// =============================
// Utility Helpers
// =============================
int clampInt(int value, int minVal, int maxVal) {
  if (value < minVal) return minVal;
  if (value > maxVal) return maxVal;
  return value;
}

int mapSoilToPercent(int rawValue, int dryValue, int wetValue) {
  long mapped = map(rawValue, dryValue, wetValue, 0, 100);
  return clampInt((int)mapped, 0, 100);
}

bool canSwitchPump(unsigned long lastSwitchMs, unsigned long nowMs) {
  return (nowMs - lastSwitchMs) >= MIN_PUMP_SWITCH_INTERVAL_MS;
}

void setPumpState(int relayPin, bool &pumpState, bool turnOn, unsigned long &lastSwitchMs) {
  unsigned long nowMs = millis();
  if (pumpState == turnOn) return;
  if (!canSwitchPump(lastSwitchMs, nowMs)) return;

  digitalWrite(relayPin, turnOn ? RELAY_ON : RELAY_OFF);
  pumpState = turnOn;
  lastSwitchMs = nowMs;

  Serial.printf("[PUMP] Relay GPIO %d -> %s\n", relayPin, turnOn ? "ON" : "OFF");
}

void setPump1(bool turnOn) {
  bool wasOn = pump1On;
  setPumpState(RELAY1_PIN, pump1On, turnOn, lastPump1SwitchMs);
  if (!wasOn && pump1On) pump1OnSinceMs = millis();
}

void setPump2(bool turnOn) {
  bool wasOn = pump2On;
  setPumpState(RELAY2_PIN, pump2On, turnOn, lastPump2SwitchMs);
  if (!wasOn && pump2On) pump2OnSinceMs = millis();
}

bool irrigationModeActive() {
  return pump1On || pump2On;
}

void setSoilSensorPower(bool on) {
  digitalWrite(SOIL1_POWER_PIN, on ? HIGH : LOW);
  digitalWrite(SOIL2_POWER_PIN, on ? HIGH : LOW);
  soilSensorsPowered = on;
}

// =============================
// Required Modular Functions
// =============================
void readSensors() {
  float newTemp = dht.readTemperature();
  float newHum = dht.readHumidity();

  if (isnan(newTemp) || isnan(newHum)) {
    Serial.println("[ERROR] DHT22 read failed (NaN). Keeping last valid values.");
  } else {
    temperatureC = newTemp;
    humidityPct = newHum;
  }
}

int readSoilSensor1() {
  long sum = 0;
  for (int i = 0; i < SOIL_SAMPLES; i++) {
    sum += analogRead(SOIL1_PIN);
  }
  return (int)(sum / SOIL_SAMPLES);
}

int readSoilSensor2() {
  long sum = 0;
  for (int i = 0; i < SOIL_SAMPLES; i++) {
    sum += analogRead(SOIL2_PIN);
  }
  return (int)(sum / SOIL_SAMPLES);
}

void controlPump1() {
  if (!autoMode) return;

  unsigned long nowMs = millis();

  if (!pump1On) {
    if (soilDecisionReady && soil1Pct < soil1MoistureThreshold) {
      setPump1(true);
    }
    return;
  }

  // Fixed auto-watering duration after low-moisture trigger
  if ((nowMs - pump1OnSinceMs) >= AUTO_WATER_DURATION_MS) {
    setPump1(false);
  }
}

void controlPump2() {
  if (!autoMode) return;

  unsigned long nowMs = millis();

  if (!pump2On) {
    if (soilDecisionReady && soil2Pct < soil2MoistureThreshold) {
      setPump2(true);
    }
    return;
  }

  if ((nowMs - pump2OnSinceMs) >= AUTO_WATER_DURATION_MS) {
    setPump2(false);
  }
}

void controlPumps() {
  if (!autoMode) return;

  controlPump1();
  controlPump2();

  if (!isnan(temperatureC)) {
    if (!pump3On && temperatureC >= tempOnThreshold) {
      setPumpState(RELAY3_PIN, pump3On, true, lastPump3SwitchMs);
    } else if (pump3On && temperatureC <= tempOffThreshold) {
      setPumpState(RELAY3_PIN, pump3On, false, lastPump3SwitchMs);
    }
  }
}

void updateIrrigationLogic() {
  if (!autoMode) {
    if (soilSensorsPowered) setSoilSensorPower(false);
    soilReadPending = false;
    soilDecisionReady = false;
    return;
  }

  unsigned long nowMs = millis();
  unsigned long targetInterval = irrigationModeActive() ? SOIL_IRRIGATION_CHECK_INTERVAL_MS : SOIL_IDLE_CHECK_INTERVAL_MS;

  // Start a soil read cycle only when interval is due
  if (!soilReadPending && nowMs >= nextSoilCheckMs) {
    setSoilSensorPower(true);
    soilPowerOnMs = nowMs;
    soilReadPending = true;
  }

  // After stabilization, sample ADC and power down sensors
  if (soilReadPending && (nowMs - soilPowerOnMs >= SOIL_POWER_STABILIZE_MS)) {
    soil1Raw = readSoilSensor1();
    soil2Raw = readSoilSensor2();

    soil1Pct = mapSoilToPercent(soil1Raw, DRY_VALUE_1, WET_VALUE_1);
    soil2Pct = mapSoilToPercent(soil2Raw, DRY_VALUE_2, WET_VALUE_2);

    setSoilSensorPower(false);
    soilReadPending = false;
    soilDecisionReady = true;

    controlPump1();
    controlPump2();
    soilDecisionReady = false;

    // If pumps turned ON, switch quickly to irrigation monitoring cycle
    targetInterval = irrigationModeActive() ? SOIL_IRRIGATION_CHECK_INTERVAL_MS : SOIL_IDLE_CHECK_INTERVAL_MS;
    nextSoilCheckMs = nowMs + targetInterval;
  }
}

void sendStatus() {
  unsigned long nowMs = millis();
  unsigned long remaining = 0;
  if (nextSoilCheckMs > nowMs) remaining = nextSoilCheckMs - nowMs;

  String modeLabel = irrigationModeActive() ? "IRRIGATION MODE" : "IDLE MODE";

  String status = "\n=== SMART AGRI STATUS ===\n";
  status += "Mode: " + String(autoMode ? "AUTO" : "MANUAL") + "\n";
  status += "Irrigation State: " + modeLabel + "\n";
  status += "Temperature (C): " + String(isnan(temperatureC) ? -999.0 : temperatureC, 1) + "\n";
  status += "Humidity (%): " + String(isnan(humidityPct) ? -999.0 : humidityPct, 1) + "\n";
  status += "Soil1 Raw/%: " + String(soil1Raw) + " / " + String(soil1Pct) + "\n";
  status += "Soil2 Raw/%: " + String(soil2Raw) + " / " + String(soil2Pct) + "\n";
  status += "Pump1: " + String(pump1On ? "ON" : "OFF") + "\n";
  status += "Pump2: " + String(pump2On ? "ON" : "OFF") + "\n";
  status += "Pump3: " + String(pump3On ? "ON" : "OFF") + "\n";
  status += "Next Soil Check In (ms): " + String(remaining) + "\n";
  status += "=========================\n";

  Serial.print(status);
  SerialBT.print(status);
}

void applyManualCommand(const String &cmd) {
  if (cmd == "P1ON") {
    setPump1(true);
  } else if (cmd == "P1OFF") {
    setPump1(false);
  } else if (cmd == "P2ON") {
    setPump2(true);
  } else if (cmd == "P2OFF") {
    setPump2(false);
  } else if (cmd == "P3ON") {
    setPumpState(RELAY3_PIN, pump3On, true, lastPump3SwitchMs);
  } else if (cmd == "P3OFF") {
    setPumpState(RELAY3_PIN, pump3On, false, lastPump3SwitchMs);
  }
}

void handleBluetooth() {
  static String cmdBuffer = "";

  while (SerialBT.available()) {
    char c = (char)SerialBT.read();

    if (c == '\n' || c == '\r') {
      if (cmdBuffer.length() == 0) continue;

      cmdBuffer.trim();
      cmdBuffer.toUpperCase();
      Serial.printf("[BT] Command: %s\n", cmdBuffer.c_str());

      if (cmdBuffer == "AUTOON") {
        autoMode = true;
        nextSoilCheckMs = millis();
        temperatureC = NAN;
        humidityPct = NAN;
        SerialBT.println("[MODE] AUTO ON");
      } else if (cmdBuffer == "AUTOOFF") {
        autoMode = false;
        if (soilSensorsPowered) setSoilSensorPower(false);
        SerialBT.println("[MODE] AUTO OFF (Manual Control Enabled)");
      } else if (cmdBuffer == "MODE:AUTO") {
        autoMode = true;
        nextSoilCheckMs = millis();
        temperatureC = NAN;
        humidityPct = NAN;
        SerialBT.println("[MODE] AUTO ON");
      } else if (cmdBuffer == "MODE:MANUAL") {
        autoMode = false;
        if (soilSensorsPowered) setSoilSensorPower(false);
        SerialBT.println("[MODE] MANUAL ON (Use P1/P2/P3 commands)");
      } else if (cmdBuffer == "STATUS") {
        sendStatus();
      } else if (
        cmdBuffer == "P1ON" || cmdBuffer == "P1OFF" ||
        cmdBuffer == "P2ON" || cmdBuffer == "P2OFF" ||
        cmdBuffer == "P3ON" || cmdBuffer == "P3OFF"
      ) {
        if (autoMode) {
          SerialBT.println("[MODE] Manual pump command blocked in AUTO mode. Use AUTOOFF first.");
        } else {
          applyManualCommand(cmdBuffer);
          SerialBT.println("[PUMP] Manual command applied.");
        }
      } else {
        SerialBT.println("[ERROR] Unknown command.");
      }

      cmdBuffer = "";
    } else {
      cmdBuffer += c;
      if (cmdBuffer.length() > 120) {
        cmdBuffer = "";
        SerialBT.println("[ERROR] Command too long.");
      }
    }
  }
}

void setup() {
  // Force ACTIVE-LOW relays to OFF state immediately at boot, before any other init.
  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);
  pinMode(RELAY3_PIN, OUTPUT);
  digitalWrite(RELAY1_PIN, RELAY_OFF);
  digitalWrite(RELAY2_PIN, RELAY_OFF);
  digitalWrite(RELAY3_PIN, RELAY_OFF);

  // Allow power rails and relay inputs to settle before BT/Sensor initialization.
  delay(10000);

  Serial.begin(115200);
  Serial.println("\n[BOOT] Smart Agriculture ESP32 starting...");

  analogSetPinAttenuation(SOIL1_PIN, ADC_11db);
  analogSetPinAttenuation(SOIL2_PIN, ADC_11db);

  pinMode(SOIL1_POWER_PIN, OUTPUT);
  pinMode(SOIL2_POWER_PIN, OUTPUT);

  setSoilSensorPower(false);

  dht.begin();

  if (!SerialBT.begin(BT_DEVICE_NAME)) {
    Serial.println("[ERROR] Bluetooth init failed.");
  } else {
    Serial.printf("[BT] Bluetooth started. Device: %s\n", BT_DEVICE_NAME);
  }

}

void loop() {
  unsigned long nowMs = millis();

  handleBluetooth();

  if (nowMs - lastDhtReadMs >= DHT_READ_INTERVAL_MS) {
    lastDhtReadMs = nowMs;
    readSensors();
  }

  updateIrrigationLogic();
  controlPumps();

  if (nowMs - lastStatusPrintMs >= STATUS_PRINT_INTERVAL_MS) {
    lastStatusPrintMs = nowMs;
    sendStatus();
  }

  delay(10);
}

