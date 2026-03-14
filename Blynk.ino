/************************************************************
   ESP32 + RS485 pH Sensor + Soil Moisture + Relay Pump
   + Blynk IoT Full Structure
   ----------------------------------------------------------
   Features
   - Read pH from RS485 Modbus RTU
   - Read soil moisture from analog pin
   - Auto pump control
   - Send values to Blynk
   - Manual pump control from Blynk
   - Clean non-blocking structure using millis()
************************************************************/

#define BLYNK_TEMPLATE_ID "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "PH SOIL MONITOR"
#define BLYNK_AUTH_TOKEN "YOUR_BLYNK_AUTH_TOKEN"

#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// =========================
// WiFi
// =========================
char ssid[] = "YOUR_WIFI_NAME";
char pass[] = "YOUR_WIFI_PASSWORD";

// =========================
// Pin Definition
// =========================
#define RS485_RX_PIN              16
#define RS485_TX_PIN              17
#define RS485_DE_RE_PIN            4

#define SOIL_SENSOR_PIN           34
#define RELAY_PUMP_PIN            25

// =========================
// Relay Logic
// =========================
#define RELAY_ACTIVE_STATE       LOW
#define RELAY_IDLE_STATE         HIGH

// =========================
// Soil Calibration
// Adjust these values by your real sensor
// =========================
#define SOIL_RAW_DRY            3200
#define SOIL_RAW_WET            1200

// =========================
// Control Threshold
// =========================
#define SOIL_MOISTURE_LOW_PERCENT   35
#define SOIL_MOISTURE_HIGH_PERCENT  60

#define PH_LOW_LIMIT                5.50f
#define PH_HIGH_LIMIT               7.50f

// =========================
// Modbus pH Sensor Setting
// Change these if your sensor datasheet is different
// =========================
#define PH_SLAVE_ID                  1
#define PH_BAUDRATE               9600
#define PH_REGISTER_ADDRESS      0x0000
#define PH_REGISTER_COUNT           1

// =========================
// Timing
// =========================
#define SENSOR_READ_INTERVAL_MS   2000
#define BLYNK_SEND_INTERVAL_MS    2000
#define SERIAL_PRINT_INTERVAL_MS  2000
#define WIFI_RETRY_INTERVAL_MS    5000

// =========================
// Blynk Virtual Pins
// =========================
#define VPIN_PH                    V0
#define VPIN_SOIL_PERCENT          V1
#define VPIN_PUMP_STATUS           V2
#define VPIN_PH_STATUS             V3
#define VPIN_SYSTEM_STATUS         V4
#define VPIN_MANUAL_PUMP           V5
#define VPIN_AUTO_MODE             V6
#define VPIN_SOIL_RAW              V7

// =========================
// Global Variables
// =========================
HardwareSerial RS485Serial(2);
BlynkTimer timer;

float g_phValue = -1.0f;
int g_soilRaw = 0;
int g_soilPercent = 0;

bool g_autoMode = true;
bool g_manualPumpCommand = false;
bool g_pumpState = false;

bool g_phValid = false;
bool g_wifiConnected = false;
bool g_blynkConnected = false;

unsigned long g_lastSensorReadMs = 0;
unsigned long g_lastBlynkSendMs = 0;
unsigned long g_lastSerialPrintMs = 0;
unsigned long g_lastWifiRetryMs = 0;

// =========================
// Function Prototypes
// =========================
uint16_t modbusCRC16(const uint8_t *buffer, uint16_t length);
void rs485BeginTransmit();
void rs485EndTransmit();
bool readPHRegister(float &phOut);
int readSoilRaw();
int convertSoilRawToPercent(int rawValue);
void updatePumpControl();
void setPump(bool state);
String getPHStatusText(float phValue, bool isValid);
String getSystemStatusText();
void sendDataToBlynk();
void printSerialReport();
void handleWiFiReconnect();
void readAllSensors();

// =========================
// Blynk Handlers
// =========================
BLYNK_CONNECTED() {
  g_blynkConnected = true;

  Blynk.syncVirtual(VPIN_MANUAL_PUMP);
  Blynk.syncVirtual(VPIN_AUTO_MODE);

  Blynk.virtualWrite(VPIN_SYSTEM_STATUS, "BLYNK CONNECTED");
}

BLYNK_WRITE(VPIN_MANUAL_PUMP) {
  int value = param.asInt();
  g_manualPumpCommand = (value == 1);

  if (!g_autoMode) {
    setPump(g_manualPumpCommand);
  }
}

BLYNK_WRITE(VPIN_AUTO_MODE) {
  int value = param.asInt();
  g_autoMode = (value == 1);

  if (!g_autoMode) {
    setPump(g_manualPumpCommand);
  }
}

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(RS485_DE_RE_PIN, OUTPUT);
  rs485EndTransmit();

  pinMode(RELAY_PUMP_PIN, OUTPUT);
  digitalWrite(RELAY_PUMP_PIN, RELAY_IDLE_STATE);

  pinMode(SOIL_SENSOR_PIN, INPUT);

  RS485Serial.begin(PH_BAUDRATE, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  WiFi.begin(ssid, pass);
  Blynk.config(BLYNK_AUTH_TOKEN);

  timer.setInterval(1000L, []() {
    if (WiFi.status() == WL_CONNECTED) {
      if (!Blynk.connected()) {
        Blynk.connect(1000);
      }
    }
  });

  Serial.println();
  Serial.println("==================================================");
  Serial.println("SYSTEM : ESP32 PH RS485 + SOIL + PUMP + BLYNK");
  Serial.println("STATUS : BOOTING");
  Serial.println("==================================================");
}

// =========================
// Main Loop
// =========================
void loop() {
  Blynk.run();
  timer.run();

  handleWiFiReconnect();

  unsigned long now = millis();

  if (now - g_lastSensorReadMs >= SENSOR_READ_INTERVAL_MS) {
    g_lastSensorReadMs = now;
    readAllSensors();
    updatePumpControl();
  }

  if (now - g_lastBlynkSendMs >= BLYNK_SEND_INTERVAL_MS) {
    g_lastBlynkSendMs = now;
    sendDataToBlynk();
  }

  if (now - g_lastSerialPrintMs >= SERIAL_PRINT_INTERVAL_MS) {
    g_lastSerialPrintMs = now;
    printSerialReport();
  }
}

// =========================
// Sensor Read
// =========================
void readAllSensors() {
  g_soilRaw = readSoilRaw();
  g_soilPercent = convertSoilRawToPercent(g_soilRaw);

  float tempPH = -1.0f;
  g_phValid = readPHRegister(tempPH);

  if (g_phValid) {
    g_phValue = tempPH;
  }
}

// =========================
// Soil Read
// =========================
int readSoilRaw() {
  int raw = analogRead(SOIL_SENSOR_PIN);
  return raw;
}

int convertSoilRawToPercent(int rawValue) {
  int percent = map(rawValue, SOIL_RAW_DRY, SOIL_RAW_WET, 0, 100);

  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;

  return percent;
}

// =========================
// Pump Control
// =========================
void updatePumpControl() {
  if (!g_autoMode) {
    setPump(g_manualPumpCommand);
    return;
  }

  if (g_soilPercent <= SOIL_MOISTURE_LOW_PERCENT) {
    setPump(true);
  }
  else if (g_soilPercent >= SOIL_MOISTURE_HIGH_PERCENT) {
    setPump(false);
  }
}

void setPump(bool state) {
  g_pumpState = state;
  digitalWrite(RELAY_PUMP_PIN, g_pumpState ? RELAY_ACTIVE_STATE : RELAY_IDLE_STATE);
}

// =========================
// RS485 Direction Control
// =========================
void rs485BeginTransmit() {
  digitalWrite(RS485_DE_RE_PIN, HIGH);
  delayMicroseconds(300);
}

void rs485EndTransmit() {
  digitalWrite(RS485_DE_RE_PIN, LOW);
  delayMicroseconds(300);
}

// =========================
// Read pH via Modbus RTU
// Common assumption:
// - Function 0x03
// - 1 register
// - value returned as integer / 10
// Example: 68 => pH 6.8
// =========================
bool readPHRegister(float &phOut) {
  uint8_t request[8];
  request[0] = PH_SLAVE_ID;
  request[1] = 0x03;
  request[2] = highByte(PH_REGISTER_ADDRESS);
  request[3] = lowByte(PH_REGISTER_ADDRESS);
  request[4] = highByte(PH_REGISTER_COUNT);
  request[5] = lowByte(PH_REGISTER_COUNT);

  uint16_t crc = modbusCRC16(request, 6);
  request[6] = lowByte(crc);
  request[7] = highByte(crc);

  while (RS485Serial.available()) {
    RS485Serial.read();
  }

  rs485BeginTransmit();
  RS485Serial.write(request, 8);
  RS485Serial.flush();
  rs485EndTransmit();

  unsigned long startTime = millis();
  uint8_t response[16];
  int index = 0;

  while (millis() - startTime < 300) {
    while (RS485Serial.available()) {
      if (index < (int)sizeof(response)) {
        response[index++] = RS485Serial.read();
      } else {
        RS485Serial.read();
      }
    }

    if (index >= 7) {
      break;
    }
  }

  if (index < 7) {
    return false;
  }

  uint16_t responseCRC = (uint16_t)response[index - 1] << 8 | response[index - 2];
  uint16_t calculatedCRC = modbusCRC16(response, index - 2);

  if (responseCRC != calculatedCRC) {
    return false;
  }

  if (response[0] != PH_SLAVE_ID) {
    return false;
  }

  if (response[1] != 0x03) {
    return false;
  }

  if (response[2] != 0x02) {
    return false;
  }

  uint16_t rawPH = ((uint16_t)response[3] << 8) | response[4];
  phOut = rawPH / 10.0f;

  if (phOut < 0.0f || phOut > 14.0f) {
    return false;
  }

  return true;
}

// =========================
// CRC16 Modbus
// =========================
uint16_t modbusCRC16(const uint8_t *buffer, uint16_t length) {
  uint16_t crc = 0xFFFF;

  for (uint16_t pos = 0; pos < length; pos++) {
    crc ^= (uint16_t)buffer[pos];

    for (int i = 0; i < 8; i++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }

  return crc;
}

// =========================
// Blynk Send
// =========================
void sendDataToBlynk() {
  if (!Blynk.connected()) {
    return;
  }

  Blynk.virtualWrite(VPIN_SOIL_RAW, g_soilRaw);
  Blynk.virtualWrite(VPIN_SOIL_PERCENT, g_soilPercent);
  Blynk.virtualWrite(VPIN_PUMP_STATUS, g_pumpState ? 1 : 0);
  Blynk.virtualWrite(VPIN_PH_STATUS, getPHStatusText(g_phValue, g_phValid));
  Blynk.virtualWrite(VPIN_SYSTEM_STATUS, getSystemStatusText());

  if (g_phValid) {
    Blynk.virtualWrite(VPIN_PH, g_phValue);
  } else {
    Blynk.virtualWrite(VPIN_PH, 0);
  }
}

// =========================
// Status Text
// =========================
String getPHStatusText(float phValue, bool isValid) {
  if (!isValid) {
    return "PH SENSOR ERROR";
  }

  if (phValue < PH_LOW_LIMIT) {
    return "PH LOW";
  }

  if (phValue > PH_HIGH_LIMIT) {
    return "PH HIGH";
  }

  return "PH NORMAL";
}

String getSystemStatusText() {
  String text = "";

  if (WiFi.status() == WL_CONNECTED) {
    text += "WIFI OK | ";
  } else {
    text += "WIFI LOST | ";
  }

  if (Blynk.connected()) {
    text += "BLYNK OK | ";
  } else {
    text += "BLYNK LOST | ";
  }

  if (g_autoMode) {
    text += "AUTO MODE";
  } else {
    text += "MANUAL MODE";
  }

  return text;
}

// =========================
// Serial Report
// =========================
void printSerialReport() {
  Serial.println();
  Serial.println("==================================================");
  Serial.println("SYSTEM STATUS REPORT");
  Serial.println("--------------------------------------------------");
  Serial.print("WIFI STATUS   : ");
  Serial.println(WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED");

  Serial.print("BLYNK STATUS  : ");
  Serial.println(Blynk.connected() ? "CONNECTED" : "DISCONNECTED");

  Serial.print("AUTO MODE     : ");
  Serial.println(g_autoMode ? "ON" : "OFF");

  Serial.print("PUMP STATUS   : ");
  Serial.println(g_pumpState ? "ON" : "OFF");

  Serial.print("SOIL RAW      : ");
  Serial.println(g_soilRaw);

  Serial.print("SOIL PERCENT  : ");
  Serial.print(g_soilPercent);
  Serial.println(" %");

  Serial.print("PH VALID      : ");
  Serial.println(g_phValid ? "YES" : "NO");

  Serial.print("PH VALUE      : ");
  if (g_phValid) {
    Serial.println(g_phValue, 2);
  } else {
    Serial.println("READ ERROR");
  }

  Serial.print("PH STATUS     : ");
  Serial.println(getPHStatusText(g_phValue, g_phValid));

  Serial.println("==================================================");
}

// =========================
// WiFi Reconnect
// =========================
void handleWiFiReconnect() {
  unsigned long now = millis();

  if (WiFi.status() == WL_CONNECTED) {
    g_wifiConnected = true;
    return;
  }

  g_wifiConnected = false;

  if (now - g_lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS) {
    g_lastWifiRetryMs = now;

    Serial.println("WIFI : RECONNECTING...");
    WiFi.disconnect();
    WiFi.begin(ssid, pass);
  }
}
