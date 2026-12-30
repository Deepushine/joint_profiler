/*
  Bio-Kinematic Joint Profiler — ESP32 DevKit V1 firmware (current build)
  ------------------------------------------------------------------
  Sensors:
    - Flex sensor  -> GPIO34 (analog, via voltage divider)
    - sEMG module  -> GPIO35 (analog, dedicated module with onboard
                       rectification/envelope detection — its SIG
                       output is read directly, no extra rectification
                       needed in firmware)
    - MPU6050      -> I2C (GPIO21 SDA / GPIO22 SCL), tremor sensing

  sEMG module wiring (per its silkscreen: +VS / GND-VS / SIG / GND):
    +VS     -> ESP32 3.3V
    GND-VS  -> ESP32 GND   (tied to same ground — single-supply operation)
    GND     -> ESP32 GND
    SIG     -> ESP32 GPIO35

  No ADS1115, no OLED in this build.

  Libraries needed:
    - "WebSockets" by Markus Sattler
    - "ArduinoJson"
    - "Adafruit MPU6050" + "Adafruit Unified Sensor"
*/

#include <WiFi.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------- WiFi credentials ----------
const char* WIFI_SSID     = "vivo X300";
const char* WIFI_PASSWORD = "Deepusir";

// ---------- I2C pins (ESP32 defaults) ----------
const int I2C_SDA = 21;
const int I2C_SCL = 22;

// ---------- Analog pins (ESP32 ADC1 only — ADC2 conflicts with WiFi) ----------
const int FLEX_PIN = 34;   // ADC1_CH6
const int sEMG_PIN = 35;   // ADC1_CH7

Adafruit_MPU6050 mpu;
WebSocketsServer webSocket(81);   // ws://<esp32-ip>:81

// ---------- Signal processing ----------
float filteredFlex = 0;
const float alpha = 0.05;

// ---------- Thresholds — STARTING POINTS ONLY ----------
// The sEMG module already outputs a rectified/enveloped signal, so its
// baseline (muscle at rest) should sit LOW, not at mid-range. Watch raw
// Serial output with the muscle relaxed vs. actively flexed, and set
// MUSCLE_ACTIVE_THRESHOLD somewhere between those two observed values.
const int MUSCLE_ACTIVE_THRESHOLD = 400;
const int JOINT_BENT_THRESHOLD    = 2400;
const float TREMOR_THRESHOLD      = 3.0;   // m/s^2

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(I2C_SDA, I2C_SCL);

  // --- MPU6050 ---
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // --- WiFi ---
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP address: ");
  Serial.println(WiFi.localIP());

  // --- WebSocket server ---
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);
}

void onWebSocketEvent(uint8_t client, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) {
    Serial.printf("Dashboard client #%u connected\n", client);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("Dashboard client #%u disconnected\n", client);
  }
}

void loop() {
  webSocket.loop();

  // 1. Flex sensor — resistive divider, smoothed
  int rawFlexRaw = analogRead(FLEX_PIN);
  filteredFlex = (alpha * rawFlexRaw) + ((1.0 - alpha) * filteredFlex);

  // 2. sEMG — module already rectifies/envelopes the signal in hardware,
  //    so read it directly. No abs()/midpoint math here.
  int muscleSignal = analogRead(sEMG_PIN);

  // 3. MPU6050 tremor
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float tremorY = a.acceleration.y;

  // 4. Diagnostic logic
  bool muscleActive = (muscleSignal > MUSCLE_ACTIVE_THRESHOLD);
  bool jointBent     = (filteredFlex > JOINT_BENT_THRESHOLD);
  bool severeTremor  = (abs(tremorY) > TREMOR_THRESHOLD);

  int diagnosticState = 0;
  if (muscleActive && jointBent && severeTremor) {
    diagnosticState = 300; // CRITICAL
  } else if (muscleActive && jointBent && !severeTremor) {
    diagnosticState = 100; // HEALTHY
  } else if (!muscleActive && jointBent) {
    diagnosticState = 50;  // WARNING
  }

  // 5. Broadcast JSON frame (matches what the dashboard expects)
  StaticJsonDocument<200> doc;
  doc["muscle"] = muscleSignal;
  doc["flex"]   = filteredFlex;
  doc["tremor"] = tremorY;
  doc["status"] = diagnosticState;

  char buffer[200];
  size_t n = serializeJson(doc, buffer);
  webSocket.broadcastTXT(buffer, n);

  delay(10);
}
