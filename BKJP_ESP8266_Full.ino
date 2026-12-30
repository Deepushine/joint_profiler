/*
  Bio-Kinematic Joint Profiler — ESP8266 firmware (with OLED)
  ------------------------------------------------------------------
  Full sensor stack: ADS1115 (flex sensor + sEMG module),
  MPU6050 (tremor/orientation), SSD1306 OLED (status display),
  all sharing one I2C bus (D1=SCL, D2=SDA).

  Streams JSON over WebSocket:
    {"muscle":.., "flex":.., "tremor":.., "status":..}

  Libraries needed (Arduino IDE > Tools > Manage Libraries):
    - "WebSockets" by Markus Sattler
    - "ArduinoJson" by Benoit Blanchon
    - "Adafruit ADS1X15"
    - "Adafruit MPU6050" + "Adafruit Unified Sensor"
    - "Adafruit SSD1306" + "Adafruit GFX Library"

  Wiring (see Master Wiring List doc for full detail):
    ESP8266 3V3 -> ADS1115 VDD, MPU6050 VCC, OLED VCC, sEMG VCC, flex divider top
    ESP8266 GND -> ADS1115 GND, MPU6050 GND, OLED GND, sEMG GND, flex divider resistor
    ESP8266 D2 (GPIO4) -> ADS1115 SDA, MPU6050 SDA, OLED SDA
    ESP8266 D1 (GPIO5) -> ADS1115 SCL, MPU6050 SCL, OLED SCL
    ADS1115 A0 -> flex sensor divider junction
    ADS1115 A1 -> sEMG module OUT/SIG
*/

#include <ESP8266WiFi.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- WiFi credentials ----------
const char* WIFI_SSID     = "YOUR_WIFI_NAME";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// ---------- I2C pins ----------
const int I2C_SDA = 4;  // GPIO4 / "D2"
const int I2C_SCL = 5;  // GPIO5 / "D1"

// ---------- OLED settings ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32   // change to 64 if you have the taller 128x64 display
#define OLED_ADDR 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

Adafruit_ADS1115 ads;
Adafruit_MPU6050 mpu;
WebSocketsServer webSocket(81);

// ---------- Signal processing ----------
float filteredFlex = 0;
const float alpha = 0.05;

// ---------- Thresholds (tune once you see real sensor values) ----------
const int MUSCLE_ACTIVE_THRESHOLD = 1600;
const int JOINT_BENT_THRESHOLD    = 6500;
const float TREMOR_THRESHOLD      = 3.0;

// ---------- OLED refresh throttling (don't redraw every 10ms loop) ----------
unsigned long lastOledUpdate = 0;
const unsigned long OLED_INTERVAL = 250; // update display 4x/sec

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(I2C_SDA, I2C_SCL);

  // --- OLED ---
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("Failed to find SSD1306 OLED");
    // don't halt — OLED is nice-to-have, not critical to keep running
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("BKJP booting...");
  display.display();

  // --- ADS1115 ---
  if (!ads.begin()) {
    Serial.println("Failed to find ADS1115 chip");
    showOledError("ADS1115 not found");
    while (1) delay(10);
  }

  // --- MPU6050 ---
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    showOledError("MPU6050 not found");
    while (1) delay(10);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // --- WiFi ---
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("Connecting WiFi...");
  display.display();

  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. IP address: ");
  Serial.println(WiFi.localIP());

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("WiFi connected:");
  display.println(WiFi.localIP().toString());
  display.display();
  delay(2000); // leave IP on screen briefly before switching to live readings

  // --- WebSocket server ---
  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);
}

void showOledError(const char* msg) {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("ERROR:");
  display.println(msg);
  display.display();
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

  // 1. Flex sensor via ADS1115 channel A0
  int16_t rawFlexRaw = ads.readADC_SingleEnded(0);
  filteredFlex = (alpha * rawFlexRaw) + ((1.0 - alpha) * filteredFlex);

  // 2. sEMG module via ADS1115 channel A1
  int16_t rawMuscleVoltage = ads.readADC_SingleEnded(1);
  int rectifiedMuscle = abs(rawMuscleVoltage - 13200); // recalibrate midpoint once tested

  // 3. MPU6050 tremor
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float tremorY = a.acceleration.y;

  // 4. Diagnostic logic
  bool muscleActive = (rectifiedMuscle > MUSCLE_ACTIVE_THRESHOLD);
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

  // 5. Broadcast JSON frame to dashboard
  StaticJsonDocument<200> doc;
  doc["muscle"] = rectifiedMuscle;
  doc["flex"]   = filteredFlex;
  doc["tremor"] = tremorY;
  doc["status"] = diagnosticState;

  char buffer[200];
  size_t n = serializeJson(doc, buffer);
  webSocket.broadcastTXT(buffer, n);

  // 6. Update OLED (throttled — not every loop cycle)
  unsigned long now = millis();
  if (now - lastOledUpdate >= OLED_INTERVAL) {
    lastOledUpdate = now;
    display.clearDisplay();
    display.setCursor(0, 0);
    display.print("M:"); display.print(rectifiedMuscle);
    display.print(" F:"); display.println((int)filteredFlex);
    display.print("Tremor:"); display.println(tremorY, 1);
    display.print("Status:");
    if (diagnosticState == 300)      display.println("CRITICAL");
    else if (diagnosticState == 100) display.println("HEALTHY");
    else if (diagnosticState == 50)  display.println("WARNING");
    else                             display.println("Resting");
    display.display();
  }

  delay(10); // ~100Hz target
}
