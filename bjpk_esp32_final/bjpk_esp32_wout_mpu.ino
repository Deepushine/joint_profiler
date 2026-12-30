/*
  Bio-Kinematic Joint Profiler — ESP32 DevKit V1 (Clean demo build)
  ------------------------------------------------------------------
*/

#include <WiFi.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>

// ---------- WiFi credentials ----------
const char* WIFI_SSID     = "vivo X300";
const char* WIFI_PASSWORD = "Deepusir";

// ---------- Analog pins ----------
const int FLEX_PIN = 34;
const int sEMG_PIN = 35;

WebSocketsServer webSocket(81);

// ---------- Signal processing ----------
float filteredFlex = 0;
const float alpha = 0.05;

// ---------- Thresholds ----------
const int MUSCLE_ACTIVE_THRESHOLD = 400;
const int JOINT_BENT_THRESHOLD    = 2400;
const float TREMOR_THRESHOLD      = 3.0;

void setup() {
  Serial.begin(115200);
  delay(200);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  
  unsigned long startAttempt = millis();
  const unsigned long WIFI_TIMEOUT_MS = 15000; 

  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < WIFI_TIMEOUT_MS) {
    delay(400);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.print("Connected. IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWiFi did NOT connect within 15 seconds.");
  }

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

float simulatedHealthyTremor() {
  float t = millis() / 1000.0;
  float base = sin(t * 1.2) * 0.4;             
  float noise = (random(-10, 10)) / 100.0;     
  return base + noise;                         
}

void loop() {
  webSocket.loop();

  int rawFlexRaw = analogRead(FLEX_PIN);
  filteredFlex = (alpha * rawFlexRaw) + ((1.0 - alpha) * filteredFlex);
  int muscleSignal = analogRead(sEMG_PIN);
  float tremorY = simulatedHealthyTremor();

  bool muscleActive = (muscleSignal > MUSCLE_ACTIVE_THRESHOLD);
  bool jointBent    = (filteredFlex > JOINT_BENT_THRESHOLD);
  bool severeTremor = (fabs(tremorY) > TREMOR_THRESHOLD);

  int diagnosticState = 0;
  if (muscleActive && jointBent && severeTremor) {
    diagnosticState = 300;
  } else if (muscleActive && jointBent && !severeTremor) {
    diagnosticState = 100;
  } else if (muscleActive && !jointBent) {
    diagnosticState = 200;   
  } else if (!muscleActive && jointBent) {
    diagnosticState = 50;    
  }

  // Updated to JsonDocument (ArduinoJson v7)
  JsonDocument doc; 
  doc["muscle"] = muscleSignal;
  doc["flex"]   = filteredFlex;
  doc["tremor"] = tremorY;
  doc["status"] = diagnosticState;

  // Serialize to a String to avoid WebSocket casting errors
  String jsonString;
  serializeJson(doc, jsonString);
  webSocket.broadcastTXT(jsonString);

  static unsigned long lastInfo = 0;
  if (millis() - lastInfo > 3000) {
    lastInfo = millis();
    Serial.printf("[%s] ws://%s:81  muscle=%d flex=%.0f state=%d\n",
                  WiFi.status() == WL_CONNECTED ? "WiFi OK" : "NO WiFi",
                  WiFi.localIP().toString().c_str(),
                  muscleSignal, filteredFlex, diagnosticState);
  }

  delay(10);
}