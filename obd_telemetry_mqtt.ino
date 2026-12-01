
#include "BluetoothSerial.h"
#include <WiFi.h>
#include <PubSubClient.h>

// ---------- НАЛАШТУВАННЯ ----------
uint8_t ELM_MAC[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
const char *BT_PIN   = "1234";
const char *BT_NAME  = "ESP32_OBD";

const char *WIFI_SSID = "Kurs";          // точка доступу 
const char *WIFI_PASS = "12345678";
const char *MQTT_HOST = "10.108.8.8";      // IP ноутбука
const uint16_t MQTT_PORT = 1883;
const char *MQTT_TOPIC = "car/telemetry";

const uint32_t POLL_MS = 1000;
const int MAX_FAILS    = 5;
// -----------------------------------

BluetoothSerial SerialBT;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

int failCount = 0;
uint32_t lastPoll = 0;
uint32_t lastMqttTry = 0;

String sendCmd(const String &cmd, uint32_t timeout = 1000) {
  while (SerialBT.available()) SerialBT.read();
  SerialBT.print(cmd + "\r");
  String resp = "";
  uint32_t t = millis();
  while (millis() - t < timeout) {
    while (SerialBT.available()) {
      char c = SerialBT.read();
      if (c == '>') { resp.toUpperCase(); return resp; }
      if (c != ' ' && c != '\r' && c != '\n') resp += c;
    }
    delay(2);
  }
  resp.toUpperCase();
  return resp;
}



bool connectBT() {
  Serial.println("[BT] Підключення до ELM327...");
  SerialBT.disconnect();
  delay(300);
  bool ok = SerialBT.connect(ELM_MAC);
  Serial.println(ok ? "[BT] З'єднано" : "[BT] Не вдалося підключитись");
  return ok;
}

bool initELM() {
  Serial.println("[ELM] Ініціалізація...");
  String r = sendCmd("ATZ", 3000);
  Serial.println("  ATZ  -> " + r);
  if (r.length() == 0) return false;
  sendCmd("ATE0"); sendCmd("ATL0"); sendCmd("ATS0"); sendCmd("ATH0"); sendCmd("ATSP0");
  r = sendCmd("0100", 10000);
  Serial.println("  0100 -> " + r);
  if (r.indexOf("4100") < 0) {
    Serial.println("[ELM] Авто не відповідає (запалювання увімкнене?)");
    return false;
  }
  Serial.println("[ELM] Готово");
  return true;
}

bool queryPID(uint8_t pid, int nBytes, int &A, int &B) {
  char cmd[8], hdr[8];
  snprintf(cmd, sizeof(cmd), "01%02X", pid);
  snprintf(hdr, sizeof(hdr), "41%02X", pid);
  String r = sendCmd(cmd, 2000);
  int idx = r.indexOf(hdr);
  if (idx < 0) return false;
  String data = r.substring(idx + 4);
  if (data.length() < (unsigned)(nBytes * 2)) return false;
  A = strtol(data.substring(0, 2).c_str(), NULL, 16);
  B = (nBytes > 1) ? strtol(data.substring(2, 4).c_str(), NULL, 16) : 0;
  return true;
}

void connectWiFi() {
  Serial.printf("[WiFi] Підключення до %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("\n[WiFi] OK, IP: %s\n", WiFi.localIP().toString().c_str());
  else
    Serial.println("\n[WiFi] Не вдалося (спробуємо пізніше автоматично)");
}

void handleMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!mqtt.connected()) {
    if (millis() - lastMqttTry < 5000) return;
    lastMqttTry = millis();
    Serial.println("[MQTT] Підключення...");
    if (mqtt.connect("esp32-obd")) Serial.println("[MQTT] OK");
    else Serial.printf("[MQTT] Помилка, код %d\n", mqtt.state());
    return;
  }
  mqtt.loop();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== OBD2 телеметрія (ESP32 + ELM327 + MQTT) ===");

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  SerialBT.setPin(BT_PIN, strlen(BT_PIN));
#else
  SerialBT.setPin(BT_PIN);
#endif

  if (!SerialBT.begin(BT_NAME, true)) {
    Serial.println("[BT] Помилка запуску Bluetooth");
    while (true) delay(1000);
  }

  while (!(connectBT() && initELM())) {
    Serial.println("Повтор через 3 с...\n");
    delay(3000);
  }

  connectWiFi();                       // Wi-Fi вмикаємо після Bluetooth
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
}

void loop() {
  handleMQTT();

  if (millis() - lastPoll < POLL_MS) return;
  lastPoll = millis();

  if (!SerialBT.connected() || failCount >= MAX_FAILS) {
    Serial.println("[!] Втрата зв'язку з ELM, перепідключення...");
    failCount = 0;
    while (!(connectBT() && initELM())) {
      Serial.println("Повтор через 3 с...\n");
      delay(3000);
    }
    return;
  }

  int A, B, okCount = 0;
  String json = "{";

  if (queryPID(0x0C, 2, A, B)) { json += "\"rpm\":" + String((A * 256 + B) / 4.0, 0) + ","; okCount++; }
  if (queryPID(0x0D, 1, A, B)) { json += "\"speed\":" + String(A) + ","; okCount++; }
  if (queryPID(0x05, 1, A, B)) { json += "\"coolant\":" + String(A - 40) + ","; okCount++; }
  if (queryPID(0x04, 1, A, B)) { json += "\"load\":" + String(A * 100.0 / 255, 1) + ","; okCount++; }

  static int baroKpa = -1, baroTries = 0;
  if (baroKpa < 0 && baroTries < 3) {
    baroTries++;
    if (queryPID(0x33, 1, A, B)) baroKpa = A;
  }
  if (queryPID(0x0B, 1, A, B)) {
    float boost = (A - (baroKpa > 0 ? baroKpa : 101)) / 100.0;
    json += "\"map_kpa\":" + String(A) + ",\"boost\":" + String(boost, 2) + ",";
    okCount++;
  }

  failCount = (okCount == 0) ? failCount + 1 : 0;

  if (json.endsWith(",")) json.remove(json.length() - 1);
  json += "}";

  Serial.println(json);
  if (okCount > 0 && mqtt.connected()) mqtt.publish(MQTT_TOPIC, json.c_str());
}


