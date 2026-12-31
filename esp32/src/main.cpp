#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <cmath>
#include "time.h"

// ================= 1. CẤU HÌNH WI-FI & MQTT BROKER =================
const char* ssid        = "Redmi Note 13";
const char* password    = "huy240108";
const char* mqtt_server = "10.216.73.68"; // IP LAN của Pi 4
const int   mqtt_port   = 1883;
const char* mqtt_topic  = "iot/vehicle_01/telemetry";
const char* topic_ack   = "iot/vehicle_01/ack";
const char* device_id   = "vehicle_01";

// ================= 2. CẤU HÌNH NTP (UTC) ===========================
const char* ntpServer          = "pool.ntp.org";
const long  gmtOffset_sec      = 0;
const int   daylightOffset_sec = 0;

// ================= 3. CẤU HÌNH PHẦN CỨNG ===========================
#define DHT_PIN     4       // Chân DATA cảm biến DHT11
#define DHT_TYPE    DHT11
#define VOLT_PIN    34      // Chân ADC1 (GPIO 34) nối điểm giữa cầu phân áp

// Thông số cầu phân áp: R1 = 68k, R2 = 10k
const float R1 = 68000.0;
const float R2 = 10000.0;
const float DIVIDER_RATIO = (R1 + R2) / R2; // = 7.8

// Hiệu chuẩn hồi quy tuyến tính
const bool  USE_CALIBRATION = false;
const float CAL_A = 1.000;
const float CAL_B = 0.000;

// ================= KHỞI TẠO ĐỐI TƯỢNG ============================
DHT dht(DHT_PIN, DHT_TYPE);
LiquidCrystal_I2C lcd(0x27, 16, 2); // Đổi thành 0x3F nếu LCD dùng 0x3F
WiFiClient espClient;
PubSubClient client(espClient);

// ================= BIẾN ĐỊNH DANH & ĐỊNH THỜI ====================
uint32_t boot_id = 0;
uint32_t seq = 0;
unsigned long lastPublishMs = 0;

// Biến Exponential Backoff (1s -> 2s -> 4s -> 8s -> 16s -> max 30s)
unsigned long lastReconnectAttempt = 0;
unsigned long backoffMs = 1000;
uint32_t reconnectCount = 0;
unsigned long lastWifiRetryMs = 0;
bool ntpConfigured = false;

// Biến đo RTT qua iot/vehicle_01/ack
unsigned long t_send_us = 0;
uint32_t waiting_seq = 0;
bool is_waiting_ack = false;
float last_rtt_ms = -1.0;

// ================= HÀM ĐỌC ĐIỆN ÁP (LỌC NHIỄU 32 MẪU) ============
float readVoltage() {
  const int SAMPLES = 32;
  uint32_t sum_mv = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum_mv += analogReadMilliVolts(VOLT_PIN);
    delayMicroseconds(200);
  }
  float v_adc = (sum_mv / (float)SAMPLES) / 1000.0;
  float v_in  = v_adc * DIVIDER_RATIO;
  if (USE_CALIBRATION) {
    v_in = CAL_A * v_in + CAL_B;
  }
  return v_in;
}

// ================= HÀM LẤY GIỜ UTC ===============================
String getUTCTimeString() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo, 10)) {
    return "1970-01-01T00:00:00Z";
  }
  char buf[25];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &timeinfo);
  return String(buf);
}

// ================= CALLBACK NHẬN ACK TỪ PI 4 =====================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, topic_ack) == 0) {
    String msg = "";
    msg.reserve(length);
    for (unsigned int i = 0; i < length; i++) {
      msg += (char)payload[i];
    }

    uint32_t ack_seq = 0;
    int idx = msg.indexOf("\"seq\":");
    if (idx != -1) {
      ack_seq = (uint32_t)msg.substring(idx + 6).toInt();
    } else {
      ack_seq = (uint32_t)msg.toInt();
    }

    if (is_waiting_ack && ack_seq == waiting_seq) {
      unsigned long rtt_us = micros() - t_send_us;
      last_rtt_ms = rtt_us / 1000.0;
      is_waiting_ack = false;
      Serial.printf("[ACK OK] seq=%lu | RTT = %.2f ms\n",
              (unsigned long)ack_seq, last_rtt_ms);
    }
  }
}

// ================= KẾT NỐI WI-FI =================================
void setupWiFi() {
  lcd.setCursor(0, 0);
  lcd.print("Ket noi Wi-Fi... ");
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);

  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) {
    delay(500);
    Serial.print(".");
    retry++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[WiFi] OK! IP ESP32: " + WiFi.localIP().toString());
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    ntpConfigured = true;
  } else {
    Serial.println("\n[WiFi] Chua ket noi duoc, se thu lai trong loop.");
  }
}

// ================= RECONNECT MQTT KHÔNG CHẶN =====================
bool tryReconnectMQTT() {
  String clientId = String(device_id) + "_" + String(boot_id);
  Serial.printf("[MQTT] Ket noi toi %s:%d (backoff=%lu ms)...\n",
                mqtt_server, mqtt_port, backoffMs);

  if (client.connect(clientId.c_str())) {
    Serial.println("[MQTT] Thanh cong!");
    client.subscribe(topic_ack);
    backoffMs = 1000;
    return true;
  } else {
    Serial.printf("[MQTT] That bai, state=%d\n", client.state());
    backoffMs = min(backoffMs * 2, 30000UL);
    return false;
  }
}

// ================= SETUP =========================================
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  dht.begin();
  lcd.init();
  lcd.backlight();

  analogReadResolution(12);
  analogSetPinAttenuation(VOLT_PIN, ADC_11db);

  randomSeed(esp_random());
  boot_id = (uint32_t)random(100000, 999999);

  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(mqttCallback);
  client.setKeepAlive(15);

  setupWiFi();
  lcd.clear();
}

// ================= LOOP ==========================================
void loop() {
  unsigned long now = millis();

  // 0. Tự reconnect Wi-Fi không chặn nếu mất mạng
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifiRetryMs >= 5000) {
      lastWifiRetryMs = now;
      Serial.println("[WiFi] Dang thu ket noi lai...");
      WiFi.disconnect();
      WiFi.begin(ssid, password);
    }
  } else if (!ntpConfigured) {
    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    ntpConfigured = true;
  }

  // 1. Duy trì kết nối MQTT không chặn
  if (WiFi.status() == WL_CONNECTED) {
    if (!client.connected()) {
      if (now - lastReconnectAttempt >= backoffMs) {
        lastReconnectAttempt = now;
        reconnectCount++;
        if (tryReconnectMQTT()) {
          lastReconnectAttempt = 0;
        }
      }
    } else {
      client.loop();
    }
  }

  // 2. Đọc cảm biến & gửi bản tin mỗi 1 giây
  if (now - lastPublishMs >= 1000) {
    lastPublishMs = now;
    seq++;

    float voltage = readVoltage();
    float temp    = dht.readTemperature();
    float hum     = dht.readHumidity();
    long  rssi    = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
    String utc    = getUTCTimeString();

    int sensor_err = 0;
    if (std::isnan(temp)) {
      sensor_err |= 1;
      temp = -127.0f;
    }
    if (std::isnan(hum)) {
      sensor_err |= 2;
      hum = -1.0f;
    }

    // Hiển thị LCD (đệm khoảng trắng để xóa ký tự cũ)
    lcd.setCursor(0, 0);
    if (sensor_err == 0) {
      lcd.printf("T:%.1fC V:%.2fV  ", temp, voltage);
    } else {
      lcd.printf("T:ERR   V:%.2fV  ", voltage);
    }

    lcd.setCursor(0, 1);
    if (client.connected()) {
      lcd.printf("OK  R:%lddBm   ", rssi);
    } else {
      lcd.printf("ERR R:%lddBm   ", rssi);
    }

    // Đóng gói JSON (kèm device_id)
    char payload[384];
    int n = snprintf(
        payload, sizeof(payload),
        R"({"device_id":"%s","boot_id":%lu,"seq":%lu,"utc":"%s","voltage":%.3f,"temp":%.1f,"hum":%.1f,"err":%d,"rssi":%ld,"reconn":%lu,"rtt_ms":%.2f})",
        device_id,
        (unsigned long)boot_id,
        (unsigned long)seq,
        utc.c_str(),
        voltage,
        temp,
        hum,
        sensor_err,
        rssi,
        (unsigned long)reconnectCount,
        last_rtt_ms);

    if (n < 0 || n >= (int)sizeof(payload)) {
      Serial.println("[JSON WARN] Payload bi cat hoac loi dinh dang!");
    }

    if (client.connected()) {
      waiting_seq = seq;
      is_waiting_ack = true;
      t_send_us = micros();
      if (client.publish(mqtt_topic, payload)) {
        Serial.printf("[PUB OK] %s\n", payload);
      } else {
        is_waiting_ack = false;
        Serial.printf("[PUB FAIL] state=%d | %s\n", client.state(), payload);
      }
    } else {
      Serial.printf("[OFFLINE] %s\n", payload);
    }
  }
}