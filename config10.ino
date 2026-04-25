#define TINY_GSM_MODEM_SIM7600

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <ModbusMaster.h>
#include <DNSServer.h>

// ================== PINS & HARDWARE ==================
#define SerialAT Serial2
#define MODEM_RX 27
#define MODEM_TX 26
#define MODEM_RST 25

#define MAX485_DE 4
#define MODBUS_SERIAL Serial1
#define RXD2 17
#define TXD2 16
#define RELAY_ALARM 12
#define SETUP_BUTTON 0 

// ================== SYSTEM LIMITS ==================
#define MAX_SLAVES 15  
#define ERR_LEN 16

// ================== OBJECTS ==================
TinyGsm modem(SerialAT);
TinyGsmClient gsmClient(modem);
WiFiClient wifiClient;
PubSubClient mqtt;
ModbusMaster node;
Preferences prefs;
WebServer server(80);
const byte DNS_PORT = 53;
DNSServer dnsServer;

// ================== CONFIG VARIABLES ==================
String conf_ssid = "";
String conf_pass = "";
String conf_apn = "";
String conf_mqtt_server = "";
int conf_mqtt_port = 1883;
bool wifi_ok = false;     
bool gsm_ok = false;
bool network_ok = false;
bool mqtt_ok = false;
volatile bool alarm_sensor = false;
volatile bool alarm_network = false;
volatile bool alarm_mqtt = false;

const char* TOPIC_DATA = "factory/device01/data";
const char* TOPIC_CONFIG = "factory/device01/config";
const char* TOPIC_ALARM = "factory/device01/alarm";

// ================== MODBUS STRUCT  ==================
struct ModbusConfig {
  uint8_t id;
  uint16_t reg;
  uint8_t type;
  float alarmVal;    
  float minVal;
  float maxVal;
  char err[ERR_LEN]; 
};

ModbusConfig mySlaves[MAX_SLAVES];
uint8_t totalSlaves = 0;

float modbusData[MAX_SLAVES]; 
bool alarmState[MAX_SLAVES];
bool lastAlarmState[MAX_SLAVES];

bool setup_mode = false;
SemaphoreHandle_t dataMutex;
SemaphoreHandle_t alarmMutex;

// ================== RS485 ==================
void preTransmission() { digitalWrite(MAX485_DE, 1); }
void postTransmission() { digitalWrite(MAX485_DE, 0); }

// ================== ALARM BUZZER ==================
void taskBuzzer(void *pvParameters){
  while (1) {
    bool sensor, net, mqtt_err;

    xSemaphoreTake(alarmMutex, portMAX_DELAY);
    sensor = alarm_sensor;
    net = alarm_network;
    mqtt_err = alarm_mqtt;
    xSemaphoreGive(alarmMutex);

    if (sensor) {
      digitalWrite(RELAY_ALARM, LOW);
      vTaskDelay(pdMS_TO_TICKS(1000));
      digitalWrite(RELAY_ALARM, HIGH);
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
    else if (net || mqtt_err) {
      digitalWrite(RELAY_ALARM, LOW);
      vTaskDelay(pdMS_TO_TICKS(300));
      digitalWrite(RELAY_ALARM, HIGH);
      vTaskDelay(pdMS_TO_TICKS(3000));
    }
    else {
      digitalWrite(RELAY_ALARM, HIGH);
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  }
}

// ================== NVS & CONFIG LOGIC ==================
void updateConfigFromJSON(const char* jsonStr) {
  StaticJsonDocument<4096> doc; 
  DeserializationError error = deserializeJson(doc, jsonStr);

  if (error) {
    Serial.printf("[JSON] Lỗi Parse: %s\n", error.c_str());
    return;
  }

  JsonArray slaves = doc["slaves"];
  if (slaves.isNull()) return;

  totalSlaves = slaves.size();
  if (totalSlaves > MAX_SLAVES) totalSlaves = MAX_SLAVES;

  for (int i = 0; i < totalSlaves; i++) {
    mySlaves[i].id = slaves[i]["id"];
    mySlaves[i].reg = slaves[i]["reg"];
    mySlaves[i].type = slaves[i]["type"];
    mySlaves[i].minVal = slaves[i]["min"].as<float>();
    mySlaves[i].maxVal = slaves[i]["max"].as<float>();
    
    const char* tempErr = slaves[i]["err"];
    strlcpy(mySlaves[i].err, tempErr ? tempErr : "ERR", sizeof(mySlaves[i].err));        
    Serial.printf("Config: ID %d, Min %.1f, Max %.1f, Err: %s\n", 
                      mySlaves[i].id, mySlaves[i].minVal, mySlaves[i].maxVal, mySlaves[i].err);
  }

  prefs.begin("modbus_cfg", false);
  prefs.putString("slave_cfg", jsonStr);
  prefs.end();
}

void loadConfig() {
  prefs.begin("net_cfg", false);
  conf_ssid = prefs.getString("ssid", "");
  conf_pass = prefs.getString("pass", "");
  conf_apn = prefs.getString("apn", "m9-itelecom");
  conf_mqtt_server = prefs.getString("mqtt_srv", "broker.emqx.io");
  conf_mqtt_port = prefs.getInt("mqtt_port", 1883); 
  prefs.end();

  prefs.begin("modbus_cfg", false);
  String savedSlavesJSON = prefs.getString("slave_cfg", "");
  prefs.end();

  if (savedSlavesJSON.length() > 10) {
    updateConfigFromJSON(savedSlavesJSON.c_str());
  }
}

// ================== ALARM TASK ==================
void taskAlarm(void *pvParameters) {
  unsigned long last_send_time = 0;
  const uint32_t ALARM_INTERVAL = 5000; 
  bool last_anySensorAlarm = false; 

  while (1) {
    bool anySensorAlarm = false;
    char alarmList[512] = ""; 
    int offset = 0; 

    if (!setup_mode && totalSlaves > 0) {
      xSemaphoreTake(dataMutex, portMAX_DELAY);

      for (int i = 0; i < totalSlaves; i++) {
        float val = modbusData[i]; 
        bool currentItemAlarm = false;
        char alarmMsg[64] = ""; 

        // Kiểm tra lỗi mất kết nối
        if (val == -9999.0) {
          currentItemAlarm = true;
          snprintf(alarmMsg, sizeof(alarmMsg), "[ID%d:LOST] ", mySlaves[i].id);
        } 
        // Kiểm tra ngưỡng Cao/Thấp (Type 0)
        else if (mySlaves[i].type == 0) {
          if (val > mySlaves[i].maxVal) {
            currentItemAlarm = true;
            snprintf(alarmMsg, sizeof(alarmMsg), "[ID%d:HIGH_%s] ", mySlaves[i].id, mySlaves[i].err);
          } else if (val < mySlaves[i].minVal) {
            currentItemAlarm = true;
            snprintf(alarmMsg, sizeof(alarmMsg), "[ID%d:LOW_%s] ", mySlaves[i].id, mySlaves[i].err);
          }
        } 
        // Kiểm tra cảnh báo trạng thái (Type 1)
        else if (mySlaves[i].type == 1) {
          if (val < mySlaves[i].minVal) {
            currentItemAlarm = true;
            snprintf(alarmMsg, sizeof(alarmMsg), "[ID%d:%s] ", mySlaves[i].id, mySlaves[i].err);
          }
        }

        // Cập nhật mảng trạng thái
        alarmState[i] = currentItemAlarm;

        if (currentItemAlarm) {
          anySensorAlarm = true;
          if (offset + strlen(alarmMsg) < sizeof(alarmList)) {
            strcat(alarmList, alarmMsg); 
            offset += strlen(alarmMsg);
          }
        }
      } 
      xSemaphoreGive(dataMutex);
    }

    if (mqtt.connected()) {
      char publishPayload[600] = "";

      if (anySensorAlarm != last_anySensorAlarm) { 
        if (anySensorAlarm) {
          snprintf(publishPayload, sizeof(publishPayload), "START ALARM: %s", alarmList);
          mqtt.publish(TOPIC_ALARM, publishPayload);
        } else {
          mqtt.publish(TOPIC_ALARM, "NORMAL");
        }
      } 
    
      else if (anySensorAlarm && (millis() - last_send_time > ALARM_INTERVAL)) {
        snprintf(publishPayload, sizeof(publishPayload), "STILL ALARM: %s", alarmList);
        mqtt.publish(TOPIC_ALARM, publishPayload);
        last_send_time = millis();
      }
    }

    last_anySensorAlarm = anySensorAlarm;

    xSemaphoreTake(alarmMutex, portMAX_DELAY);
    alarm_sensor = anySensorAlarm;
    xSemaphoreGive(alarmMutex);

    vTaskDelay(pdMS_TO_TICKS(1000)); // aba abaaaaaa
  } 
}

// ================== WEBSERVER HTML ==================
const char* htmlForm = R"rawliteral(
<!DOCTYPE html><html><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ESP32 Config</title>
<style>
  * { box-sizing: border-box; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
  body { margin: 0; background: #f2f4f7; display: flex; justify-content: center; align-items: center; height: 100vh; }
  .container { width: 100%; max-width: 400px; padding: 20px; }
  .card { background: #fff; border-radius: 16px; padding: 24px; box-shadow: 0 4px 20px rgba(0,0,0,0.08); }
  h2 { text-align: center; margin-bottom: 20px; font-size: 22px; font-weight: 600; color: #333; }
  #status { text-align: center; font-size: 14px; margin-bottom: 15px; padding: 10px; border-radius: 8px; background: #eef2ff; color: #4f46e5; }
  label { font-size: 13px; color: #555; margin-top: 10px; display: block; }
  input, select { width: 100%; height: 45px; margin-top: 6px; margin-bottom: 10px; padding: 0 12px; border-radius: 10px; border: 1px solid #ddd; font-size: 14px; outline: none; transition: 0.2s; }
  input:focus, select:focus { border-color: #4f46e5; }
  .btn { width: 100%; height: 48px; border: none; border-radius: 12px; background: #4f46e5; color: white; font-size: 15px; font-weight: 500; cursor: pointer; margin-top: 10px; }
  .btn:active { transform: scale(0.98); }
  #wifi-list { display: none; max-height: 140px; overflow-y: auto; border-radius: 10px; background: #f9fafb; border: 1px solid #eee; margin-bottom: 10px; }
  .ssid-item { padding: 10px; font-size: 14px; border-bottom: 1px solid #eee; cursor: pointer; }
  .ssid-item:hover { background: #eef2ff; }
</style>
</head>
<body>
<div class="container"><div class="card">
  <h2>ESP32 Config</h2>
  <div id="status">Ready</div>
  <form action="/save" onsubmit="setStatus('Saving...')">
    <label>WiFi</label>
    <input type="text" id="ssid" name="ssid" placeholder="Tap to scan WiFi" onclick="scanWifi()" required>
    <div id="wifi-list"></div>
    <label>Password</label>
    <input type="password" name="pass" placeholder="Enter password">
    <label>APN</label>
    <select name="apn">
      <option value="m9-itelecom">iTel</option>
      <option value="v-internet">Viettel</option>
      <option value="m-wap">Mobifone</option>
      <option value="m3-world">Vinaphone</option>
    </select>
    <label>MQTT Server</label>
    <input type="text" name="mqtt_srv" value="broker.emqx.io">
    <label>MQTT Port</label>
    <select name="mqtt_port">
      <option value="1883">1883</option>
      <option value="8883">8883</option>
    </select>
    <button class="btn">Save</button>
  </form>
</div></div>
<script>
function setStatus(text) { document.getElementById('status').innerText = text; }
function scanWifi() {
  setStatus('Scanning...');
  let list = document.getElementById('wifi-list');
  list.style.display = 'block'; list.innerHTML = 'Loading...';
  fetch('/scan').then(res => res.json()).then(data => {
    data.sort((a, b) => b.rssi - a.rssi);
    list.innerHTML = '';
    data.forEach(item => {
      let div = document.createElement('div');
      div.className = 'ssid-item';
      div.innerHTML = item.ssid + ' (' + item.rssi + 'dBm)';
      div.onclick = () => { document.getElementById('ssid').value = item.ssid; list.style.display = 'none'; setStatus('Selected: ' + item.ssid); };
      list.appendChild(div);
    });
    setStatus('Scan done');
  }).catch(() => setStatus('Scan error'));
}
</script>
</body></html>
)rawliteral";

// ================== WEB TASKS ==================
void taskWebServer(void *pvParameters) {
  while (!setup_mode) vTaskDelay(pdMS_TO_TICKS(1000));

  WiFi.mode(WIFI_AP);
  WiFi.softAP("ESP32_Setup", "");
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  server.on("/", HTTP_GET, []() { server.send(200, "text/html", htmlForm); });
  server.on("/scan", HTTP_GET, []() {
    int n = WiFi.scanNetworks();
    String json = "[";
    for (int i = 0; i < n; ++i) {
      json += "{\"ssid\":\"" + WiFi.SSID(i) + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
      if (i < n - 1) json += ",";
    }
    json += "]";
    server.send(200, "application/json", json);
  });

  server.on("/save", HTTP_GET, []() {
    prefs.begin("net_cfg", false);
    if(server.hasArg("ssid")) prefs.putString("ssid", server.arg("ssid"));
    if(server.hasArg("pass")) prefs.putString("pass", server.arg("pass"));
    if(server.hasArg("apn"))  prefs.putString("apn", server.arg("apn"));
    if(server.hasArg("mqtt_srv")) prefs.putString("mqtt_srv", server.arg("mqtt_srv"));
    if(server.hasArg("mqtt_port")) prefs.putInt("mqtt_port", server.arg("mqtt_port").toInt());
    prefs.end();

    server.send(200, "text/html", "<h2>Saved! System is restarting...</h2>");
    delay(2000);
    ESP.restart();
  });

  server.onNotFound([]() {
    server.sendHeader("Location", "/", true);
    server.send(302, "text/plain", "");
  });

  server.begin();
  Serial.println("[WEB] Server & DNS Started.");

  while (1) {
    dnsServer.processNextRequest(); 
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ================== BUTTON TASK ==================
void taskButton(void *pvParameters) {
  pinMode(SETUP_BUTTON, INPUT_PULLUP);
  uint32_t pressTime = 0;
  bool pressing = false;

  while (1) {
    if (digitalRead(SETUP_BUTTON) == LOW) {
      if (!pressing) { pressTime = millis(); pressing = true; }
      if (pressing && (millis() - pressTime > 5000) && !setup_mode) {
        prefs.begin("net_cfg", false);
        prefs.clear(); 
        prefs.end();
        Serial.println("\n[SYSTEM] VÀO CHẾ ĐỘ CẤU HÌNH!");
        setup_mode = true; 
        pressing = false;
      }
    } else { pressing = false; }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ================== MQTT LOGIC ==================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (strcmp(topic, TOPIC_CONFIG) == 0) {
    if (length >= 4096) return;
    char jsonStr[4096];
    memcpy(jsonStr, payload, length);
    jsonStr[length] = '\0';
    Serial.println("[MQTT] Nhận cấu hình mới!");
    updateConfigFromJSON(jsonStr);
  }
}

void connectWiFi() { 
  if (WiFi.status() == WL_CONNECTED) { wifi_ok = true; return; }
  WiFi.disconnect(true); 
  vTaskDelay(pdMS_TO_TICKS(100));
  WiFi.begin(conf_ssid.c_str(), conf_pass.c_str());
  for (int i = 0; i < 10; i++) {
    if (WiFi.status() == WL_CONNECTED) { wifi_ok = true; Serial.println("[NET] WiFi OK"); return; }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  wifi_ok = false; 
}

void resetModem() {
  pinMode(MODEM_RST, OUTPUT);
  digitalWrite(MODEM_RST, HIGH); vTaskDelay(pdMS_TO_TICKS(200));
  digitalWrite(MODEM_RST, LOW);  vTaskDelay(pdMS_TO_TICKS(1000));
  digitalWrite(MODEM_RST, HIGH); vTaskDelay(pdMS_TO_TICKS(10000));
}

bool connectGSM() {
  Serial.println("=== GSM START ===");
  resetModem();
  modem.init();
  vTaskDelay(pdMS_TO_TICKS(3000));
  if (!modem.waitForNetwork(60000)) return false;
  if (!modem.isNetworkConnected()) return false;
  if (!modem.gprsConnect(conf_apn.c_str(), "", "")) return false;
  if (!modem.isGprsConnected()) return false;
  Serial.println("[NET] GSM Connected!");
  return true; 
}

void connectMQTT() {
  mqtt.setServer(conf_mqtt_server.c_str(), conf_mqtt_port);
  mqtt.setCallback(mqttCallback);
  if (mqtt.connected()) return;
  if (mqtt.connect("esp32_factory_client")) {
    Serial.println("[MQTT] Connected");
    mqtt.subscribe(TOPIC_CONFIG);
  }
}

// ================== NETWORK TASKS ==================
void taskNetwork(void *pvParameters) {
  unsigned long last_gsm_reconnect = 0;
  const uint32_t GSM_RETRY_INTERVAL = 30000; 

  while (1) {
    if (setup_mode) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }

    bool current_wifi_ok = (WiFi.status() == WL_CONNECTED);
    bool current_gsm_ok = modem.isGprsConnected();
    
    xSemaphoreTake(alarmMutex, portMAX_DELAY);
    alarm_network = !(current_wifi_ok || current_gsm_ok); 
    alarm_mqtt = (current_wifi_ok || current_gsm_ok) && !mqtt.connected();
    xSemaphoreGive(alarmMutex);

    if (current_wifi_ok) {
      mqtt.setClient(wifiClient);
    } else {
      static unsigned long last_wifi_try = 0;
      if (millis() - last_wifi_try > 10000) { 
        WiFi.begin(conf_ssid.c_str(), conf_pass.c_str());
        last_wifi_try = millis();
      }
      if (current_gsm_ok) {
        mqtt.setClient(gsmClient);
      } else {
        if (millis() - last_gsm_reconnect > GSM_RETRY_INTERVAL) {
          Serial.println("[NET] Đang thử khôi phục GSM...");
          gsm_ok = connectGSM(); 
          last_gsm_reconnect = millis();
        }
      }
    }

    if ((current_wifi_ok || current_gsm_ok)) {
      if (!mqtt.connected()) connectMQTT();
      mqtt.loop();
    }
    vTaskDelay(pdMS_TO_TICKS(200)); 
  }
}

// ================== TASK MODBUS  ==================
void taskModbus(void *pvParameters) {
  while (1) {
    if (!setup_mode && totalSlaves > 0) {
      for (int i = 0; i < totalSlaves; i++) {
        node.begin(mySlaves[i].id, MODBUS_SERIAL);
        uint8_t result = node.readInputRegisters(mySlaves[i].reg, 1); 

        xSemaphoreTake(dataMutex, portMAX_DELAY);
        if (result == node.ku8MBSuccess) {
          modbusData[i] = (float)node.getResponseBuffer(0) / 10.0;
        } else {
          modbusData[i] = -9999.0; // Báo lỗi mất kết nối
        }
        xSemaphoreGive(dataMutex);
        
        vTaskDelay(pdMS_TO_TICKS(100)); 
      }
    }
    vTaskDelay(pdMS_TO_TICKS(2000));
  }
}

// ================== TASK MQTT PUBLISH ==================
void taskMQTTPublish(void *pvParameters) {
  while (1) {
    if (!setup_mode && mqtt.connected() && totalSlaves > 0) {
      char payload[2048]; 
      int offset = snprintf(payload, sizeof(payload), "{\"data\":[");

      if (offset >= sizeof(payload)) return;

      xSemaphoreTake(dataMutex, portMAX_DELAY);
      for (int i = 0; i < totalSlaves; i++) {
        offset += snprintf(payload + offset, sizeof(payload) - offset, 
                           "{\"id\":%d,\"val\":%.1f}%s", 
                           mySlaves[i].id, modbusData[i], 
                           (i < totalSlaves - 1) ? "," : "");
      }
      xSemaphoreGive(dataMutex);
      
      snprintf(payload + offset, sizeof(payload) - offset, "]}");
      mqtt.publish(TOPIC_DATA, payload);
    }
    vTaskDelay(pdMS_TO_TICKS(10000));
  }
}

// ================== TASK WATCHDOG ==================
void taskWatchdog(void *pvParameters) {
    const uint32_t MAX_OFFLINE_MS = 60 * 60 * 1000UL;      
    const uint32_t MAINTENANCE_REBOOT = 7 * 24 * 60 * 60 * 1000UL; 

    uint32_t last_connected_time = millis();
    uint32_t system_start_time = millis();

    while (1) {
        if (mqtt.connected()) last_connected_time = millis();

        if (millis() - last_connected_time > MAX_OFFLINE_MS) {
            Serial.println("[WATCHDOG] Mất kết nối quá lâu. Reboot...");
            vTaskDelay(pdMS_TO_TICKS(500));
            ESP.restart();
        }

        if (millis() - system_start_time > MAINTENANCE_REBOOT) {
            Serial.println("[WATCHDOG] Reboot định kỳ...");
            vTaskDelay(pdMS_TO_TICKS(500));
            ESP.restart();
        }
        vTaskDelay(pdMS_TO_TICKS(30000)); 
    }
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  SerialAT.begin(115200, SERIAL_8N1, MODEM_RX, MODEM_TX);
  pinMode(RELAY_ALARM, OUTPUT);
  pinMode(MAX485_DE, OUTPUT);
  pinMode(MODEM_RST, OUTPUT);

  digitalWrite(RELAY_ALARM, HIGH);
  mqtt.setBufferSize(4096);
  
  loadConfig(); 
  memset(alarmState, 0, sizeof(alarmState));
  memset(lastAlarmState, 0, sizeof(lastAlarmState));
  
  // Khởi tạo mảng Float
  for (int i = 0; i < MAX_SLAVES; i++) modbusData[i] = -9999.0;

  MODBUS_SERIAL.begin(4800, SERIAL_8N1, RXD2, TXD2);
  node.preTransmission(preTransmission);
  node.postTransmission(postTransmission);

  dataMutex = xSemaphoreCreateMutex();
  alarmMutex = xSemaphoreCreateMutex();

  xTaskCreatePinnedToCore(taskWatchdog,    "Watchdog",2048, NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(taskMQTTPublish, "MQTTPub", 6144, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(taskWebServer,   "Web",     4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(taskNetwork,     "Network", 8192, NULL, 1, NULL, 0);

  xTaskCreatePinnedToCore(taskButton,      "Button",  2048, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(taskModbus,      "Modbus",  4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(taskAlarm,       "Alarm",   4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(taskBuzzer,      "Buzzer",  2048, NULL, 2, NULL, 1);

  if (conf_ssid == "") {
    Serial.println("[SYSTEM] Chưa có WiFi, tự động vào chế độ Setup..."); 
    setup_mode = true;
  }
}

void loop() {}