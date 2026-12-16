// ---- Home Assistant via MQTT (auto-discovery) ----
// Incluso da main.cpp. La parte di rete (connessione, pubblicazione, ricezione) gira in un task
// sul core 0, così un broker lento o irraggiungibile non ferma mai il loop del bus.
// Scambio dati col loop principale:
//   loop  → task : istantanea delle zone (mqSnap), protetta da spinlock, rinfrescata ogni 2 s
//   task  → loop : comandi in una coda FreeRTOS, eseguiti dal loop con le stesse regole della pagina
// Topic: airzone_esp32/status (online/offline), airzone_esp32/zone/N/state (JSON),
//        airzone_esp32/zone/N/mode/set (off|heat), airzone_esp32/zone/N/temp/set (°C),
//        airzone_esp32/system/state (JSON), airzone_esp32/system/set (ON|OFF).
#include <PubSubClient.h>

#define MQ_BASE "airzone_esp32"
constexpr uint8_t MQ_ZONES = 16;            // zone pubblicate (le prime 16: bastano per una centrale)

struct MqZone {
  bool present = false, power = false, demand = false, valid = false;
  uint8_t mode = 0;
  int16_t temp = 0;
  uint16_t sp = 0, hum = 0;
  char name[13] = "";
};
struct MqSystem { bool known = false, power = false, wsOnline = false, heat = true, cool = false; };
struct MqCmd { uint8_t type, zone; int16_t value; };   // type 1 accensione zona, 2 setpoint, 3 impianto

struct MqConfig { bool en = false; char host[64] = ""; uint16_t port = 1883; char user[48] = ""; char pass[64] = ""; };

static MqZone mqSnap[MQ_ZONES];
static MqSystem mqSys;
static portMUX_TYPE mqMux = portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t mqCmdQ = nullptr;
static MqConfig mqCfg;
static SemaphoreHandle_t mqCfgLock = nullptr;
static volatile bool mqCfgChanged = false;
static volatile int mqState = 0;            // 0 spento, 1 in connessione, 2 connesso, 3 errore
static volatile int mqLastRc = 0;
static volatile uint32_t mqConnectedAt = 0, mqPublished = 0, mqCmdsIn = 0;
static char mqLastCmdMsg[64] = "";
static uint32_t mqSnapAt = 0;

static void mqLoadConfig() {
  Preferences p;
  p.begin("mqtt", true);
  mqCfg.en = p.getBool("en", false);
  p.getString("host", mqCfg.host, sizeof mqCfg.host);
  mqCfg.port = p.getUShort("port", 1883);
  p.getString("user", mqCfg.user, sizeof mqCfg.user);
  p.getString("pass", mqCfg.pass, sizeof mqCfg.pass);
  p.end();
}

// ---- lato loop principale ----
static bool mqZoneDemand(int i, uint32_t now) {
  const RegisterReading &s = zoneDiagnostics[i].status;
  return recentReading(now, s.readMs) && s.value != 0xFFFF && (s.value & 0xA0);
}

static void mqFillSnapshot(uint32_t now) {
  MqZone tmp[MQ_ZONES];
  for (int i = 0; i < MQ_ZONES && i < MAX_ZONE; i++) {
    const Zone &z = zones[i];
    MqZone &m = tmp[i];
    m.present = z.present && zoneCanControl(i);
    if (!m.present) continue;
    m.valid = zoneDataMs[i] && now - zoneDataMs[i] < 120000;
    m.power = z.power; m.mode = z.mode; m.temp = int16_t(z.temp); m.sp = z.setpoint; m.hum = z.hum;
    m.demand = z.power && mqZoneDemand(i, now);
    strlcpy(m.name, z.name[0] ? z.name : ("Zona " + String(i + 1)).c_str(), sizeof m.name);
  }
  MqSystem sys;
  const uint8_t master = systemMasterZone(1);
  if (master) {
    sys.known = true;
    sys.power = zones[master - 1].mode != 0;
    const CentralMasks *settings = findZoneMasks(1);
    sys.heat = supportsSystemMode(settings, 5);
    sys.cool = supportsSystemMode(settings, 9);
  }
  sys.wsOnline = wsOnline;
  portENTER_CRITICAL(&mqMux);
  memcpy(mqSnap, tmp, sizeof tmp);
  mqSys = sys;
  portEXIT_CRITICAL(&mqMux);
}

// stesse regole di canQueueCommand(), senza risposta HTTP
static bool mqEnqueue(QueuedCommand c, uint8_t addr, String &err) {
  if (cmdQueueCount >= CMD_QUEUE_CAP) { err = "coda comandi piena"; return false; }
  if (busMode != MASTER && (!autoMaster || capturing || replaying)) { err = "ESP32 in sola lettura"; return false; }
  if (busMode != MASTER && (addr != 1 || nCentrali > 1)) { err = "comandi solo alla centrale 1"; return false; }
  c.id = ++cmdNextId;
  cmdQueue[(cmdQueueHead + cmdQueueCount) % CMD_QUEUE_CAP] = c;
  cmdQueueCount++;
  return true;
}

static void mqRunCommand(const MqCmd &m) {
  String err;
  QueuedCommand c;
  bool ok = false;
  if (m.type == 3) {                                  // impianto: caldo (5) / stop (0)
    const uint8_t master = systemMasterZone(1);
    const CentralMasks *settings = findZoneMasks(1);
    const uint8_t sel = m.value ? 5 : 0;
    if (!master || !supportsSystemMode(settings, sel)) err = "modo dell’impianto non confermato";
    else if (zones[master - 1].mode == sel) { ok = true; err = "già impostato"; }
    else {
      c.addr = 1; c.zone = master; c.reg = uint16_t(master) << 8;
      c.andMask = SYSTEM_MODE_AND; c.orMask = uint16_t(sel) << 8; c.op = 22;
      ok = mqEnqueue(c, 1, err);
    }
  } else {
    const int z = m.zone;
    if (z < 1 || z > MQ_ZONES || !zones[z - 1].present || !zoneCanControl(z - 1)) err = "zona non disponibile";
    else if (busMode == PASSIVO && !zones[z - 1].online) err = "zona in attesa di dati dal bus";
    else {
      const uint8_t a = zones[z - 1].central;
      const uint16_t base = z * 0x100;
      c.zone = z; c.addr = a;
      if (m.type == 1) {
        c.op = 22; c.reg = base; c.andMask = 0xFFFB; c.orMask = m.value ? 0x0004 : 0;
      } else {
        int v = (m.value + 2) / 5 * 5;                // passo 0,5 °C
        v = std::max(50, std::min(350, v));
        c.op = 6; c.reg = base + 3; c.value = uint16_t(v);
      }
      ok = mqEnqueue(c, a, err);
    }
  }
  snprintf(mqLastCmdMsg, sizeof mqLastCmdMsg, "%s %s%s%s", m.type == 3 ? "impianto" : m.type == 1 ? "accensione" : "setpoint",
           ok ? "in coda" : "rifiutato", err.length() ? ": " : "", err.c_str());
}

static void mqttLoop() {
  if (!mqCmdQ) return;
  const uint32_t now = millis();
  if (now - mqSnapAt >= 2000) { mqSnapAt = now; mqFillSnapshot(now); }
  MqCmd m;
  while (xQueueReceive(mqCmdQ, &m, 0) == pdTRUE) mqRunCommand(m);
}

// ---- lato task di rete ----
static WiFiClient mqNet;
static PubSubClient mq(mqNet);
static MqZone mqSent[MQ_ZONES];
static MqSystem mqSysSent;
static bool mqDiscSent[MQ_ZONES];
static char mqDiscName[MQ_ZONES][13];
static uint32_t mqLastFull = 0;

static String mqDevHub() {
  return String("{\"ids\":[\"azesp\"],\"name\":\"Airzone\",\"mf\":\"Airzone\",\"mdl\":\"Gateway ESP32\",\"sw\":\"") +
         FW_VERSION + "\",\"cu\":\"http://" + WiFi.localIP().toString() + "\"}";
}
static String mqDevZone(int z, const char *name) {
  return "{\"ids\":[\"azesp_z" + String(z) + "\"],\"name\":\"" + jsonEscape(name) +
         "\",\"mf\":\"Airzone\",\"mdl\":\"Zona termostato\",\"via_device\":\"azesp\"}";
}
static bool mqPub(const String &topic, const String &payload, bool retain) {
  const bool ok = mq.publish(topic.c_str(), (const uint8_t *)payload.c_str(), payload.length(), retain);
  if (ok) mqPublished = mqPublished + 1;
  return ok;
}

static void mqSendHubDiscovery() {
  const String avty = ",\"avty_t\":\"" MQ_BASE "/status\"";
  mqPub("homeassistant/switch/azesp_sys/config",
        "{\"name\":\"Impianto\",\"uniq_id\":\"azesp_sys\",\"ic\":\"mdi:heating-coil\",\"stat_t\":\"" MQ_BASE
        "/system/state\",\"val_tpl\":\"{{ value_json.power }}\",\"cmd_t\":\"" MQ_BASE
        "/system/set\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"" + avty + ",\"dev\":" + mqDevHub() + "}", true);
  mqPub("homeassistant/binary_sensor/azesp_ws/config",
        "{\"name\":\"Webserver Airzone\",\"uniq_id\":\"azesp_ws\",\"dev_cla\":\"connectivity\",\"stat_t\":\"" MQ_BASE
        "/system/state\",\"val_tpl\":\"{{ value_json.ws }}\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"" + avty +
        ",\"dev\":{\"ids\":[\"azesp\"]}}", true);
}

static void mqSendZoneDiscovery(int z, const char *name) {
  const String st = MQ_BASE "/zone/" + String(z) + "/state";
  const String uid = "azesp_z" + String(z);
  const String avty = ",\"avty_t\":\"" MQ_BASE "/status\"";
  const String dev = ",\"dev\":" + mqDevZone(z, name);
  mqPub("homeassistant/climate/" + uid + "/config",
        "{\"name\":null,\"uniq_id\":\"" + uid + "_cl\",\"modes\":[\"off\",\"heat\"]"
        ",\"mode_stat_t\":\"" + st + "\",\"mode_stat_tpl\":\"{{ value_json.mode }}\""
        ",\"mode_cmd_t\":\"" MQ_BASE "/zone/" + String(z) + "/mode/set\""
        ",\"temp_stat_t\":\"" + st + "\",\"temp_stat_tpl\":\"{{ value_json.sp }}\""
        ",\"temp_cmd_t\":\"" MQ_BASE "/zone/" + String(z) + "/temp/set\""
        ",\"curr_temp_t\":\"" + st + "\",\"curr_temp_tpl\":\"{{ value_json.temp }}\""
        ",\"curr_hum_t\":\"" + st + "\",\"curr_hum_tpl\":\"{{ value_json.hum }}\""
        ",\"act_t\":\"" + st + "\",\"act_tpl\":\"{{ value_json.action }}\""
        ",\"min_temp\":15,\"max_temp\":30,\"temp_step\":0.5,\"precision\":0.1,\"temp_unit\":\"C\"" + avty + dev + "}", true);
  mqPub("homeassistant/sensor/" + uid + "_t/config",
        "{\"name\":\"Temperatura\",\"uniq_id\":\"" + uid + "_t\",\"dev_cla\":\"temperature\",\"unit_of_meas\":\"°C\""
        ",\"stat_cla\":\"measurement\",\"sug_dsp_prc\":1,\"stat_t\":\"" + st + "\",\"val_tpl\":\"{{ value_json.temp }}\"" + avty +
        ",\"dev\":{\"ids\":[\"" + uid + "\"]}}", true);
  mqPub("homeassistant/sensor/" + uid + "_h/config",
        "{\"name\":\"Umidità\",\"uniq_id\":\"" + uid + "_h\",\"dev_cla\":\"humidity\",\"unit_of_meas\":\"%\""
        ",\"stat_cla\":\"measurement\",\"stat_t\":\"" + st + "\",\"val_tpl\":\"{{ value_json.hum }}\"" + avty +
        ",\"dev\":{\"ids\":[\"" + uid + "\"]}}", true);
  mqPub("homeassistant/binary_sensor/" + uid + "_d/config",
        "{\"name\":\"Richiesta calore\",\"uniq_id\":\"" + uid + "_d\",\"dev_cla\":\"heat\",\"stat_t\":\"" + st +
        "\",\"val_tpl\":\"{{ value_json.demand }}\",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"" + avty +
        ",\"dev\":{\"ids\":[\"" + uid + "\"]}}", true);
}

static String mqZoneJson(const MqZone &m) {
  char b[160];
  const char *mode = m.power && m.mode != 0 ? "heat" : "off";
  const char *act = !m.power ? "off" : m.demand ? "heating" : "idle";
  snprintf(b, sizeof b, "{\"temp\":%.1f,\"hum\":%u,\"sp\":%.1f,\"mode\":\"%s\",\"action\":\"%s\",\"demand\":\"%s\"}",
           m.temp / 10.0, unsigned(m.hum), m.sp / 10.0, mode, act, m.demand ? "ON" : "OFF");
  return b;
}

static void mqOnMessage(char *topic, uint8_t *payload, unsigned int len) {
  char v[16]; len = std::min<unsigned>(len, sizeof v - 1); memcpy(v, payload, len); v[len] = 0;
  MqCmd c{};
  int z = 0;
  if (!strcmp(topic, MQ_BASE "/system/set")) {
    c.type = 3; c.value = !strcasecmp(v, "ON");
  } else if (sscanf(topic, MQ_BASE "/zone/%d/mode/set", &z) == 1) {
    c.type = 1; c.zone = z; c.value = strcmp(v, "off") != 0;
  } else if (sscanf(topic, MQ_BASE "/zone/%d/temp/set", &z) == 1) {
    c.type = 2; c.zone = z; c.value = int16_t(lroundf(atof(v) * 10));
  } else return;
  mqCmdsIn = mqCmdsIn + 1;
  xQueueSend(mqCmdQ, &c, 0);
}

static void mqOnMessageWrap(char *topic, uint8_t *payload, unsigned int len);
static void mqTask(void *) {
  uint32_t backoff = 2000, nextTry = 0;
  MqConfig cfg;
  for (;;) {
    if (mqCfgChanged || !cfg.host[0]) {
      xSemaphoreTake(mqCfgLock, portMAX_DELAY); cfg = mqCfg; mqCfgChanged = false; xSemaphoreGive(mqCfgLock);
      if (mq.connected()) { mqPub(MQ_BASE "/status", "offline", true); mq.disconnect(); }
      memset(mqDiscSent, 0, sizeof mqDiscSent);
      backoff = 2000; nextTry = 0;
    }
    if (!cfg.en || !cfg.host[0]) { mqState = 0; vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    if (WiFi.status() != WL_CONNECTED) { mqState = 1; vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
    if (!mq.connected()) {
      if (int32_t(millis() - nextTry) < 0) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
      mqState = 1;
      mq.setServer(cfg.host, cfg.port);
      mq.setBufferSize(1600);
      mq.setKeepAlive(30);
      mq.setSocketTimeout(5);
      mq.setCallback(mqOnMessageWrap);
      mqNet.setTimeout(5);
      const String id = "azesp-" + WiFi.macAddress().substring(9);
      const bool ok = mq.connect(id.c_str(), cfg.user[0] ? cfg.user : nullptr, cfg.pass[0] ? cfg.pass : nullptr,
                                 MQ_BASE "/status", 0, true, "offline");
      if (!ok) {
        mqLastRc = mq.state(); mqState = 3;
        nextTry = millis() + backoff; backoff = std::min<uint32_t>(backoff * 2, 60000);
        continue;
      }
      mqState = 2; mqLastRc = 0; mqConnectedAt = millis(); backoff = 2000;
      memset(mqDiscSent, 0, sizeof mqDiscSent);
      memset(mqSent, 0, sizeof mqSent);
      mqSysSent = MqSystem{};
      mqLastFull = 0;
      mqPub(MQ_BASE "/status", "online", true);
      mqSendHubDiscovery();
      mq.subscribe(MQ_BASE "/zone/+/mode/set");
      mq.subscribe(MQ_BASE "/zone/+/temp/set");
      mq.subscribe(MQ_BASE "/system/set");
      mq.subscribe("homeassistant/status");       // HA riavviato: ripubblica tutto
    }
    mq.loop();
    MqZone snap[MQ_ZONES]; MqSystem sys;
    portENTER_CRITICAL(&mqMux);
    memcpy(snap, mqSnap, sizeof snap); sys = mqSys;
    portEXIT_CRITICAL(&mqMux);
    const bool full = !mqLastFull || millis() - mqLastFull > 60000;
    if (full) mqLastFull = millis();
    for (int i = 0; i < MQ_ZONES && mq.connected(); i++) {
      const MqZone &m = snap[i];
      if (!m.present || !m.valid) continue;
      if (!mqDiscSent[i] || strcmp(mqDiscName[i], m.name)) {
        mqSendZoneDiscovery(i + 1, m.name);
        mqDiscSent[i] = true; strlcpy(mqDiscName[i], m.name, sizeof mqDiscName[i]);
        mq.loop();
      }
      MqZone &s = mqSent[i];
      if (full || s.power != m.power || s.mode != m.mode || s.temp != m.temp || s.sp != m.sp || s.hum != m.hum ||
          s.demand != m.demand) {
        if (mqPub(MQ_BASE "/zone/" + String(i + 1) + "/state", mqZoneJson(m), true)) s = m;
      }
    }
    if (sys.known && mq.connected() && (full || sys.power != mqSysSent.power || sys.wsOnline != mqSysSent.wsOnline || !mqSysSent.known)) {
      String j = String("{\"power\":\"") + (sys.power ? "ON" : "OFF") + "\",\"ws\":\"" + (sys.wsOnline ? "ON" : "OFF") + "\"}";
      if (mqPub(MQ_BASE "/system/state", j, true)) mqSysSent = sys;
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// "homeassistant/status" = online dopo un riavvio di HA → si rimanda la discovery
// (gestito dentro mqOnMessage tramite il topic: lo intercettiamo qui per semplicità)
static void mqOnMessageWrap(char *topic, uint8_t *payload, unsigned int len) {
  if (!strcmp(topic, "homeassistant/status")) {
    if (len >= 6 && !memcmp(payload, "online", 6)) { memset(mqDiscSent, 0, sizeof mqDiscSent); mqLastFull = 0; mqSysSent = MqSystem{}; }
    return;
  }
  mqOnMessage(topic, payload, len);
}

static void mqttSetup() {
  mqLoadConfig();
  mqCmdQ = xQueueCreate(8, sizeof(MqCmd));
  mqCfgLock = xSemaphoreCreateMutex();
  if (!mqCmdQ || !mqCfgLock) return;
  mq.setCallback(mqOnMessageWrap);
  xTaskCreatePinnedToCore(mqTask, "mqtt", 8192, nullptr, 1, nullptr, 0);
}

// ---- API: /api/mqtt (GET stato, POST configurazione) ----
static void handleMqtt() {
  if (server.method() == HTTP_POST) {
    MqConfig n;
    xSemaphoreTake(mqCfgLock, portMAX_DELAY); n = mqCfg; xSemaphoreGive(mqCfgLock);
    n.en = server.arg("en") == "1";
    const String host = server.arg("host"), user = server.arg("user");
    const int port = server.arg("port").toInt();
    if (n.en && (!host.length() || host.length() >= sizeof n.host)) { server.send(400, "text/plain", "indirizzo del broker mancante"); return; }
    if (port < 1 || port > 65535) { server.send(400, "text/plain", "porta non valida"); return; }
    if (user.length() >= sizeof n.user) { server.send(400, "text/plain", "utente troppo lungo"); return; }
    strlcpy(n.host, host.c_str(), sizeof n.host);
    strlcpy(n.user, user.c_str(), sizeof n.user);
    n.port = port;
    if (server.hasArg("pass")) {                       // assente = lascia quella salvata
      const String pass = server.arg("pass");
      if (pass.length() >= sizeof n.pass) { server.send(400, "text/plain", "password troppo lunga"); return; }
      strlcpy(n.pass, pass.c_str(), sizeof n.pass);
    }
    Preferences p;
    p.begin("mqtt", false);
    p.putBool("en", n.en); p.putString("host", n.host); p.putUShort("port", n.port);
    p.putString("user", n.user); p.putString("pass", n.pass);
    p.end();
    xSemaphoreTake(mqCfgLock, portMAX_DELAY); mqCfg = n; mqCfgChanged = true; xSemaphoreGive(mqCfgLock);
  }
  MqConfig c;
  xSemaphoreTake(mqCfgLock, portMAX_DELAY); c = mqCfg; xSemaphoreGive(mqCfgLock);
  static const char *states[] = {"off", "connecting", "connected", "error"};
  String j = "{\"en\":" + String(c.en ? "true" : "false") + ",\"host\":\"" + jsonEscape(c.host) +
             "\",\"port\":" + String(c.port) + ",\"user\":\"" + jsonEscape(c.user) +
             "\",\"has_pass\":" + String(c.pass[0] ? "true" : "false") +
             ",\"state\":\"" + states[mqState & 3] + "\",\"rc\":" + String(mqLastRc) +
             ",\"up_s\":" + (mqState == 2 ? String((millis() - mqConnectedAt) / 1000) : String("null")) +
             ",\"published\":" + String(mqPublished) + ",\"cmds\":" + String(mqCmdsIn) +
             ",\"last_cmd\":\"" + jsonEscape(mqLastCmdMsg) + "\"}";
  server.send(200, "application/json", j);
}
