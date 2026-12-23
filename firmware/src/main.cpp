// ============================================================
//  ESP32 · Gateway Airzone — master Modbus con scansione estesa
//  Scansione indirizzi 1..250 (presenza 0x0030), multi-centralina,
//  zone con temperatura/setpoint/umidità, comandi, web in italiano.
// ============================================================

#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include "bounded_web.h"
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <LittleFS.h>
#include <esp_task_wdt.h>
#include <esp_wifi.h>
#include <algorithm>
#include <atomic>
#include <memory>
#include <new>
#include "airzone_rtu.h"
#include "web_gz.h"       // pagina web compressa (generata da tools/embed_web.py)

using AirzoneRtu::readU16;

// ---- WiFi configurabile via pagina web (salvato in NVS) ----
String wifiSsid = "";   // impostala dalla pagina web (salvata in NVS)
String wifiPass = "";   // impostala dalla pagina web (salvata in NVS)

HardwareSerial busSerial(2);
BoundedWebServer server(80);
Preferences prefs;

int pinRX = 16, pinTX = 17, pinDERE = 4;
// checkpoint: in quale sezione è il loop ORA. Lo legge il "registratore di blocco" (stallTask)
// quando il loop smette di girare: così dopo un riavvio sappiamo DOVE si era fermato.
volatile uint32_t curPoint = 0;
#define POINT(n) do { curPoint = (n); } while (0)
static const char *pointName(uint32_t p) {
  switch (p) {
    case 1: return "lettura bus";
    case 2: return "analisi frame";
    case 3: return "HTTP";
    case 4: return "sonda webserver";
    case 5: return "comandi master";
    case 6: return "salvataggio stato";
    case 7: return "buffer log";
    case 8: return "aggiornamento OTA";
    case 9: return "statistiche";
    default: return "?";
  }
}
constexpr uint32_t BUS_BAUD = 19200;
constexpr uint32_t FRAME_GAP_US = 5000;
constexpr uint32_t MASTER_SILENCE_MS = 5000;
constexpr uint32_t POLL_INTERVAL_MS = 2300;
constexpr uint16_t RESP_TIMEOUT_MS = 150;
constexpr uint8_t SCAN_DEFAULT = 32, SCAN_MAX = 250;

enum BusMode { PASSIVO, MASTER };
BusMode busMode = PASSIVO;
bool autoMaster = true;
uint32_t lastBusByte = 0, lastWireUs = 0;
uint32_t lastBusRxMs = 0, lastValidFrameMs = 0;
uint32_t rawBytes = 0, frames = 0, crcOk = 0, crcBad = 0;
bool altroMasterVisto = false;
// Webserver Airzone originale visto sul bus (persistente in NVS): quando c'è,
// da master l'ESP32 NON scrive i registri d'identità del webserver (MAC/IP/gateway/
// firmware/stato 0x008B) né l'identificazione FC8, altrimenti il termostato mostra
// i dati dell'ESP32 (o zeri) al posto di quelli del webserver.
// Ruoli: con il webserver presente l'ESP32 ascolta (e fa da "termostato" solo per il Wi-Fi
// del webserver); senza webserver risponde lui alla centrale al suo posto (identità, heartbeat,
// identificazione FC8). "Presente" = visto sul bus negli ultimi 10 minuti: copre i silenzi
// brevi (riavvio, cambio rete Wi-Fi). Il flag NVS fa partire il conteggio anche dopo un riavvio.
constexpr uint32_t STOCK_WS_ABSENT_MS = 600000;
uint32_t stockWsLastMs = 0;     // 0 = mai visto da questo avvio
bool stockWsNvs = false;
bool identityDone = false;      // sequenza d'identità già inviata in questo turno da master
static void markStockWebserver();
static bool stockWsPresent() {
  return stockWsLastMs && millis() - stockWsLastMs < STOCK_WS_ABSENT_MS;
}

static uint8_t rbuf[2 * AirzoneRtu::MAX_FRAME];
static size_t rlen = 0;
static String lastFrames[8];
static int lfIdx = 0;
static String lastRxDecoded = "(nessuna risposta)";

// ---- log frame esteso in RAM (scaricabile via /api/log) ----
constexpr uint16_t LOG_CAP = 470;  // ridotto: la DRAM statica è al limite
constexpr uint16_t LOG_REDACTED = 0x8000;
struct LogEntry { uint32_t seq; uint32_t ms; uint16_t meta; uint8_t len; bool tx; uint8_t d[64]; };
static LogEntry logBuf[LOG_CAP];
static uint16_t logHead = 0, logCount = 0;
static uint32_t logSeq = 0;
static void appendLog(const uint8_t *d, size_t n, bool tx, size_t wireSize, bool redacted = false) {
  LogEntry &e = logBuf[logHead];
  e.seq = logSeq++;
  e.ms = millis();
  e.len = n > 64 ? 64 : n;
  e.meta = wireSize | (redacted ? LOG_REDACTED : 0);
  e.tx = tx;
  memcpy(e.d, d, e.len);
  logHead = (logHead + 1) % LOG_CAP;
  if (logCount < LOG_CAP) logCount++;
}

static bool diagnosticPayload(const uint8_t *data, size_t size) {
  return size >= 4 && data[1] == 8 && readU16(data + 2) == 3;
}

// ---- esperimento replay: registrazione e ritrasmissione grezza ----
struct CapFrame { uint16_t gap; uint8_t len; uint8_t d[64]; };
static CapFrame caps[400];
static int capCount = 0;
static bool capturing = false, replaying = false;
static int replayIdx = 0;
static uint32_t lastReplayStep = 0, lastFrameEnd = 0;
static String replayLog[16];
static int rlIdx = 0;
static void replaySay(const String &s) {
  replayLog[rlIdx] = "[" + String(millis() / 1000) + "s] " + s;
  rlIdx = (rlIdx + 1) % 16;
  Serial.println("[replay] " + s);
}

static void saveCapture() {
  File f = LittleFS.open("/cap.bin", "w");
  if (!f) { replaySay("errore salvataggio capture"); return; }
  f.write((uint8_t *)&capCount, sizeof(capCount));
  f.write((uint8_t *)caps, sizeof(CapFrame) * capCount);
  f.close();
  replaySay("capture salvata in flash (" + String(capCount) + " frame)");
}

static bool loadCapture() {
  File f = LittleFS.open("/cap.bin", "r");
  if (!f) return false;
  int n = 0;
  f.read((uint8_t *)&n, sizeof(n));
  if (n < 0 || n > 400) { f.close(); return false; }
  f.read((uint8_t *)caps, sizeof(CapFrame) * n);
  capCount = n;
  f.close();
  return true;
}

// ---- persistenza dello stato impianto (zone, nomi, centrali) ----
static uint32_t lastSaveMs = 0, lastDataMs = 0;

// ---- impianto ----
constexpr int MAX_ZONE = 32;
bool centralePresente[251] = {false};    // indirizzi che rispondono allo scan
uint8_t nCentrali = 0;
int  centraleAddr[16];                    // prime 16 trovate
struct Zone {
  bool present = false, online = false;
  bool power = false, master = false;
  uint8_t mode = 0, central = 0;
  uint16_t setpoint = 0, temp = 0, hum = 0;
  char name[13] = "";
};
Zone zones[MAX_ZONE];
uint16_t sysZones = 0, sysRealSp = 0;
uint32_t sysRealSpReadMs = 0;
uint32_t zoneDataMs[MAX_ZONE] = {};
struct RegisterReading {
  uint32_t readMs = 0;
  uint16_t value = 0;
};

struct WebserverBusInfo {
  uint8_t central = 0;
  RegisterReading ip[2], gateway[2], mac[3], firmware, connection;
  uint32_t scanAt = 0, saveAt = 0, scanFrames = 0, saveFrames = 0;
  char selectedSsid[33]{};
};
WebserverBusInfo webserverBus;

struct WebserverWifiEvent {
  uint32_t at;
  uint8_t address, kind;
  uint16_t payloadBytes, wireBytes;
};
static WebserverWifiEvent webserverWifiEvents[12];
static uint8_t wifiEventIndex;

// ---- cattura completa dei frame Wi-Fi (08/0003) per ricostruire la configurazione ----
// Contiene anche la password inserita dal termostato: resta sulla scheda e si scarica solo dalla LAN.
struct WifiCapFrame { uint32_t ms; uint8_t len; bool tx; uint8_t d[128]; };
constexpr uint8_t WIFI_CAP_CAP = 28;
static WifiCapFrame *wifiCap = nullptr;  // allocato in setup() (la DRAM statica è piena)
static uint8_t wifiCapHead = 0, wifiCapCount = 0;
static uint32_t wifiCapLastAt = 0;
static bool wifiCapDirty = false;
static void wifiCapStore(const uint8_t *data, size_t size, bool txFrame) {
  if (!wifiCap) return;
  WifiCapFrame &f = wifiCap[(wifiCapHead + wifiCapCount) % WIFI_CAP_CAP];
  if (wifiCapCount == WIFI_CAP_CAP) wifiCapHead = (wifiCapHead + 1) % WIFI_CAP_CAP;
  else wifiCapCount++;
  f.ms = millis();
  f.len = std::min<size_t>(size, sizeof(f.d));
  f.tx = txFrame;
  memcpy(f.d, data, f.len);
  wifiCapLastAt = f.ms;
  wifiCapDirty = true;
}
static void wifiCapSave() {
  if (!wifiCap) return;
  File f = LittleFS.open("/wifi_cap.bin", "w");
  if (!f) return;
  f.write(&wifiCapCount, 1);
  for (uint8_t i = 0; i < wifiCapCount; i++)
    f.write((const uint8_t *)&wifiCap[(wifiCapHead + i) % WIFI_CAP_CAP], sizeof(WifiCapFrame));
  f.close();
  wifiCapDirty = false;
}
static void wifiCapLoad() {
  if (!wifiCap) return;
  File f = LittleFS.open("/wifi_cap.bin", "r");
  if (!f) return;
  uint8_t n = 0;
  f.read(&n, 1);
  wifiCapHead = 0;
  wifiCapCount = 0;
  while (wifiCapCount < std::min<uint8_t>(n, WIFI_CAP_CAP) &&
         f.read((uint8_t *)&wifiCap[wifiCapCount], sizeof(WifiCapFrame)) == sizeof(WifiCapFrame))
    wifiCapCount++;
  f.close();
}

// Reti trovate dal webserver: il webserver le scrive nell'area FC8 0x10xx
// (numero a 0x108B, poi una voce da 40 byte per rete da 0x108C: nome[32] BSSID[6] canale segnale).
struct WsNet { char ssid[33]; uint8_t bssid[6]; uint8_t channel, signal; };
constexpr uint8_t WS_NET_CAP = 12;
static WsNet *wsNets = nullptr;          // allocato in setup()
static uint8_t wsNetCount = 0;
static uint32_t wsNetsAt = 0;
// Il webserver legge la casella comandi 0x1000 solo con la schermata "Webserver" aperta su un termostato
// (o finta: wsspoof.inc).
static uint32_t wsCmdPollAt = 0;          // ultima lettura
static uint32_t wsCmdOpenAt = 0;          // da quando la legge senza interruzioni
static uint32_t wsCmdDoneAt = 0;          // ultimo "comando eseguito" scritto dal webserver a 0x1001 (3 byte)
static uint32_t wsCmdUsedAt = 0;          // ultimo comando visto in casella (ricerca o collegamento)
static bool wsScreenOpen(uint32_t now) { return wsCmdPollAt && now - wsCmdPollAt < 5000; }
// Stato che il webserver scrive a 0x1001 (31 byte): 7 byte fissi, MAC[6], 2 byte, 4 indicatori di
// collegamento (01 01 01 01 = collegato), IP, maschera, gateway.
struct WsLink { uint32_t at = 0; uint8_t mac[6], flags[4], ip[4], mask[4], gw[4]; };
static WsLink wsLink;
extern IPAddress wsIP;
// Rete Wi-Fi del webserver (NVS "wsnet"): la centrale tiene il blocco 0x1020 solo in memoria volatile
// e dopo un'interruzione di corrente lo restituisce vuoto, quindi per ricollegare il webserver serve una
// copia qui. Si impara dalla pagina web o dal termostato; il salvataggio in flash avviene nel loop.
static String wsNetSsid, wsNetPass;
static bool wsNetDirty = false;
static uint32_t wsIpSaved = 0;
static void wsNetRemember(const String &ssid, const String &pass) {
  if (!ssid.length() || (ssid == wsNetSsid && pass == wsNetPass)) return;
  wsNetSsid = ssid;
  wsNetPass = pass;
  wsNetDirty = true;
}
static String fixedText(const uint8_t *d, size_t cap) {
  String t;
  for (size_t i = 0; i < cap && d[i]; i++) t += char(d[i]);
  return t;
}
static void parseWsNets(const uint8_t *data, size_t size, uint32_t now) {
  // blocco rete completo scritto dal termostato: flag, nome[32], BSSID[6], canale, password[64], ...
  if (size == 124 && data[6] == 1 && readU16(data + 4) == 116 && readU16(data + 8) == 0x1020 && data[14] == 1)
    wsNetRemember(fixedText(data + 15, 32), fixedText(data + 14 + 40, 64));
  if (size >= 16 && data[6] == 1 && readU16(data + 8) == 0x1001 && readU16(data + 4) == 39 && size >= 14 + 31 + 2) {
    const uint8_t *d = data + 14;
    wsLink.at = now;
    memcpy(wsLink.mac, d + 7, 6);
    memcpy(wsLink.flags, d + 15, 4);
    memcpy(wsLink.ip, d + 19, 4);
    memcpy(wsLink.mask, d + 23, 4);
    memcpy(wsLink.gw, d + 27, 4);
    if (wsLink.ip[0]) wsIP = IPAddress(wsLink.ip[0], wsLink.ip[1], wsLink.ip[2], wsLink.ip[3]);
  }
  if (!wsNets || size < 16 || data[6] != 1) return;   // solo scritture
  const uint16_t reg = readU16(data + 8);
  const size_t n = readU16(data + 4) - 8;
  if (size < 14 + n + 2) return;
  const uint8_t *d = data + 14;
  if (reg == 0x108B && n >= 1) {
    wsNetCount = std::min<uint8_t>(d[0], WS_NET_CAP);
    wsNetsAt = now;
    return;
  }
  if (reg < 0x108C || n != 40 || (reg - 0x108C) % 40) return;
  const uint8_t i = (reg - 0x108C) / 40;
  if (i >= WS_NET_CAP) return;
  WsNet &w = wsNets[i];
  size_t k = 0;
  while (k < 32 && d[k]) { w.ssid[k] = (d[k] >= 32 && d[k] <= 126) ? char(d[k]) : '?'; k++; }
  w.ssid[k] = 0;
  memcpy(w.bssid, d + 32, 6);
  w.channel = d[38];
  w.signal = d[39];
  wsNetsAt = now;
}

static void observeWifiFrame(const uint8_t *data, size_t size, uint32_t now) {
  if (!diagnosticPayload(data, size) || size < 8 || data[0] == 0) return;
  const uint16_t length = readU16(data + 4);
  if (length == 0x0C && size == 20 && data[6] == 0 && readU16(data + 8) == 0x1000) {
    if (!wsScreenOpen(now)) wsCmdOpenAt = now;
    wsCmdPollAt = now;                     // ripetuta di continuo: non serve nella cattura
    if (data[7] == 1 && data[14] == 1 && (data[15] == 3 || data[15] == 4)) wsCmdUsedAt = now;
    return;
  }
  if (length == 0x0B && size >= 18 && data[6] == 1 && readU16(data + 8) == 0x1001) wsCmdDoneAt = now;
  if (length != 0x12) wifiCapStore(data, size, false);  // 0x12 = identificazione periodica
  if (length != 0x12) parseWsNets(data, size, now);
  uint8_t kind = 0;
  if (length == 48 && size == 56 && data[6] == 1) {
    webserverBus.scanAt = now;
    webserverBus.scanFrames++;
    kind = 1;
  } else if (length == 116 && size == 124 && data[6] == 1) {
    webserverBus.saveAt = now;
    webserverBus.saveFrames++;
    kind = 2;
    // Nella cattura il nome occupa un campo separato prima delle credenziali.
    const uint8_t *ssid = data + 6 + 9;
    size_t i = 0;
    while (i < 32 && ssid[i] >= 32 && ssid[i] <= 126) {
      webserverBus.selectedSsid[i] = ssid[i];
      i++;
    }
    webserverBus.selectedSsid[i] = 0;
  }
  if (kind || length == 9 || length == 11 || length == 39 || length == 115) {
    webserverWifiEvents[wifiEventIndex] = {now, data[0], kind, length, uint16_t(size)};
    wifiEventIndex = (wifiEventIndex + 1) % (sizeof(webserverWifiEvents) / sizeof(webserverWifiEvents[0]));
  }
}

struct ZoneDiagnostic {
  uint32_t thermostatReadMs = 0;
  uint32_t masterReadMs = 0;
  uint32_t temperatureReadMs = 0;
  uint32_t humidityReadMs = 0;
  uint16_t thermostatFw = 0;
  uint16_t ledFlags = 0;
  uint8_t sleepValue = 0xFF;
  bool antifreeze = false;
  bool ledRead = false;
  bool restored = false;
  RegisterReading thermostatTemp;
  RegisterReading status;
  RegisterReading errors;
  RegisterReading radiantStage;
  uint16_t configuration = 0;
};
std::unique_ptr<ZoneDiagnostic[]> zoneDiagnostics;

static bool zoneCanControl(size_t index) {
  return index < MAX_ZONE && zones[index].present &&
         zoneDiagnostics[index].thermostatReadMs && zoneDiagnostics[index].thermostatFw != 0;
}

static bool zoneHasLed(size_t i) {
  const ZoneDiagnostic &diag = zoneDiagnostics[i];
  // Registro Lite +0x1A: bit 5 = Lite presente, bit 4 = radio (0 = cavo).
  return zoneCanControl(i) && diag.ledRead && (diag.ledFlags & 0x30) == 0x20;
}

struct ZoneMaskSample {
  uint32_t readMs = 0;
  uint16_t bits = 0;
};
struct CentralMasks {
  uint8_t address = 0;
  uint16_t modesAvailable = 0;
  bool modesRead = false;
  uint8_t ecoValue = 0xFF;
  RegisterReading inputs;
  RegisterReading coolingMinimum, heatingMaximum;
  RegisterReading hvacLink;
  RegisterReading gatewayErrors;
  RegisterReading hvacErrors;
  RegisterReading extendedErrors;
  ZoneMaskSample banks[2];
};
CentralMasks zoneMasks[sizeof(centraleAddr) / sizeof(centraleAddr[0])];

static CentralMasks *findZoneMasks(uint8_t address, bool create = false) {
  if (!address) return nullptr;
  for (CentralMasks &mask : zoneMasks) {
    if (mask.address == address) return &mask;
    if (!mask.address && create) {
      mask.address = address;
      return &mask;
    }
  }
  return nullptr;
}

constexpr uint16_t SYSTEM_MODE_AND = 0xF0FF;
constexpr uint16_t ECO_AND = 0xFFE3;
constexpr uint16_t HEAT_OFF_MODES = 0x0021;  // 0x0055 osservato con Off (0) e Caldo (5)

static uint8_t systemMasterZone(uint8_t addr) {
  uint8_t found = 0;
  const uint32_t now = millis();
  for (size_t i = 0; i < MAX_ZONE; i++) {
    const Zone &z = zones[i];
    const uint32_t readAt = zoneDiagnostics[i].masterReadMs;
    if (z.central != addr || !z.master || !z.online || !zoneCanControl(i) ||
        !readAt || now - readAt >= 30000) continue;
    if (found) return 0;
    found = i + 1;
  }
  return found;
}

static bool supportsSystemMode(const CentralMasks *masks, int mode) {
  return masks && masks->modesRead && masks->modesAvailable == HEAT_OFF_MODES &&
         (mode == 0 || mode == 5);
}

// ---- persistenza dello stato impianto (zone, nomi, centrali) ----
static void saveState() {
  POINT(6);
  File f = LittleFS.open("/state.bin", "w");
  if (!f) return;
  f.write((uint8_t *)&nCentrali, sizeof(nCentrali));
  f.write((uint8_t *)centraleAddr, sizeof(centraleAddr));
  f.write((uint8_t *)centralePresente, sizeof(centralePresente));
  f.write((uint8_t *)zones, sizeof(zones));
  f.write((uint8_t *)&sysZones, sizeof(sysZones));
  f.write((uint8_t *)&sysRealSp, sizeof(sysRealSp));
  f.close();
}

static void loadState() {
  File f = LittleFS.open("/state.bin", "r");
  if (!f) return;
  f.read((uint8_t *)&nCentrali, sizeof(nCentrali));
  f.read((uint8_t *)centraleAddr, sizeof(centraleAddr));
  f.read((uint8_t *)centralePresente, sizeof(centralePresente));
  f.read((uint8_t *)zones, sizeof(zones));
  f.read((uint8_t *)&sysZones, sizeof(sysZones));
  f.read((uint8_t *)&sysRealSp, sizeof(sysRealSp));
  f.close();
  for (int i = 0; i < MAX_ZONE; i++) zoneDiagnostics[i].restored = zones[i].present;
}

// ---- macchina a stati ----
enum Task { T_SCAN, T_ZONES_PRESENT, T_SYSTEM_READ, T_ZONE_READ, T_AUX, T_NAME_WRITE, T_CMD, T_EXTRA };
Task curTask = T_SCAN;
struct Transaction {
  uint8_t data[64];
  size_t size = 0;
  uint32_t sentAt = 0;
  Task task = T_AUX;
} tx;
AirzoneRtu::Read passiveRead{};
uint32_t passiveReadAt = 0;
uint8_t identStep = 0;
uint8_t curAddr = 1, scanLimit = SCAN_DEFAULT;
bool scanFound[SCAN_MAX + 1] = {};
bool scanRequested = false;
bool presencePingDue = false;
bool shortPresenceRead = false;
int curCentralIdx = 0;
uint8_t curZone = 1;
uint8_t cmdPendingOp = 0;
uint8_t cmdAddr = 0, cmdZone = 0;
uint16_t cmdReg = 0, cmdAnd = 0xFFFF, cmdOr = 0x0000, cmdVal = 0;
uint8_t nameWriteBuf[12];
uint8_t nameWriteIndex = 0;
bool nameWritePending = false;
bool cmdGeneric = false;       // comando su registro di sistema/IAQ/uscita (non legato a una zona)
bool zoneReadShort = false, systemReadShort = false;
uint8_t extraStep = 0;

// ---- coda comandi: valida sia da master sia in condivisione con il webserver Airzone ----
enum CmdStage : uint8_t { CS_IDLE, CS_QUEUED, CS_WAITING, CS_ACK, CS_NOTSENT, CS_UNCONFIRMED };
struct QueuedCommand {
  uint32_t id = 0;
  uint8_t op = 0, addr = 0, zone = 0;
  uint16_t reg = 0, andMask = 0xFFFF, orMask = 0, value = 0;
  bool name = false, generic = false;
  uint8_t nameBuf[12] = {};
};
constexpr uint8_t CMD_QUEUE_CAP = 8;
static QueuedCommand *cmdQueue = new QueuedCommand[CMD_QUEUE_CAP]();
static uint8_t cmdQueueHead = 0, cmdQueueCount = 0;
static uint32_t cmdNextId = 0, cmdActiveId = 0;
struct CommandResult { uint32_t id; uint8_t stage; };
static CommandResult cmdResults[12];
static uint8_t cmdResultIdx = 0;
static void noteCmdResult(uint32_t id, uint8_t stage) {
  if (!id) return;
  for (CommandResult &r : cmdResults)
    if (r.id == id) { r.stage = stage; return; }
  cmdResults[cmdResultIdx] = {id, stage};
  cmdResultIdx = (cmdResultIdx + 1) % (sizeof(cmdResults) / sizeof(cmdResults[0]));
}

enum class SharedCommandStage { Idle, Queued, Waiting, Acknowledged, NotSent, Unconfirmed };
static SharedCommandStage sharedCommandStage = SharedCommandStage::Idle;
static uint32_t previousPresencePoll, sharedPollAt, sharedGapAt;
static bool sharedSlotUsed;
static uint8_t sharedGapCount;
static uint32_t sharedCommandId, sharedCommandQueuedAt, sharedCommandSentAt, sharedNameAckAt;
static bool sharedCommandStarted;
static uint8_t sharedCommandFrame[8], sharedCommandSize;

static void clearCommand();
static bool wsJobHoldsBus();

// ---- cache dei registri letti (per le impostazioni avanzate) ----
struct CachedReg { uint16_t value; uint16_t at; };  // at = secondi dal boot (16 bit), 0 = mai letto
static uint16_t cacheStamp() { const uint16_t s = millis() / 1000; return s ? s : 1; }
static bool cacheFresh(const CachedReg &r) { return r.at && uint16_t(cacheStamp() - r.at) < 180; }
constexpr uint16_t SYS_CACHE_REGS = 0xA0;
constexpr uint8_t OUTLET_COUNT = 8;
static const uint8_t OUTLET_OFFSETS[] = {0x00, 0x01, 0x06};
struct CentralCache {
  uint8_t address;
  CachedReg sys[SYS_CACHE_REGS];
  CachedReg iaq[0x21];
  CachedReg outlet[OUTLET_COUNT][sizeof(OUTLET_OFFSETS)];
  bool iaqPresent;
  uint8_t outletsPresent;
  uint32_t probeAt;
};
constexpr uint8_t CENTRAL_CACHE_COUNT = 2;
static CentralCache *centralCache = nullptr;  // allocato in setup()
static const uint8_t ZONE_CACHE_OFFSETS[] = {0x00, 0x04, 0x16, 0x1A, 0x20, 0x39};
static CachedReg (*zoneCache)[sizeof(ZONE_CACHE_OFFSETS)] = nullptr;  // allocato in setup()

static CentralCache *findCache(uint8_t address, bool create = false) {
  if (!address) return nullptr;
  if (!centralCache) return nullptr;
  for (uint8_t i = 0; i < CENTRAL_CACHE_COUNT; i++)
    if (centralCache[i].address == address) return &centralCache[i];
  if (!create) return nullptr;
  for (uint8_t i = 0; i < CENTRAL_CACHE_COUNT; i++) {
    CentralCache &c = centralCache[i];
    if (!c.address) { memset(&c, 0, sizeof(c)); c.address = address; return &c; }
  }
  return nullptr;
}
static int zoneCacheIndex(uint8_t offset) {
  for (size_t i = 0; i < sizeof(ZONE_CACHE_OFFSETS); i++) if (ZONE_CACHE_OFFSETS[i] == offset) return i;
  return -1;
}
static int outletCacheIndex(uint8_t offset) {
  for (size_t i = 0; i < sizeof(OUTLET_OFFSETS); i++) if (OUTLET_OFFSETS[i] == offset) return i;
  return -1;
}
uint32_t lastHeartbeat = 0, lastIdent = 0, lastAutoScan = 0;
uint32_t lastPollStart = 0;

// ---- watchdog webserver (ping dell'IP che il webserver scrive a 0x1001) ----
constexpr uint32_t WS_CHECK_MS = 60000;
constexpr int WS_FAIL_TRESHOLD = 3;
IPAddress wsIP(0, 0, 0, 0);       // aggiornato dall'IP che il webserver scrive a 0x1001
bool wsOnline = false, wsChecked = false, wsLanReady = false;
uint32_t wsLanReadyAt = 0, lastForeignPollMs = 0;
int wsFailCount = 0;
uint32_t wsLastSeen = 0, wsOfflineSince = 0, wsChecks = 0, lastWsCheck = 0;
enum NetworkProbe { PROBE_IDLE, PROBE_RUNNING, PROBE_OK, PROBE_FAILED, PROBE_UNSURE };
std::atomic<NetworkProbe> probeResult{PROBE_IDLE};
NetworkProbe lastWsProbe = PROBE_IDLE;
bool wsProbeRequested = false;
static bool wsRecoverOn = true;          // watchdog del webserver (vedi wsRecoverTick)
static String wsRecoverJson(uint32_t now);
static void handleWsRecover();
int wsDropEvents = 0;
String wsEventLog[16];
int welIdx = 0;
// ---- telemetria reset/hang ----
// ⚠️ RTC_DATA_ATTR NON va bene: .rtc.data viene ricaricato da flash a ogni riavvio (provato il 2 dic:
// dopo un ESP.restart() boot_seq restava 1). RTC_NOINIT_ATTR = .rtc.noinit: nessuno lo tocca, quindi
// sopravvive a reset EN, riavvio software e watchdog; si perde solo staccando davvero la corrente.
// Dopo uno stacco contiene spazzatura → per questo c'è il magic.
#define RTC_MAGIC 0xA17E1234
RTC_NOINIT_ATTR uint32_t rtcMagic = 0;
RTC_NOINIT_ATTR uint32_t rtcUptimeSec = 0;
RTC_NOINIT_ATTR uint32_t rtcBootSeq = 0;
RTC_NOINIT_ATTR uint32_t rtcHangs = 0;
RTC_NOINIT_ATTR uint32_t rtcBootEpoch = 0;   // epoch del boot della sessione precedente (per l'orario dei blocchi)
bool prevSessionValid = false;
uint32_t prevUptimeSec = 0, resetHangs = 0;
String lastResetReason = "?";
volatile uint32_t loopIters = 0;
volatile uint32_t loopTotal = 0;             // mai azzerato: è il "battito" letto dal registratore di blocchi
uint32_t loopHz = 0, lastHzMs = 0, lastRtcMs = 0;
// ---- registratore di blocco: un task sul core 0 controlla se il loop gira ancora ----
// Se il loop non fa un giro da 2,5s salva DOVE era (curPoint), a che ora, il traffico bus e l'heap.
// Poi o riprende da solo (state=2, con la durata) oppure il watchdog lo resetta (state=1 rimane).
struct StallRec {
  uint32_t magic, atMs, point, rxRate, heap, durMs;
  uint32_t state;                            // 1 = ancora bloccato, 2 = ripreso da solo
  uint32_t epoch, bseq;                      // orario del boot e numero di sessione (per datare il blocco)
};
#define STALL_MAGIC 0x5B10C0DE
RTC_NOINIT_ATTR StallRec stallRec;
bool stallValid = false;
uint32_t prevBseq = 0;                        // numero della sessione precedente (per datare il blocco)
extern uint32_t rxRate;
static void stallTask(void *) {
  uint32_t last = loopTotal, since = millis();
  bool rec = false;
  uint32_t recStart = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(250));
    if (loopTotal != last) {
      if (rec) { stallRec.durMs = millis() - recStart; stallRec.state = 2; }
      last = loopTotal; since = millis(); rec = false;
    } else if (!rec && millis() - since > 2500) {
      rec = true; recStart = since;
      stallRec.magic = STALL_MAGIC;
      stallRec.atMs = since;                 // uptime (ms) di inizio blocco nella sessione bloccata
      stallRec.point = curPoint;
      stallRec.rxRate = rxRate;
      stallRec.heap = ESP.getFreeHeap();
      stallRec.durMs = 0;
      stallRec.state = 1;
      stallRec.epoch = rtcBootEpoch;
      stallRec.bseq = rtcBootSeq;
    }
  }
}
// anti-flood bus: max byte per iterazione (se il webserver satura la linea
// il loop resta vivo invece di affogare nel while) + byte/s per vederlo
uint32_t rxBytesWindow = 0, rxRate = 0;
// ---- orario reale (NTP): bootEpoch = epoch del boot, noto dopo la sincronizzazione ----
time_t bootEpoch = 0;
static String clockStr(uint32_t msUp) {
  if (!bootEpoch) return "t+" + String(msUp / 1000) + "s";
  time_t t = bootEpoch + msUp / 1000;
  struct tm tmv; localtime_r(&t, &tmv);
  char b[10]; snprintf(b, sizeof b, "%02d:%02d:%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
  return String(b);
}
String crcEvents[8];
int ceIdx = 0;
static int lastResetCode = 0;
#define WDT_TIMEOUT_MS 10000           // loop bloccato oltre 10s → riavvio automatico
int wdtInitErr = 0;                    // codice di ritorno di esp_task_wdt_init (0 = ok)
static const char *resetName(int r) {  // enum esp_reset_reason_t di ESP-IDF 5.5 (verificato su reset_reason.c):
  switch (r) {                          // 1=accensione/pulsante EN 3=riavvio sw 4=panic 6=watchdog loop 9=brownout
    case 1: return "accensione (corrente staccata o pulsante EN)";
    case 2: return "reset esterno (pulsante)";
    case 3: return "riavvio software (comando o OTA)";
    case 4: return "PANIC — crash del firmware";
    case 5: return "watchdog interrupt";
    case 6: return "WATCHDOG LOOP — bloccato oltre 10s, si è riavviato da solo";
    case 7: return "watchdog hardware (avvio o riavvio bloccato)";
    case 8: return "uscita da deep sleep";
    case 9: return "brownout — alimentazione insufficiente";
    case 15: return "CPU lockup (doppia eccezione)";
    default: return "sconosciuto";
  }
}
// orario reale da un uptime (ms) di una sessione con epoch noto
static String clockAt(uint32_t epoch, uint32_t msUp) {
  if (!epoch) return "t+" + String(msUp / 1000) + "s";
  time_t t = (time_t)epoch + msUp / 1000;
  struct tm tmv; localtime_r(&t, &tmv);
  char b[10]; snprintf(b, sizeof b, "%02d:%02d:%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
  return String(b);
}
// descrizione in chiaro dell'ultimo blocco del loop (vedi StallRec)
static String stallText(uint32_t rr, bool prevSession) {
  uint32_t up = stallRec.atMs / 1000;
  String dopo = (up < 3600) ? (String(up / 60) + " min " + String(up % 60) + " s") : (String(up / 3600.0, 1) + " h");
  String esito;
  if (stallRec.state == 2) esito = "ripartito da solo dopo " + String(stallRec.durMs) + " ms";
  else if (prevSession && (rr == 6 || rr == 7)) esito = "NON ripartito → riavviato dal watchdog";
  else if (prevSession && rr == 3) esito = "NON ripartito → riavvio a fine aggiornamento OTA (normale: la flash era impegnata)";
  else esito = "NON ripartito → riavviato";
  return "alle " + clockAt(stallRec.epoch, stallRec.atMs) + " (sessione #" + stallRec.bseq + ", dopo " + dopo +
         ") · sezione: " + pointName(stallRec.point) + " · bus " + stallRec.rxRate + " B/s · heap " +
         String(stallRec.heap / 1024) + "k · " + esito;
}
static void wsSay(const String &s) {
  wsEventLog[welIdx] = clockStr(millis()) + " · " + s;
  welIdx = (welIdx + 1) % 16;
  Serial.println("[webserver] " + s);
}

static const char *funcName(uint8_t f) {
  switch (f) {
    case 3: return "leggi holding";
    case 6: return "scrivi registro";
    case 16: return "scrivi multipli";
    case 22: return "mask write";
    default: return "altro";
  }
}

#include "busrec.inc"     // registratore completo del bus

static void noteFrame(const uint8_t *data, size_t size, bool ok) {
  POINT(7);
  busRecFrame(data, size, false, ok);
  frames++;
  const bool masked = !ok || diagnosticPayload(data, size);
  const size_t visible = !ok ? 0 : masked ? std::min<size_t>(6, size) : size;
  appendLog(data, visible, false, size, masked);
  if (ok) crcOk++; else crcBad++;
  char line[760];
  int p = snprintf(line, sizeof(line),
                   "%s · %u byte · slave %u · %s · CRC %s | ",
                   clockStr(millis()).c_str(), (unsigned)size,
                   data[0], size >= 2 ? funcName(data[1]) : "incompleto", ok ? "ok" : "ERR");
  int hdr = p;                          // fine intestazione (il seguito sono gli hex)
  for (size_t i = 0; i < visible && p < (int)sizeof(line) - 4; i++)
    p += snprintf(line + p, sizeof(line) - p, "%02X%s", data[i], i + 1 < visible ? " " : "");
  if (masked) snprintf(line + p, sizeof(line) - p, "%s[%s]", visible ? " " : "",
                       ok ? "contenuto diagnostico riservato" : "CRC non valido");
  if (Serial.availableForWrite() >= hdr + 50)
    Serial.printf("%.*s%.*s%s\n", hdr, line, 47, line + hdr, size > 16 ? "…" : "");
  if (!ok && size >= 2) {              // registro errori CRC con orario (richiesta utente)
    crcEvents[ceIdx] = clockStr(millis()) + " · " + String(size) + " byte · CRC non valido";
    ceIdx = (ceIdx + 1) % 8;
  }
  if (ok) lastRxDecoded = String(line);
  lastFrames[lfIdx] = String(line);
  lfIdx = (lfIdx + 1) % 8;
}

static bool busQuiet() {
  return rlen == 0 && !busSerial.available() &&
         uint32_t(micros() - lastWireUs) >= FRAME_GAP_US;
}

static bool busSilent() {
  // Silenzio = nessun frame valido per MASTER_SILENCE_MS. Byte isolati (rumore, dispositivo
  // che si riavvia) non tengono il bus "occupato": basta che ci sia una pausa di 500 ms.
  return busQuiet() && millis() - lastValidFrameMs >= MASTER_SILENCE_MS &&
         millis() - lastBusByte >= 500;
}

static bool transmit(const uint8_t *data, size_t size) {
  if (!busQuiet()) return false;
  digitalWrite(pinDERE, HIGH);
  busSerial.write(data, size);
  busSerial.flush(true);
  digitalWrite(pinDERE, LOW);
  lastWireUs = micros();
  const bool masked = diagnosticPayload(data, size);
  appendLog(data, masked ? std::min<size_t>(size, 6) : size, true, size, masked);
  busRecFrame(data, size, true, true);
  return true;
}

static bool txStart(const uint8_t *data, size_t size, Task task = T_AUX) {
  uint8_t wire[sizeof(tx.data) + 2];
  memcpy(wire, data, size);
  const uint16_t crc = AirzoneRtu::crc16(data, size);
  wire[size] = crc & 0xFF;
  wire[size + 1] = crc >> 8;
  if (!transmit(wire, size + 2)) return false;
  memcpy(tx.data, data, size);
  tx.size = size;
  tx.sentAt = millis();
  tx.task = task;
  return true;
}

static bool txRead(uint8_t addr, uint16_t reg, uint8_t count, Task task) {
  const uint8_t f[] = {addr, 3, uint8_t(reg >> 8), uint8_t(reg), 0, count};
  return txStart(f, sizeof(f), task);
}

static void enterPassive(bool foreign = false) {
  digitalWrite(pinDERE, LOW);
  busMode = PASSIVO;
  if (cmdPendingOp && tx.size && (tx.task == T_CMD || tx.task == T_NAME_WRITE)) {
    noteCmdResult(cmdActiveId, CS_UNCONFIRMED);  // esito ignoto: interrotto dall'altro master
    clearCommand();
  } else if (cmdPendingOp) {
    // Il comando non è ancora partito: lo invierà la modalità condivisa.
    sharedCommandStarted = nameWritePending && nameWriteIndex > 0;
    sharedCommandQueuedAt = millis();
    sharedCommandStage = SharedCommandStage::Queued;
  }
  tx.size = 0;
  passiveRead = {};
  scanRequested = false;
  identStep = 0;
  identityDone = false;
  if (foreign) { altroMasterVisto = true; markStockWebserver(); }
}

static void startScan(uint8_t limit) {
  curTask = T_SCAN;
  curAddr = 1;
  scanLimit = limit;
  scanRequested = false;
  presencePingDue = false;
  shortPresenceRead = false;
  memset(scanFound, 0, sizeof(scanFound));
}

static void addCentral(uint8_t addr) {
  if (!addr || addr > SCAN_MAX || centralePresente[addr]) return;
  centralePresente[addr] = true;
  if (nCentrali < sizeof(centraleAddr) / sizeof(centraleAddr[0]))
    centraleAddr[nCentrali++] = addr;
}

static void clearCommand() {
  cmdPendingOp = 0;
  nameWritePending = false;
  cmdGeneric = false;
  cmdActiveId = 0;
}

static bool advanceNameWrite() {
  if (++nameWriteIndex == sizeof(nameWriteBuf) / 2) return false;
  cmdReg++;
  return true;
}

static bool commandTargetValid() {
  if (cmdGeneric) return cmdAddr && cmdAddr <= SCAN_MAX && centralePresente[cmdAddr];
  if (!cmdZone) return false;
  const size_t index = cmdZone - 1;
  if (!zoneCanControl(index) || zones[index].central != cmdAddr) return false;
  if (cmdPendingOp != 22) return true;
  if (cmdAnd == SYSTEM_MODE_AND)
    return systemMasterZone(cmdAddr) == cmdZone && supportsSystemMode(findZoneMasks(cmdAddr), cmdOr >> 8);
  return cmdAnd != ECO_AND || systemMasterZone(cmdAddr) == cmdZone;
}

static size_t buildCommand(uint8_t *frame) {
  frame[0] = cmdAddr;
  frame[1] = cmdPendingOp;
  frame[2] = cmdReg >> 8;
  frame[3] = cmdReg & 255;
  if (cmdPendingOp == 6) {
    const unsigned offset = nameWriteIndex * 2;
    frame[4] = nameWritePending ? nameWriteBuf[offset] : cmdVal >> 8;
    frame[5] = nameWritePending ? nameWriteBuf[offset + 1] : cmdVal & 255;
    return 6;
  }
  frame[4] = cmdAnd >> 8;
  frame[5] = cmdAnd & 255;
  frame[6] = cmdOr >> 8;
  frame[7] = cmdOr & 255;
  return 8;
}

static void finishTransaction(bool success) {
  const Task task = tx.task;
  const uint8_t addr = tx.data[0];
  tx.size = 0;
  switch (task) {
    case T_SCAN:
      if (success) scanFound[addr] = true;
      if (curAddr < scanLimit) {
        curAddr++;
        break;
      }
      nCentrali = 0;
      memset(centralePresente, 0, sizeof(centralePresente));
      for (int a = 1; a <= scanLimit; a++)
        if (scanFound[a]) addCentral(a);
      for (Zone &z : zones)
        if (z.present && (z.central > SCAN_MAX || !centralePresente[z.central])) z.online = false;
      curTask = T_ZONES_PRESENT;
      curCentralIdx = 0;
      lastAutoScan = millis();
      lastPollStart = lastAutoScan - POLL_INTERVAL_MS;
      Serial.printf("[scan] completata: %u centrali\n", nCentrali);
      break;
    case T_ZONES_PRESENT:
      if (!success && readU16(tx.data + 4) == 0x50) {
        shortPresenceRead = true;
        break;
      }
      shortPresenceRead = false;
      curTask = T_SYSTEM_READ;
      break;
    case T_SYSTEM_READ:
      if (!success && !systemReadShort && readU16(tx.data + 4) > 0x2C) {
        systemReadShort = true;
        break;
      }
      curTask = T_ZONE_READ;
      curZone = 1;
      break;
    case T_ZONE_READ:
      if (!success && !zoneReadShort && readU16(tx.data + 4) > 32) {
        zoneReadShort = true;  // la centrale rifiuta il blocco lungo: si torna a 32 registri
        break;
      }
      if (!success) zones[curZone - 1].online = false;
      curZone++;
      break;
    case T_EXTRA: {
      CentralCache *cc = findCache(addr);
      if (!success && cc) {
        if (extraStep == 0) cc->iaqPresent = false;
        else cc->outletsPresent &= ~(1 << (extraStep - 1));
      }
      extraStep++;
      break;
    }
    case T_AUX:
      break;
    case T_CMD:
      noteCmdResult(cmdActiveId, success ? CS_ACK : CS_UNCONFIRMED);
      sharedCommandStage = SharedCommandStage::Idle;
      clearCommand();
      break;
    case T_NAME_WRITE:
      if (!success) {
        noteCmdResult(cmdActiveId, CS_UNCONFIRMED);
        clearCommand();
      } else if (!advanceNameWrite()) {
        noteCmdResult(cmdActiveId, CS_ACK);
        sharedCommandStage = SharedCommandStage::Idle;
        clearCommand();
      }
      break;
  }
}

static void markStockWebserver() {
  stockWsLastMs = millis() | 1;
  if (stockWsNvs) return;
  stockWsNvs = true;
  prefs.begin("cfg", false);
  prefs.putBool("stockws", true);
  prefs.end();
}

static bool sendIdentity() {
  const uint8_t addr = centraleAddr[0];
  switch (identStep) {
    case 1: {
      uint8_t f[] = {addr, 16, 0, 0x4E, 0, 3, 6, 0, 0, 0, 0, 0, 0};
      WiFi.macAddress(f + 7);
      return txStart(f, sizeof(f));
    }
    case 2: case 3: {
      const bool local = identStep == 2;
      IPAddress ip = local ? WiFi.localIP() : WiFi.gatewayIP();
      const uint8_t f[] = {addr, 16, 0, uint8_t(local ? 0x2E : 0x4C), 0, 2, 4,
                           ip[0], ip[1], ip[2], ip[3]};
      return txStart(f, sizeof(f));
    }
    case 4: {
      const uint8_t f[] = {addr, 6, 0, 0x59, 1, 0};
      return txStart(f, sizeof(f));
    }
    default: {
      const uint8_t f[] = {addr, 22, 0, 0x8B, 0xF8, 0xFF, uint8_t(identStep == 5 ? 1 : 5), 0};
      return txStart(f, sizeof(f));
    }
  }
}

static void masterAdvance() {
  POINT(5);
  if (tx.size) {
    if (millis() - tx.sentAt >= RESP_TIMEOUT_MS && busQuiet()) finishTransaction(false);
    return;
  }
  if (!busQuiet()) return;
  if (wsJobHoldsBus()) return;  // transazione Wi-Fi del webserver in corso

  if (cmdPendingOp) {
    if (!commandTargetValid()) {
      noteCmdResult(cmdActiveId, CS_NOTSENT);
      clearCommand();
      return;
    }
    uint8_t frame[8];
    const size_t count = buildCommand(frame);
    txStart(frame, count, nameWritePending ? T_NAME_WRITE : T_CMD);
    return;
  }
  if (scanRequested) startScan(SCAN_MAX);
  if (curTask == T_SCAN) {
    txRead(curAddr, 0x0030, 1, T_SCAN);
    return;
  }
  if (!nCentrali && scanLimit == SCAN_DEFAULT) {
    startScan(SCAN_MAX);
    return;
  }
  if (millis() - lastAutoScan >= (nCentrali ? 600000UL : 30000UL)) {
    startScan(scanLimit);
    return;
  }
  if (!nCentrali) return;
  const bool standIn = !stockWsPresent();   // nessun webserver: l'ESP32 risponde al suo posto
  if (standIn && stockWsNvs) {
    stockWsNvs = false;
    prefs.begin("cfg", false);
    prefs.putBool("stockws", false);
    prefs.end();
  }
  if (standIn && !identityDone && !identStep) identStep = 1;
  if (identStep) {
    if (sendIdentity() && ++identStep > 6) { identStep = 0; identityDone = true; }
    return;
  }
  const uint8_t firstAddr = centraleAddr[0];
  if (standIn && millis() - lastHeartbeat >= 45000) {
    const uint8_t f[] = {firstAddr, 22, 0, 1, 0xFF, 0xFF, 0, 0x10};
    if (txStart(f, sizeof(f))) lastHeartbeat = millis();
    return;
  }
  if (standIn && millis() - lastIdent >= 60000) {
    const uint8_t f[24] = {firstAddr, 8, 0, 3, 0, 0x12, 0, 0, 0, 0, 0, 0, 0, 0,
                           'E', 'S', 'P', '3', '2', '-', 'G', 'W'};
    if (txStart(f, sizeof(f))) lastIdent = millis();
    return;
  }
  if (presencePingDue) {
    if (txRead(firstAddr, 0x0030, 1, T_AUX)) presencePingDue = false;
    return;
  }

  const uint8_t addr = centraleAddr[curCentralIdx];
  switch (curTask) {
    case T_ZONES_PRESENT: {
      const uint32_t now = millis();
      if (curCentralIdx == 0 && !shortPresenceRead && now - lastPollStart < POLL_INTERVAL_MS) break;
      if (txRead(addr, shortPresenceRead ? 0x0003 : 0x0000, shortPresenceRead ? 8 : 0x50,
                 T_ZONES_PRESENT) && curCentralIdx == 0) lastPollStart = now;
      break;
    }
    case T_SYSTEM_READ:
      // 0x0050..0x009F: comprende 0x006E e il contatore filtro 0x009B.
      txRead(addr, 0x0050, systemReadShort ? 0x2C : 0x50, T_SYSTEM_READ);
      break;
    case T_ZONE_READ:
      while (curZone <= MAX_ZONE &&
             (!zones[curZone - 1].present || zones[curZone - 1].central != addr)) curZone++;
      if (curZone <= MAX_ZONE) {
        // 0x3A registri: arriva fino allo ionizzatore (+0x39) e agli offset (+0x20).
        txRead(addr, uint16_t(curZone) << 8, zoneReadShort ? 32 : 0x3A, T_ZONE_READ);
        break;
      }
      curTask = T_EXTRA;
      extraStep = 0;
      break;
    case T_EXTRA: {
      // Sensore IAQ (0x2100) e uscite (0x2900 + 0x100 × n): lette se presenti, sondate ogni 10 min.
      CentralCache *cc = findCache(addr, true);
      const bool probe = cc && (!cc->probeAt || millis() - cc->probeAt >= 600000UL);
      while (cc && extraStep <= OUTLET_COUNT) {
        const bool present = extraStep == 0 ? cc->iaqPresent : (cc->outletsPresent >> (extraStep - 1)) & 1;
        if (present || probe) break;
        extraStep++;
      }
      if (cc && extraStep <= OUTLET_COUNT) {
        if (extraStep == 0) txRead(addr, 0x2100, 0x21, T_EXTRA);
        else txRead(addr, 0x2900 + 0x100 * (extraStep - 1), 7, T_EXTRA);
        break;
      }
      if (cc && probe) cc->probeAt = millis() | 1;
      curTask = T_ZONES_PRESENT;
      if (++curCentralIdx >= nCentrali) {
        curCentralIdx = 0;
        presencePingDue = true;
        if (millis() - lastSaveMs >= 30000) { saveState(); lastSaveMs = millis(); }
      }
      break;
    }
    default:
      break;
  }
}

static void decodeRead(const AirzoneRtu::Read &req, const uint8_t *data) {
  if (!req.address || req.address > SCAN_MAX) return;
  const uint32_t end = uint32_t(req.start) + req.count;
  auto contains = [&](uint16_t reg, uint16_t count = 1) {
    return reg >= req.start && uint32_t(reg) + count <= end;
  };
  auto get = [&](uint16_t reg) { return readU16(data + 2 * (reg - req.start)); };
  const uint32_t now = millis();
  auto record = [&](RegisterReading &reading, uint16_t reg) {
    if (contains(reg)) reading = {now, get(reg)};
  };
  addCentral(req.address);
  {
    const uint16_t stamp = cacheStamp();
    for (uint16_t i = 0; i < req.count; i++) {
      const uint16_t reg = req.start + i;
      const uint16_t v = readU16(data + 2 * i);
      if (reg < SYS_CACHE_REGS) {
        if (CentralCache *cc = findCache(req.address, true)) cc->sys[reg] = {v, stamp};
      } else if (reg >= 0x2100 && reg < 0x2121) {
        if (CentralCache *cc = findCache(req.address, true)) {
          cc->iaq[reg - 0x2100] = {v, stamp};
          if (reg == 0x2100) cc->iaqPresent = v != 0 && v != 0xFFFF;
        }
      } else if (reg >= 0x2900 && reg < 0x2900 + 0x100 * OUTLET_COUNT) {
        const int n = (reg - 0x2900) >> 8, idx = outletCacheIndex(reg & 0xFF);
        CentralCache *cc = findCache(req.address, true);
        if (cc && idx >= 0) {
          cc->outlet[n][idx] = {v, stamp};
          if ((reg & 0xFF) == 0x06) {
            if (v & 4) cc->outletsPresent &= ~(1 << n);
            else cc->outletsPresent |= 1 << n;
          }
        }
      } else if (reg >= 0x0100 && (reg >> 8) <= MAX_ZONE) {
        const int idx = zoneCacheIndex(reg & 0xFF);
        if (idx >= 0 && zoneCache) zoneCache[(reg >> 8) - 1][idx] = {v, stamp};
      }
    }
  }
  if (req.start < 0x0100) {
    if (busMode == PASSIVO && !replaying &&
        (webserverBus.central == req.address ||
         (!webserverBus.central && (contains(0x002E) || contains(0x0059))))) {
      webserverBus.central = req.address;
      for (uint8_t i = 0; i < 2; i++) record(webserverBus.ip[i], 0x002E + i);
      for (uint8_t i = 0; i < 2; i++) record(webserverBus.gateway[i], 0x004C + i);
      for (uint8_t i = 0; i < 3; i++) record(webserverBus.mac[i], 0x004E + i);
      record(webserverBus.firmware, 0x0059);
      record(webserverBus.connection, 0x008B);
    }
    CentralMasks *settings = findZoneMasks(req.address, true);
    if (settings) {
      record(settings->inputs, 0x000C);
      record(settings->coolingMinimum, 0x0019);
      record(settings->heatingMaximum, 0x001A);
      record(settings->hvacLink, 0x001D);
      record(settings->gatewayErrors, 0x001E);
      record(settings->hvacErrors, 0x0032);
      record(settings->extendedErrors, 0x003E);
    }
    if (contains(0x0003)) {
      if (CentralMasks *masks = findZoneMasks(req.address, true))
        masks->ecoValue = (get(0x0003) >> 2) & 7;
    }
    for (uint8_t bank = 0; bank < 2; bank++) {
      const uint16_t reg = 0x0009 + bank;
      if (!contains(reg)) continue;
      const uint16_t bits = get(reg);
      if (CentralMasks *masks = findZoneMasks(req.address, true))
        masks->banks[bank] = {millis(), bits};
      if (bank == 0) sysZones = bits;
      for (uint8_t bit = 0; bit < 16; bit++) {
        Zone &z = zones[bank * 16 + bit];
        if ((bits >> bit) & 1) {
          if (!z.present) { z.present = true; z.central = req.address; }
        } else if (z.central == req.address) {
          z = {};
          zoneDataMs[bank * 16 + bit] = 0;
          zoneDiagnostics[bank * 16 + bit] = {};
        }
      }
      lastDataMs = millis();
    }
    if (contains(0x0055)) {
      if (CentralMasks *masks = findZoneMasks(req.address, true)) {
        masks->modesAvailable = get(0x0055);
        masks->modesRead = true;
      }
    }
    if (contains(0x006E)) {
      sysRealSp = get(0x006E);
      sysRealSpReadMs = now;
      lastDataMs = millis();
    }
    return;
  }
  const uint8_t zone = req.start >> 8;
  if (zone > MAX_ZONE) return;
  const uint16_t base = uint16_t(zone) << 8;
  const bool status = contains(base);
  const bool setpoint = contains(base + 3);
  const bool master = contains(base + 4);
  const bool temp = contains(base + 8);
  const bool thermostatFw = contains(base + 0x0C);
  const bool name = contains(base + 0x0E, 6);
  const bool led = contains(base + 0x1A);
  const bool humidity = contains(base + 0x1F);
  if (!(status || setpoint || master || temp || thermostatFw || name || led || humidity ||
        contains(base + 9) || contains(base + 0x0A) || contains(base + 0x0D) ||
        contains(base + 0x16))) return;

  Zone &z = zones[zone - 1];
  ZoneDiagnostic &diag = zoneDiagnostics[zone - 1];
  if (z.central != req.address) {
    z = {};
    diag = {};
  }
  z.present = z.online = true;
  z.central = req.address;
  lastDataMs = zoneDataMs[zone - 1] = now;
  record(diag.status, base + 9);
  record(diag.thermostatTemp, base + 0x0A);
  record(diag.errors, base + 0x0D);
  record(diag.radiantStage, base + 0x16);
  if (status) {
    const uint16_t flags = get(base);
    z.power = (flags >> 2) & 1;
    z.mode = (flags >> 8) & 0xF;
    diag.sleepValue = (flags >> 6) & 3;
  }
  if (setpoint) z.setpoint = get(base + 3);
  if (master) {
    const uint16_t flags = get(base + 4);
    diag.configuration = flags;
    z.master = flags & 1;
    diag.antifreeze = flags & 0x10;
    diag.masterReadMs = lastDataMs;
  }
  if (temp) {
    z.temp = get(base + 8);
    diag.temperatureReadMs = lastDataMs;
  }
  if (thermostatFw) {
    diag.thermostatFw = get(base + 0x0C);
    diag.thermostatReadMs = lastDataMs;
  }
  if (humidity) {
    z.hum = get(base + 0x1F);
    diag.humidityReadMs = lastDataMs;
  }
  if (led) {
    diag.ledFlags = get(base + 0x1A);
    diag.ledRead = true;
  }
  if (name) {
    const uint8_t *chars = data + 2 * (base + 0x0E - req.start);
    size_t i = 0;
    while (i < 12 && chars[i]) {
      const char c = chars[i] & 0x7F;
      z.name[i++] = c >= 32 && c < 127 ? c : ' ';
    }
    while (i && z.name[i - 1] == ' ') i--;
    z.name[i] = 0;
  }
}


static bool sharedCommandReady(uint32_t now) {
  return autoMaster && busMode == PASSIVO && altroMasterVisto && !capturing && !replaying &&
         nCentrali == 1 && centraleAddr[0] == 1 && sharedGapCount >= 3 && now - sharedGapAt < 7000;
}

static void finishSharedCommand(SharedCommandStage stage) {
  sharedCommandStage = stage;
  noteCmdResult(cmdActiveId, static_cast<uint8_t>(stage));
  clearCommand();
}

// Prende il prossimo comando dalla coda quando quello attivo è concluso.
static void promoteCommand(uint32_t now) {
  if (cmdPendingOp || !cmdQueueCount || tx.size) return;
  const QueuedCommand &c = cmdQueue[cmdQueueHead];
  cmdQueueHead = (cmdQueueHead + 1) % CMD_QUEUE_CAP;
  cmdQueueCount--;
  cmdPendingOp = c.op; cmdAddr = c.addr; cmdZone = c.zone; cmdReg = c.reg;
  cmdAnd = c.andMask; cmdOr = c.orMask; cmdVal = c.value;
  cmdGeneric = c.generic;
  nameWritePending = c.name;
  memcpy(nameWriteBuf, c.nameBuf, sizeof(nameWriteBuf));
  nameWriteIndex = 0;
  cmdActiveId = sharedCommandId = c.id;
  sharedCommandStarted = false;
  sharedCommandQueuedAt = now;
  sharedCommandStage = SharedCommandStage::Queued;
}

static void observeSharedCommand(const uint8_t *data, size_t size, uint32_t now) {
  if (sharedCommandStage == SharedCommandStage::Waiting) {
    const bool acknowledged = now - sharedCommandSentAt < RESP_TIMEOUT_MS && !(data[1] & 0x80) &&
      AirzoneRtu::matchesResponse(data, size, sharedCommandFrame, sharedCommandSize);
    if (acknowledged && nameWritePending && advanceNameWrite()) {
      sharedNameAckAt = now;
      sharedCommandStage = SharedCommandStage::Queued;
    } else {
      finishSharedCommand(acknowledged ? SharedCommandStage::Acknowledged : SharedCommandStage::Unconfirmed);
    }
    if (acknowledged) return;
  }
  if (sharedCommandStage == SharedCommandStage::Queued && sharedCommandStarted && nameWritePending)
    finishSharedCommand(SharedCommandStage::Unconfirmed);
  // Le transazioni Wi-Fi FC8/0003 del webserver (poll di 0x1000 ogni ~2,6 s) cadono nella
  // pausa dopo 247/248: non interrompono il riconoscimento del ciclo.
  if (sharedPollAt && diagnosticPayload(data, size)) return;
  // This webserver polls addresses 247 and 248 before pausing and starting the next cycle.
  const bool presencePoll = size == 8 && data[1] == 3 && readU16(data + 2) == 0x0030 &&
                            readU16(data + 4) == 1;
  if (sharedPollAt) {
    const bool newCycle = size == 8 && data[0] == 1 && data[1] == 3 &&
                          readU16(data + 2) == 0 && readU16(data + 4) == 80;
    const uint32_t gap = now - sharedPollAt;
    sharedGapCount = newCycle && gap >= 500 && gap <= 2600 ? std::min(int(sharedGapCount) + 1, 3) : 0;
    if (sharedGapCount) sharedGapAt = now;
  }
  sharedPollAt = presencePoll && data[0] == 248 && previousPresencePoll &&
                 now - previousPresencePoll < 350 ? now : 0;
  sharedSlotUsed = false;
  previousPresencePoll = presencePoll && data[0] == 247 ? now : 0;
}

static void sendSharedCommand(uint32_t now) {
  if (busMode == MASTER) return;  // da master il comando passa da masterAdvance()
  if (sharedCommandStage == SharedCommandStage::Waiting && now - sharedCommandSentAt >= RESP_TIMEOUT_MS)
    finishSharedCommand(SharedCommandStage::Unconfirmed);
  if (sharedCommandStage != SharedCommandStage::Queued) return;
  const bool continuingName = sharedCommandStarted && nameWritePending;
  // Il comando attende fino a 20 s una finestra libera tra i poll del webserver Airzone.
  if (!cmdPendingOp || !commandTargetValid() ||
      (!cmdGeneric && !zones[cmdZone - 1].online) || now - sharedCommandQueuedAt >= 20000 ||
      (continuingName && (!sharedCommandReady(now) || !sharedPollAt || now - sharedPollAt > 300))) {
    finishSharedCommand(sharedCommandStarted ? SharedCommandStage::Unconfirmed : SharedCommandStage::NotSent);
    return;
  }
  if (!sharedCommandReady(now) || busSilent()) return;
  if (!sharedPollAt || (continuingName && now - sharedNameAckAt < 18) || !busQuiet()) return;
  if (!continuingName && (sharedSlotUsed || now - sharedPollAt < 25 || now - sharedPollAt > 70)) return;
  uint8_t wire[sizeof(sharedCommandFrame) + 2];
  const size_t size = buildCommand(sharedCommandFrame);
  memcpy(wire, sharedCommandFrame, size);
  const uint16_t crc = AirzoneRtu::crc16(wire, size);
  wire[size] = crc & 0xFF;
  wire[size + 1] = crc >> 8;
  if (!transmit(wire, size + 2)) return;
  passiveRead = {};
  sharedSlotUsed = true;
  sharedCommandSize = size;
  sharedCommandStarted = true;
  sharedCommandSentAt = millis();
  sharedCommandStage = SharedCommandStage::Waiting;
}

// ---- Configurazione Wi-Fi del webserver Airzone dall'ESP32 (FC8/0003, area 0x10xx) ----
// Frame: [01][08][00 03][len16][op][esito][reg16][1F FF 00 02][dati][CRC]; op 00 = lettura,
// 01 = scrittura; len = 8 + byte di dati. La centrale risponde prima con esito 00 (in corso),
// poi alla richiesta ripetuta con esito 01 (fatto; per le letture con i dati).
// 0x1000 = comando in sospeso per il webserver (01 01 riposo, 01 03 cerca reti, 01 04 applica
// la configurazione di 0x1020). 0x1020 = blocco rete: flag, nome[32], BSSID[6], canale,
// password[64], segnale, 3 byte.
enum WsJobStage : uint8_t { WJ_IDLE, WJ_QUEUED, WJ_RUNNING, WJ_DONE, WJ_FAILED };
struct WsStep { uint8_t op; uint16_t reg; uint8_t len; uint8_t data[24]; };
constexpr uint8_t WS_CHUNK = 24;
struct WsJob {
  uint32_t id = 0;
  uint8_t kind = 0;            // 1 lettura comando, 2 cerca reti, 3 applica configurazione
  uint8_t count = 0, idx = 0, tries = 0;
  WsJobStage stage = WJ_IDLE;
  bool waiting = false, fastRetry = false;
  uint32_t startedAt = 0, sentAt = 0, nextAt = 0, replyAt = 0;
  uint8_t result[8] = {};
  char msg[64] = "";
  WsStep steps[8];
};
static WsJob *wsJob = nullptr;           // allocato in setup()
static uint32_t wsJobNextId = 0;
constexpr uint16_t WS_JOB_REPLY_MS = 300;
constexpr uint32_t WS_JOB_TIMEOUT_MS = 150000;
constexpr uint8_t WS_JOB_MAX_TRIES = 10;

static size_t wsBuildFrame(const WsStep &st, uint8_t *f) {
  const uint16_t len = 8 + st.len;
  f[0] = 1; f[1] = 8; f[2] = 0; f[3] = 3;
  f[4] = len >> 8; f[5] = len & 255;
  f[6] = st.op; f[7] = 1;
  f[8] = st.reg >> 8; f[9] = st.reg & 255;
  f[10] = 0x1F; f[11] = 0xFF; f[12] = 0; f[13] = 2;
  if (st.op) memcpy(f + 14, st.data, st.len); else memset(f + 14, 0, st.len);
  return 14 + st.len;
}

static bool wsJobActive() {
  return wsJob && (wsJob->stage == WJ_QUEUED || wsJob->stage == WJ_RUNNING);
}

static void wsJobFinish(WsJobStage stage, const char *msg) {
  wsJob->stage = stage;
  wsJob->waiting = false;
  strlcpy(wsJob->msg, msg, sizeof(wsJob->msg));
}

static void wsSetCommandStep(WsStep &st, uint8_t code) {
  st.op = 1; st.reg = 0x1000; st.len = 4;
  st.data[0] = 1; st.data[1] = code; st.data[2] = 0; st.data[3] = 0;
}

// Prepara gli step che scrivono la rete a 0x1020 e poi chiedono di applicarla.
// Blocco rete (108 byte) scritto a pezzi da 24: un pacchetto lungo con la sua ripetizione
// non sta nella pausa del webserver prima della sua richiesta FC8 e finisce in collisione.
static void wsSetNetworkSteps(const String &ssid, const String &pass) {
  uint8_t block[108] = {};                 // primo byte 0: diventa 1 quando il webserver si collega
  memcpy(block + 1, ssid.c_str(), std::min<size_t>(ssid.length(), 32));
  // BSSID, canale e segnale del punto d'accesso più forte con quel nome nell'ultima ricerca.
  int best = -1;
  for (uint8_t i = 0; wsNets && i < wsNetCount; i++)
    if (ssid == wsNets[i].ssid && (best < 0 || wsNets[i].signal > wsNets[best].signal)) best = i;
  if (best >= 0) {
    memcpy(block + 33, wsNets[best].bssid, 6);
    block[39] = wsNets[best].channel;
    block[104] = wsNets[best].signal;
  }
  memcpy(block + 40, pass.c_str(), std::min<size_t>(pass.length(), 64));
  uint8_t n = 0;
  for (uint8_t off = 0; off < sizeof(block); off += WS_CHUNK) {
    WsStep &st = wsJob->steps[n++];
    st.op = 1;
    st.reg = 0x1020 + off;
    st.len = std::min<uint8_t>(WS_CHUNK, sizeof(block) - off);
    memcpy(st.data, block + off, st.len);
  }
  wsSetCommandStep(wsJob->steps[n++], 4);
  wsJob->count = n;
  wsJob->idx = wsJob->tries = 0;
  memset(block, 0, sizeof(block));
}

// Rete da ridare al webserver: quella memorizzata; altrimenti quella dell'ESP32, ma solo se
// l'indirizzo del webserver è nella stessa sottorete (quindi stava sulla stessa LAN).
static bool wsKnownNetwork(String &ssid, String &pass) {
  if (wsNetSsid.length()) { ssid = wsNetSsid; pass = wsNetPass; return true; }
  const uint32_t mask = uint32_t(WiFi.subnetMask());
  if (!wifiSsid.length() || !uint32_t(wsIP) || !mask ||
      (uint32_t(wsIP) & mask) != (uint32_t(WiFi.localIP()) & mask)) return false;
  ssid = wifiSsid;
  pass = wifiPass;
  return true;
}

// true se il frame è la risposta allo step in corso (gestita qui).
static bool wsJobOnRx(const uint8_t *data, size_t size, uint32_t now) {
  if (!wsJobActive() || !wsJob->waiting || size < 16 || data[0] != 1 || data[1] != 8 ||
      readU16(data + 2) != 3) return false;
  const WsStep &st = wsJob->steps[wsJob->idx];
  if (readU16(data + 4) != 8 + st.len || data[6] != st.op || readU16(data + 8) != st.reg ||
      size != 14u + st.len + 2) return false;
  wsJob->waiting = false;
  if (data[7] != 1) {
    // In corso: ripetere dopo ~480 ms, prima che il webserver faccia la sua richiesta FC8
    // (altrimenti la centrale consegna a lui il risultato e noi ripartiamo da capo).
    wsJob->nextAt = now + 480;
    wsJob->replyAt = now;
    wsJob->fastRetry = true;
    return true;
  }
  wsJob->fastRetry = false;
  if (st.op == 0) memcpy(wsJob->result, data + 14, std::min<size_t>(st.len, sizeof(wsJob->result)));
  wsJob->idx++;
  wsJob->tries = 0;
  wsJob->nextAt = now + 60;
  if (wsJob->idx >= wsJob->count) {
    char m[64];
    if (wsJob->kind == 1)
      snprintf(m, sizeof(m), "comando in sospeso: %02X %02X %02X %02X",
               wsJob->result[0], wsJob->result[1], wsJob->result[2], wsJob->result[3]);
    else strlcpy(m, "inviato alla centrale", sizeof(m));
    wsJobFinish(WJ_DONE, m);
  }
  return true;
}

// Prova a trasmettere lo step corrente. shared = finestra tra i poll del webserver originale.
static bool wsJobSend(uint32_t now) {
  uint8_t f[14 + WS_CHUNK + 2];
  const size_t n = wsBuildFrame(wsJob->steps[wsJob->idx], f);
  const uint16_t crc = AirzoneRtu::crc16(f, n);
  f[n] = crc & 0xFF;
  f[n + 1] = crc >> 8;
  if (!transmit(f, n + 2)) return false;
  wsJob->stage = WJ_RUNNING;
  wsJob->waiting = true;
  wsJob->sentAt = millis();
  wsJob->tries++;
  return true;
}

static void wsJobTick(uint32_t now) {
  if (!wsJobActive()) return;
  if (now - wsJob->startedAt >= WS_JOB_TIMEOUT_MS) {
    wsJobFinish(WJ_FAILED, wsJob->stage == WJ_QUEUED ? "nessuna finestra libera sul bus" :
                                                       "la centrale non ha confermato");
    return;
  }
  if (wsJob->waiting) {
    if (now - wsJob->sentAt < WS_JOB_REPLY_MS) return;
    wsJob->waiting = false;
    wsJob->nextAt = now + 300;
  }
  if (wsJob->tries >= WS_JOB_MAX_TRIES) {
    wsJobFinish(WJ_FAILED, "nessuna risposta valida dalla centrale");
    return;
  }
  if (now < wsJob->nextAt || !busQuiet() || capturing || replaying) return;
  if (busMode == MASTER) {
    if (tx.size) return;
    wsJobSend(now);
    return;
  }
  if (wsJob->fastRetry) {
    const uint32_t exchangeMs = (14 + wsJob->steps[wsJob->idx].len + 2) * 2 * 573 / 1000 + 30;
    const bool fits = busMode == MASTER || !sharedPollAt || now + exchangeMs < sharedPollAt + 680;
    if (now - wsJob->replyAt < 650 && fits) { wsJobSend(now); return; }
    wsJob->fastRetry = false;  // finestra persa: si riparte dalla prossima pausa
  }
  // Condiviso: stessa finestra dei comandi, dopo i poll 247/248 del webserver originale.
  if (!sharedCommandReady(now) || busSilent() || !sharedPollAt || sharedSlotUsed) return;
  if (sharedCommandStage == SharedCommandStage::Waiting) return;
  if (now - sharedPollAt < 25 || now - sharedPollAt > 70) return;
  if (wsJobSend(now)) { sharedSlotUsed = true; passiveRead = {}; }
}

static bool wsJobStart(uint8_t kind, String &err) {
  if (!wsJob) { err = "memoria non disponibile"; return false; }
  if (wsJobActive()) { err = "un'operazione Wi-Fi è già in corso"; return false; }
  if (!centralePresente[1]) { err = "centrale 1 non rilevata"; return false; }
  if (!stockWsPresent()) { err = "webserver Airzone non presente sul bus"; return false; }
  if (busMode != MASTER && !(autoMaster && busMode == PASSIVO)) {
    err = "attiva la modalità automatica o master per inviare sul bus";
    return false;
  }
  wsJob->id = ++wsJobNextId;
  wsJob->kind = kind;
  wsJob->idx = wsJob->tries = 0;
  wsJob->waiting = wsJob->fastRetry = false;
  wsJob->startedAt = wsJob->nextAt = millis();
  memset(wsJob->result, 0, sizeof(wsJob->result));
  wsJob->msg[0] = 0;
  wsJob->stage = WJ_QUEUED;
  return true;
}

#include "wsflow.inc"     // sequenza Wi-Fi del webserver

static void sendJson(int code, const String &body) { server.send(code, "application/json", body); }

static bool wsJobHoldsBus() {
  return wsJobActive() && (wsJob->waiting || int32_t(millis() - wsJob->nextAt) >= 0);
}

static void handleWsProbe() {
  String err;
  if (wsFlowActive()) { sendJson(409, "{\"error\":\"un'operazione Wi-Fi è già in corso\"}"); return; }
  if (!wsJobStart(1, err)) { sendJson(409, "{\"error\":\"" + err + "\"}"); return; }
  wsFlow.id = 0;
  WsStep &st = wsJob->steps[0];
  st.op = 0; st.reg = 0x1000; st.len = 4;
  wsJob->count = 1;
  sendJson(202, "{\"id\":" + String(wsJob->id) + "}");
}

static void handleWsScan() {
  String err;
  if (!wsFlowStart(2, "", "", err)) { sendJson(409, "{\"error\":\"" + err + "\"}"); return; }
  sendJson(202, "{\"id\":" + String(wsJob->id) + "}");
}

static void handleWsConfig() {
  const String ssid = server.arg("ssid"), pass = server.arg("pass");
  if (!ssid.length() || ssid.length() > 32) { sendJson(400, "{\"error\":\"nome rete 1-32 caratteri\"}"); return; }
  if (pass.length() > 63 || (pass.length() && pass.length() < 8)) {
    sendJson(400, "{\"error\":\"password 8-63 caratteri (o vuota per rete aperta)\"}");
    return;
  }
  String err;
  if (!wsFlowStart(3, ssid, pass, err)) { sendJson(409, "{\"error\":\"" + err + "\"}"); return; }
  wsNetRemember(ssid, pass);
  sendJson(202, "{\"id\":" + String(wsJob->id) + "}");
}

static String wsJobJson() {
  if (!wsJob || !wsJob->id) return "null";
  static const char *names[] = {"idle", "queued", "running", "done", "failed"};
  if (wsFlow.id) {                         // sequenza completa: per la pagina è un'operazione sola
    const bool done = wsFlow.sent || (!wsFlowActive() && !wsFlow.failed);
    const bool over = wsFlow.state == WF_NONE || wsFlow.state == WF_CLOSE;
    const char *stage = wsFlow.failed ? "failed" : done ? "done" : "running";
    static const char *phase[] = {"", "attesa del webserver", "ricerca delle reti", "scrittura della rete",
                                  "il webserver si sta collegando", ""};
    const uint8_t step = done ? 6 : wsFlow.state == WF_APPLY ? wsJob->idx : 0;
    return "{\"id\":" + String(wsFlow.id) + ",\"kind\":" + String(wsFlow.kind) + ",\"stage\":\"" + stage +
           "\",\"step\":" + String(step) + ",\"of\":6,\"msg\":\"" + (over ? wsFlow.msg : phase[wsFlow.state]) + "\"}";
  }
  String j = "{\"id\":" + String(wsJob->id) + ",\"kind\":" + String(wsJob->kind) +
             ",\"stage\":\"" + names[wsJob->stage] + "\",\"step\":" + String(wsJob->idx) +
             ",\"of\":" + String(wsJob->count) + ",\"msg\":\"" + wsJob->msg + "\"}";
  return j;
}

static void handleWsNetworks() {
  String j = "{\"age_s\":" + (wsNetsAt ? String((millis() - wsNetsAt) / 1000) : String("null")) +
             ",\"job\":" + wsJobJson() + ",\"networks\":[";
  for (uint8_t i = 0; wsNets && i < wsNetCount; i++) {
    const WsNet &w = wsNets[i];
    if (i) j += ',';
    String name = w.ssid;
    name.replace("\\", "\\\\");
    name.replace("\"", "\\\"");
    char b[18];
    snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", w.bssid[0], w.bssid[1], w.bssid[2],
             w.bssid[3], w.bssid[4], w.bssid[5]);
    j += "{\"ssid\":\"" + name + "\",\"bssid\":\"" + b + "\",\"channel\":" + String(w.channel) +
         ",\"signal\":" + String(w.signal) + "}";
  }
  j += "]}";
  sendJson(200, j);
}

#include "wsspoof.inc"    // schermata Webserver aperta per finta durante una sequenza Wi-Fi

static void processRxFrame(const uint8_t *data, size_t size) {
  POINT(2);
  const uint32_t now = millis();
  if (wsJobOnRx(data, size, now)) return;
  if (busMode == MASTER) {
    if (tx.size && AirzoneRtu::matchesResponse(data, size, tx.data, tx.size)) {
      const bool success = !(data[1] & 0x80);
      if (success && data[1] == 3 && tx.task != T_SCAN)
        decodeRead({tx.data[0], readU16(tx.data + 2), readU16(tx.data + 4)}, data + 3);
      finishTransaction(success);
      return;
    }
    // A valid frame outside our transaction belongs to another device on the bus.
    enterPassive(true);
  }
  observeSharedCommand(data, size, now);
  if (AirzoneRtu::readRequest(data, size)) {
    if (data[1] == 3 && data[0] > 0 && data[0] <= SCAN_MAX) lastForeignPollMs = now;
    if (replaying) {
      // Ignore the response to our replayed read, but yield to another master's request.
      replaying = false;
      replaySay("replay interrotto: richiesta di un altro master");
    }
    altroMasterVisto = true;
    markStockWebserver();
    passiveRead = data[1] == 3 && data[0] <= SCAN_MAX ?
                  AirzoneRtu::Read{data[0], readU16(data + 2), readU16(data + 4)} : AirzoneRtu::Read{};
    passiveReadAt = now;
    return;
  }
  if (now - passiveReadAt < RESP_TIMEOUT_MS &&
      AirzoneRtu::readResponse(data, size, passiveRead)) {
    if (passiveRead.address == 1) wsSpoofObserve(passiveRead.start, passiveRead.count, data, size, now);
    decodeRead(passiveRead, data + 3);
  }
  passiveRead = {};
}

static void consumeFrame(size_t size, bool valid) {
  if (valid) {
    lastValidFrameMs = millis();
    if (busMode == PASSIVO && !replaying) observeWifiFrame(rbuf, size, lastValidFrameMs);
    processRxFrame(rbuf, size);
  }
  else {
    sharedGapCount = 0;
    sharedPollAt = previousPresencePoll = 0;
    if (sharedCommandStage == SharedCommandStage::Waiting ||
        (sharedCommandStage == SharedCommandStage::Queued && sharedCommandStarted))
      finishSharedCommand(SharedCommandStage::Unconfirmed);
    passiveRead = {};
    if (busMode == MASTER && size >= 4) enterPassive();  // frammenti di 1-3 byte: rumore
  }
  noteFrame(rbuf, size, valid);
  if (valid && capturing && !diagnosticPayload(rbuf, size) && capCount < 400 && size <= sizeof(caps[0].d)) {
    CapFrame &c = caps[capCount++];
    c.gap = constrain(millis() - lastFrameEnd, 30UL, 1500UL);
    c.len = size;
    memcpy(c.d, rbuf, size);
  }
  lastFrameEnd = millis();
  rlen -= size;
  memmove(rbuf, rbuf + size, rlen);
}

static void pollBus() {
  POINT(1);
  int budget = 1024;
  if (busSerial.available()) digitalWrite(2, HIGH);
  while (busSerial.available() && budget-- > 0) {
    const int c = busSerial.read();
    if (c < 0) break;
    rbuf[rlen++] = c;
    rawBytes++;
    rxBytesWindow++;
    lastBusByte = lastBusRxMs = millis();
    lastWireUs = micros();
    const size_t size = AirzoneRtu::frameLength(rbuf, rlen);
    if (size) consumeFrame(size, true);
    else if (rlen == sizeof(rbuf)) {
      // Keep any trailing frame after a corrupt prefix or a mid-frame startup.
      size_t skip = 1;
      while (skip < rlen && !AirzoneRtu::frameLength(rbuf + skip, rlen - skip)) skip++;
      if (skip == rlen) skip = rlen / 2;
      consumeFrame(skip, false);
    }
  }
  while (rlen && !busSerial.available() && uint32_t(micros() - lastWireUs) >= FRAME_GAP_US) {
    size_t size = AirzoneRtu::frameLength(rbuf, rlen);
    if (size) consumeFrame(size, true);
    else {
      size_t skip = 1;
      while (skip < rlen && !AirzoneRtu::frameLength(rbuf + skip, rlen - skip)) skip++;
      consumeFrame(skip, false);
    }
  }
}

// ---------- web ----------
static String jsonEscape(const String &s) {
  String escaped;
  escaped.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    const uint8_t c = s[i];
    if (c == '"' || c == '\\') escaped += '\\';
    if (c >= 32) escaped += char(c);
    else {
      char hex[7];
      snprintf(hex, sizeof(hex), "\\u%04x", unsigned(c));
      escaped += hex;
    }
  }
  return escaped;
}

static String ageSeconds(uint32_t now, uint32_t readAt) {
  return readAt ? String((now - readAt) / 1000) : String("null");
}

static bool recentReading(uint32_t now, uint32_t readAt) {
  return readAt && now - readAt < 30000;
}

static String registerNumber(const RegisterReading &reading, uint32_t now,
                             uint16_t mask = 0xFFFF, uint8_t shift = 0) {
  return recentReading(now, reading.readMs) && reading.value != 0xFFFF ?
         String((reading.value & mask) >> shift) : String("null");
}

static const char *registerFlag(const RegisterReading &reading, uint32_t now, uint16_t bit) {
  return recentReading(now, reading.readMs) && reading.value != 0xFFFF ?
         (reading.value & bit ? "true" : "false") : "null";
}

static String temperatureReading(uint16_t value, uint32_t now, uint32_t readAt) {
  if (!recentReading(now, readAt) || value == 0xFFFF || value == 0x8000) return "null";
  return String(int16_t(value));
}

static void appendSystemSetpoint(String &j, uint32_t now) {
  const bool received = recentReading(now, sysRealSpReadMs);
  j += ",\"sys_sp\":" + (received && sysRealSp != 0xFFFF ? String(sysRealSp) : String("null"));
  j += ",\"sys_sp_raw\":" + (received ? String(sysRealSp) : String("null"));
  j += ",\"sys_sp_age_s\":" + ageSeconds(now, sysRealSpReadMs);
}

static void appendWebserverWifi(String &j, uint32_t now) {
  const WebserverBusInfo &info = webserverBus;
  auto usable = [&](const RegisterReading &r) {
    return recentReading(now, r.readMs) && r.value != 0xFFFF;
  };
  char ip[16]{}, gateway[16]{}, mac[18]{}, firmware[8]{};
  auto formatIp = [&](char (&dest)[16], const RegisterReading (&words)[2]) {
    if (usable(words[0]) && usable(words[1]) && (words[0].value || words[1].value))
      snprintf(dest, sizeof(dest), "%u.%u.%u.%u", words[0].value >> 8, words[0].value & 255,
               words[1].value >> 8, words[1].value & 255);
  };
  formatIp(ip, info.ip);
  formatIp(gateway, info.gateway);
  if (usable(info.mac[0]) && usable(info.mac[1]) && usable(info.mac[2]) &&
      (info.mac[0].value || info.mac[1].value || info.mac[2].value)) {
    snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X",
             info.mac[0].value >> 8, info.mac[0].value & 255,
             info.mac[1].value >> 8, info.mac[1].value & 255,
             info.mac[2].value >> 8, info.mac[2].value & 255);
  }
  if (usable(info.firmware) && info.firmware.value)
    snprintf(firmware, sizeof(firmware), "%X.%02X", info.firmware.value >> 8, info.firmware.value & 255);
  auto appendText = [&](const char *key, const char *value) {
    j += "\"";
    j += key;
    j += "\":";
    j += *value ? "\"" + jsonEscape(String(value)) + "\"" : String("null");
    j += ',';
  };
  j += ",\"webserver_wifi\":{";
  appendText("ip", ip);
  appendText("gateway", gateway);
  appendText("mac", mac);
  appendText("firmware", firmware);
  appendText("selected_ssid", info.selectedSsid);
  j += "\"connection_raw\":" + registerNumber(info.connection, now);
  if (wsLink.at) {
    char b[96];
    snprintf(b, sizeof(b), "\"%u.%u.%u.%u\",\"flags\":\"%02X %02X %02X %02X\",\"connected\":%s",
             wsLink.ip[0], wsLink.ip[1], wsLink.ip[2], wsLink.ip[3], wsLink.flags[0], wsLink.flags[1],
             wsLink.flags[2], wsLink.flags[3], wsLink.flags[0] == 1 ? "true" : "false");
    j += ",\"link\":{\"age_s\":" + String((now - wsLink.at) / 1000) + ",\"ip\":" + b + "}";
  } else {
    j += ",\"link\":null";
  }
  j += ",\"scan_frames\":" + String(info.scanFrames) + ",\"save_frames\":" + String(info.saveFrames);
  j += ",\"scan_age_s\":" + ageSeconds(now, info.scanAt);
  j += ",\"save_age_s\":" + ageSeconds(now, info.saveAt);
  j += ",\"events\":[";
  bool first = true;
  const size_t count = sizeof(webserverWifiEvents) / sizeof(webserverWifiEvents[0]);
  for (size_t i = 0; i < count; i++) {
    const WebserverWifiEvent &event = webserverWifiEvents[(wifiEventIndex + count - 1 - i) % count];
    if (!event.at) continue;
    if (!first) j += ',';
    first = false;
    j += "{\"type\":\"" + String(event.kind == 1 ? "scan_result" : event.kind == 2 ? "network_save" : "related") +
         "\",\"age_s\":" + ageSeconds(now, event.at) + ",\"address\":" + String(event.address) +
         ",\"function\":8,\"subfunction\":3,\"payload_bytes\":" + String(event.payloadBytes) +
         ",\"wire_bytes\":" + String(event.wireBytes) + '}';
  }
  j += "]}";
}

static void appendZoneDiagnostic(String &j, size_t i, uint32_t now) {
  const Zone &zone = zones[i];
  const ZoneDiagnostic &diag = zoneDiagnostics[i];
  const CentralMasks *masks = findZoneMasks(zone.central);
  const ZoneMaskSample *mask = masks ? &masks->banks[i / 16] : nullptr;
  j += ",\"configured\":";
  j += mask && mask->readMs ? ((mask->bits >> (i % 16)) & 1 ? "true" : "false") : "null";
  j += ",\"zone_read_age_s\":" + ageSeconds(now, zoneDataMs[i]);
  j += ",\"temperature_age_s\":" + ageSeconds(now, diag.temperatureReadMs);
  j += ",\"humidity_age_s\":" + ageSeconds(now, diag.humidityReadMs);
  j += ",\"restored_from_cache\":";
  j += diag.restored ? "true" : "false";
  j += ",\"thermostat_fw_raw\":";
  j += diag.thermostatReadMs ? String(diag.thermostatFw) : String("null");
  j += ",\"thermostat_fw_age_s\":" + ageSeconds(now, diag.thermostatReadMs);
  j += ",\"controllable\":";
  j += zoneCanControl(i) ? "true" : "false";
  j += ",\"sleep_minutes\":" + (diag.sleepValue <= 3 ? String(diag.sleepValue * 30) : String("null"));
  j += ",\"antifreeze\":";
  j += diag.masterReadMs ? (diag.antifreeze ? "true" : "false") : "null";
  j += ",\"led\":";
  j += zoneHasLed(i) ? ((diag.ledFlags & 8) ? "true" : "false") : "null";
  j += ",\"diagnostics\":{\"probe_temp\":" + temperatureReading(zone.temp, now, diag.temperatureReadMs);
  j += ",\"thermostat_temp\":" + temperatureReading(diag.thermostatTemp.value, now,
                        diag.thermostatTemp.value ? diag.thermostatTemp.readMs : 0);
  j += ",\"radiant_configured\":";
  j += recentReading(now, diag.masterReadMs) && diag.configuration != 0xFFFF ?
       (diag.configuration & 0x200 ? "true" : "false") : "null";
  j += ",\"radiant_demand\":";
  j += registerFlag(diag.status, now, 0x20);
  j += ",\"air_demand\":";
  j += registerFlag(diag.status, now, 0x80);
  j += ",\"radiant_stage_raw\":" + registerNumber(diag.radiantStage, now, 0x0600, 9);
  j += ",\"error_bits\":" + registerNumber(diag.errors, now);
  j += '}';
}

static void appendSystems(String &j, uint32_t now) {
  j += ",\"systems\":[";
  for (int i = 0; i < nCentrali; i++) {
    const uint8_t addr = centraleAddr[i];
    const uint8_t master = systemMasterZone(addr);
    const CentralMasks *settings = findZoneMasks(addr);
    if (i) j += ',';
    j += "{\"central\":" + String(addr);
    j += ",\"master_zone\":" + (master ? String(master) : String("null"));
    j += ",\"mode\":" + (master ? String(zones[master - 1].mode) : String("null"));
    j += ",\"modes\":";
    j += master && supportsSystemMode(settings, 5) ? "[0,5]" : "[]";
    j += ",\"modes_available\":" + (settings && settings->modesRead ? String(settings->modesAvailable) : String("null"));
    {
      // firmware della centrale (0x0011), stessa codifica del webserver: 0x0334 -> 3.34
      const CentralCache *cc = findCache(addr);
      j += ",\"central_fw\":" + (cc && cc->sys[0x11].at ? String(cc->sys[0x11].value) : String("null"));
    }
    j += ",\"eco\":" + (settings && settings->ecoValue <= 4 ? String(settings->ecoValue) : String("null"));
    j += ",\"diagnostics\":{";
    const CentralMasks empty{};
    const CentralMasks &data = settings ? *settings : empty;
    j += "\"inputs_raw\":" + registerNumber(data.inputs, now);
    j += ",\"cooling_min_sp\":" + registerNumber(data.coolingMinimum, now);
    j += ",\"heating_max_sp\":" + registerNumber(data.heatingMaximum, now);
    j += ",\"hvac_link\":";
    j += registerFlag(data.hvacLink, now, 1);
    j += ",\"gateway_fault\":";
    j += registerFlag(data.gatewayErrors, now, 8);
    j += ",\"hvac_error_code\":" + registerNumber(data.hvacErrors, now, 0x00FF);
    j += ",\"hvac_error_extended\":" + registerNumber(data.extendedErrors, now);
    j += "}}";
  }
  j += ']';
}

static void handleDiagnostics() {
  const uint32_t now = millis();
  String j;
  j.reserve(4096);
  j += "{\"schema_version\":1,\"uptime_s\":" + String(now / 1000);
  j += ",\"bus\":{\"role\":\"";
  j += busMode == MASTER ? "master" : "passive";
  j += "\",\"baud\":" + String(BUS_BAUD) + ",\"serial_format\":\"8E1\"";
  j += ",\"rx_bytes_per_s\":" + String(rxRate) + ",\"rx_bytes\":" + String(rawBytes);
  j += ",\"valid_frames\":" + String(crcOk) + ",\"invalid_frames\":" + String(crcBad);
  j += ",\"last_rx_age_s\":" + ageSeconds(now, lastBusRxMs);
  j += ",\"last_valid_frame_age_s\":" + ageSeconds(now, lastValidFrameMs);
  j += ",\"last_data_age_s\":" + ageSeconds(now, lastDataMs);
  j += "},\"zone_masks\":[";
  bool comma = false;
  for (const CentralMasks &masks : zoneMasks) {
    for (int bank = 0; bank < 2; bank++) {
      const ZoneMaskSample &mask = masks.banks[bank];
      if (!mask.readMs) continue;
      if (comma) j += ',';
      comma = true;
      j += "{\"central\":" + String(masks.address) + ",\"first_zone\":" + String(1 + 16 * bank);
      j += ",\"mask\":" + String(mask.bits) + ",\"age_s\":" + ageSeconds(now, mask.readMs) + "}";
    }
  }
  j += "],\"zones\":[";
  comma = false;
  for (size_t i = 0; i < MAX_ZONE; i++) {
    const Zone &zone = zones[i];
    if (!zone.present) continue;
    if (comma) j += ',';
    comma = true;
    j += "{\"number\":" + String(i + 1) + ",\"central\":" + String(zone.central);
    j += ",\"name\":\"" + jsonEscape(String(zone.name)) + "\",\"online\":";
    j += zone.online ? "true" : "false";
    appendZoneDiagnostic(j, i, now);
    j += '}';
  }
  j += ']';
  appendSystems(j, now);
  appendSystemSetpoint(j, now);
  appendWebserverWifi(j, now);
  j += '}';
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

#define FW_VERSION "v9"
// etichetta del firmware per la pagina: "v4 · 2 dic 11:20" (data e ora di compilazione)
static String fwLabel() {
  const char *mesiEn[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  const char *mesiIt[] = {"gen", "feb", "mar", "apr", "mag", "giu", "lug", "ago", "set", "ott", "nov", "dic"};
  String d = __DATE__;                          // "Mmm dd yyyy" (giorno con spazio iniziale se < 10)
  int m = 0;
  for (int i = 0; i < 12; i++) if (d.startsWith(mesiEn[i])) m = i;
  String giorno = d.substring(4, 6);
  giorno.trim();
  return String(FW_VERSION) + " · " + giorno + " " + mesiIt[m] + " " + String(__TIME__).substring(0, 5);
}

// Pagina principale: web/index.html, compressa in gzip da tools/embed_web.py (src/web_gz.h).
// Il browser la decomprime da solo (Content-Encoding) e la tiene in cache (ETag → 304).
static const char FALLBACK_HTML[] PROGMEM = R"FB(<!DOCTYPE html><html lang="it"><head><meta charset="utf-8"><title>Airzone Gateway</title></head><body style="font-family:system-ui;background:#0b0e12;color:#eef2f5;padding:32px"><h2>Airzone Gateway</h2><p>Il pannello viene servito compresso (gzip): aprilo con un browser, oppure con <code>curl --compressed http://192.168.4.1/</code>.</p></body></html>)FB";

static void handleRoot() {
  const String etag = String("\"") + WEB_ETAG + "\"";
  const bool gzipOk = server.hasHeader("Accept-Encoding") && server.header("Accept-Encoding").indexOf("gzip") >= 0;
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("ETag", etag);
  if (!gzipOk) {                              // client che non dichiara gzip: pagina minima di cortesia
    server.send_P(200, "text/html", FALLBACK_HTML);
    return;
  }
  server.setContentLength(WEB_GZ_LEN);
  if (server.hasHeader("If-None-Match") && server.header("If-None-Match") == etag) {
    server.send(304, "text/html", "");         // il browser ha già questa versione: niente da rimandare
    return;
  }
  server.sendHeader("Content-Encoding", "gzip");
  server.send(200, "text/html", "");           // solo intestazioni: il corpo va mandato a blocchi qui sotto
  // handleClient() non restituisce il controllo al loop: nutre il watchdog a ogni blocco.
  // I blocchi partono dritti dalla flash (niente buffer statico: la RAM statica è al limite).
  for (size_t off = 0; off < WEB_GZ_LEN; off += 1024) {
    esp_task_wdt_reset();
    size_t n = std::min((size_t)1024, (size_t)(WEB_GZ_LEN - off));
    if (!server.writeAll(WEB_GZ + off, n)) return;   // client perso
  }
}

// Pagina di aggiornamento via browser (stesso stile del pannello); l'upload vero è in setup()
static const char UPDATE_HTML[] PROGMEM = R"UPD(<!DOCTYPE html><html lang="it"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"><title>Aggiorna firmware · Airzone Gateway</title>
<style>
:root{--bg:#0b0e12;--card:#151b22;--line:rgba(255,255,255,.09);--tx:#eef2f5;--tx2:#a3aeba;--tx3:#7c8996;--ac:#5ee6c0;--ac-ink:#06231b;--bad:#ff6b6b}
*{box-sizing:border-box}body{margin:0;min-height:100vh;display:grid;place-items:center;padding:22px;background:radial-gradient(60vw 60vw at 8% 0%,rgba(94,230,192,.16),transparent 60%),var(--bg);color:var(--tx);font:15px/1.5 Outfit,-apple-system,BlinkMacSystemFont,'SF Pro Display','Segoe UI',Roboto,sans-serif;-webkit-font-smoothing:antialiased}
.c{width:min(100%,460px);background:var(--card);border:1px solid var(--line);border-radius:26px;padding:28px;box-shadow:0 24px 48px -24px rgba(0,0,0,.65)}
h1{margin:0 0 6px;font-size:22px;font-weight:600;letter-spacing:-.01em}p{margin:0 0 18px;color:var(--tx2);font-size:14.5px}p b{color:var(--tx);font-weight:600}
.drop{position:relative;display:block;border:1.5px dashed rgba(255,255,255,.18);border-radius:18px;padding:26px 18px;text-align:center;cursor:pointer;transition:border-color .2s,background .2s}
.drop:hover,.drop.on{border-color:var(--ac);background:rgba(94,230,192,.08)}
.drop input{position:absolute;inset:0;width:100%;opacity:0;cursor:pointer}.drop b{display:block;font-weight:500}.drop small{color:var(--tx3)}
.btn{margin-top:16px;width:100%;padding:14px 18px;border:0;border-radius:14px;background:var(--ac);color:var(--ac-ink);font:600 16px Outfit,system-ui,sans-serif;cursor:pointer;transition:filter .15s,transform .15s,opacity .15s}
.btn:disabled{opacity:.45;cursor:not-allowed}.btn:not(:disabled):hover{filter:brightness(1.06);transform:translateY(-1px)}
.bar{height:8px;border-radius:99px;background:rgba(255,255,255,.07);overflow:hidden;margin-top:16px;opacity:0;transition:opacity .2s}.bar.on{opacity:1}.bar i{display:block;height:100%;width:0;background:var(--ac);transition:width .2s}
.msg{margin-top:16px;padding:12px 14px;border-radius:13px;font-size:14.5px;display:none}.msg.ok{display:block;background:rgba(94,230,192,.12);color:var(--ac)}.msg.err{display:block;background:rgba(255,107,107,.12);color:var(--bad)}
.h{display:block;margin-top:16px}.h a{color:var(--ac);text-decoration:none;font-size:14px}
</style></head><body><main class="c">
<h1>Aggiornamento firmware</h1>
<p>Via WiFi, senza cavo USB. Scegli il file <b>firmware.bin</b>: la scheda lo installa, si riavvia da sola e il pannello si riapre.</p>
<form id="f">
<label class="drop" id="d"><input type="file" name="firmware" accept=".bin" id="fi"><b id="fn">Scegli il file…</b><small>oppure trascinalo qui</small></label>
<div class="bar" id="bar"><i id="fill"></i></div>
<button class="btn" id="go" disabled>Installa</button>
</form>
<div class="msg" id="msg"></div>
<small class="h"><a href="/">&larr; Torna al pannello</a></small>
</main>
<script>
const $=id=>document.getElementById(id),fi=$('fi'),go=$('go'),bar=$('bar'),fill=$('fill'),msg=$('msg'),d=$('d');let tEnd=0;
function pick(){const f=fi.files[0];$('fn').textContent=f?f.name:'Scegli il file…';go.disabled=!f;}
fi.onchange=pick;
d.ondragover=e=>{e.preventDefault();d.classList.add('on');};
d.ondragleave=()=>d.classList.remove('on');
d.ondrop=e=>{e.preventDefault();d.classList.remove('on');if(e.dataTransfer.files.length){fi.files=e.dataTransfer.files;pick();}};
$('f').onsubmit=e=>{
  e.preventDefault();if(!fi.files[0])return;
  const x=new XMLHttpRequest();go.disabled=true;go.textContent='Caricamento…';bar.classList.add('on');msg.className='msg';
  x.upload.onprogress=e=>{if(e.lengthComputable){fill.style.width=Math.round(e.loaded/e.total*100)+'%';if(e.loaded>=e.total&&!tEnd){tEnd=Date.now();setTimeout(()=>{if(x.readyState!=4){go.textContent='Installato · riavvio…';wait();}},20000);}}};
  x.onload=()=>{if(x.status==200){fill.style.width='100%';go.textContent='Installato · riavvio…';msg.className='msg ok';msg.textContent=x.responseText;setTimeout(wait,8000);}else{msg.className='msg err';msg.textContent=x.responseText||('Errore HTTP '+x.status);go.textContent='Riprova';go.disabled=false;}};
  x.onerror=()=>{go.textContent='Installato · riavvio…';setTimeout(wait,8000);};
  x.open('POST','/update');x.send(new FormData($('f')));
};
// la scheda si riavvia: quando /api/state risponde di nuovo, riapre il pannello (tEnd = da quanto aspetta)
function wait(){tEnd=tEnd||Date.now();fetch('/api/state',{cache:'no-store'}).then(r=>r.json()).then(()=>{location.replace('/');}).catch(()=>{if(Date.now()-tEnd>120000){go.textContent='Riprova';go.disabled=false;return;}setTimeout(wait,1000);});}
</script></body></html>)UPD";

static void handleState() {
  String wsLogJson = "";
  for (int i = 0; i < 16; i++) {
    int idx = (welIdx + i) % 16;
    if (wsEventLog[idx].length()) wsLogJson += "\"" + jsonEscape(wsEventLog[idx]) + "\",";
  }
  if (wsLogJson.endsWith(",")) wsLogJson.remove(wsLogJson.length() - 1);

  String j = "{\"busmode\":\"" + String(busMode == MASTER ? "MASTER" : "PASSIVO") + "\"" +
             ",\"altro\":" + String(altroMasterVisto ? "true" : "false") +
             ",\"stock_ws\":" + String(stockWsPresent() ? "true" : "false") +
             ",\"stock_ws_age_s\":" + (stockWsLastMs ? String((millis() - stockWsLastMs) / 1000) : String("null")) +
             ",\"ws_job\":" + wsJobJson() +
             ",\"shared_command_ready\":" + String(sharedCommandReady(millis()) ? "true" : "false") +
             ",\"shared_command_id\":" + String(sharedCommandId) +
             ",\"shared_command_stage\":" + String(static_cast<int>(sharedCommandStage)) +
             ",\"wifi_cap\":" + String(wifiCapCount) +
             ",\"cmd_queue\":" + String(cmdQueueCount + (cmdPendingOp ? 1 : 0)) +
             ",\"cmd_status\":{" + [&]{
               String o;
               auto add = [&](uint32_t id, uint8_t st) { if (!id) return; if (o.length()) o += ','; o += "\"" + String(id) + "\":" + String(st); };
               for (const CommandResult &r : cmdResults) if (r.id != cmdActiveId) add(r.id, r.stage);
               if (cmdPendingOp) add(cmdActiveId, busMode == MASTER ? (tx.size ? CS_WAITING : CS_QUEUED) : static_cast<uint8_t>(sharedCommandStage));
               for (uint8_t i = 0; i < cmdQueueCount; i++) add(cmdQueue[(cmdQueueHead + i) % CMD_QUEUE_CAP].id, CS_QUEUED);
               return o; }() + "}" +
             ",\"shared_power_ready\":" + String(sharedCommandReady(millis()) ? "true" : "false") +
             ",\"shared_power_id\":" + String(sharedCommandId) +
             ",\"shared_power_stage\":" + String(static_cast<int>(sharedCommandStage)) +
             ",\"pending\":" + String(autoMaster && busMode == PASSIVO && !capturing && !replaying ? "true" : "false") +
             ",\"auto_master\":" + String(autoMaster ? "true" : "false") +
             ",\"scan_limit\":" + String(scanLimit) +
             ",\"raw\":" + String(rawBytes) + ",\"frames\":" + String(frames) +
             ",\"crcok\":" + String(crcOk) + ",\"crcbad\":" + String(crcBad) +
             ",\"dataage\":" + String(lastDataMs ? long((millis() - lastDataMs) / 1000) : -1L) +
             ",\"fs_total\":" + String(LittleFS.totalBytes()) +
             ",\"fs_used\":" + String(LittleFS.usedBytes()) +
             ",\"boot_seq\":" + String(rtcBootSeq) +
             ",\"prev_uptime\":" + String((long)(prevSessionValid ? (long)prevUptimeSec : -1L)) +
             ",\"hangs\":" + String(resetHangs) +
             ",\"loophz\":" + String(loopHz) +
             ",\"heap_free\":" + String(ESP.getFreeHeap()) +
             ",\"heap_min\":" + String(ESP.getMinFreeHeap()) +
             ",\"rssi\":" + String(WiFi.RSSI()) +
             ",\"rxrate\":" + String(rxRate) +
             ",\"scan\":" + String(busMode == MASTER && curTask == T_SCAN ? (int)curAddr : -1) +
             ",\"point\":\"" + pointName(curPoint) + "\"" +          // sezione in cui il loop si trova adesso
             ",\"stall\":\"" + (stallRec.magic == STALL_MAGIC ? jsonEscape(stallText(lastResetCode, stallValid && stallRec.bseq == prevBseq)) : String("")) + "\"" +   // ultimo blocco del loop ("" = nessuno)
             ",\"reset_reason\":\"" + lastResetReason + "\"" +
             ",\"reset_code\":" + String(lastResetCode) +
             ",\"rtc_magic\":\"" + String(prevSessionValid ? "a17e1234" : "assente") + "\"" +   // a17e1234 = telemetria della sessione precedente sopravvissuta al reset
             ",\"ip\":\"" + WiFi.localIP().toString() + "\"" +
             ",\"fw\":\"" + fwLabel() + "\"" +
             ",\"wdt_init\":" + String(wdtInitErr) +
             ",\"wdt_ms\":" + String(WDT_TIMEOUT_MS) +
             ",\"wssid\":\"" + jsonEscape(wifiSsid) + "\"" +
             ",\"ws_online\":" + String(wsOnline ? "true" : "false") +
             ",\"ws_lan_state\":\"" + String(!wsLanReady ? "waiting_wifi" :
                  !wsChecked ? "checking" : wsOnline ? "reachable" : "unreachable") + "\"" +
             ",\"ws_bus_poll_age_s\":" + ageSeconds(millis(), lastForeignPollMs) +
             ",\"ws_events\":" + String(wsDropEvents) +
             ",\"ws_checks\":" + String(wsChecks) +
             ",\"ws_last_probe_ok\":" + String(lastWsProbe == PROBE_IDLE ? "null" :
                   lastWsProbe == PROBE_OK ? "true" : "false") +
             ",\"ws_recover\":" + wsRecoverJson(millis()) +
             ",\"ws_lastseen\":" + String(wsLastSeen ? (long)((millis() - wsLastSeen) / 1000) : -1L) +
             ",\"wslog\":[" + wsLogJson + "]" +
             ",\"now\":\"" + clockStr(millis()) + "\"" +
             ",\"crcev\":[" + [&]{ String s=""; for (int i=0;i<8;i++){int k=(ceIdx+i)%8; if (crcEvents[k].length()) s += "\"" + jsonEscape(crcEvents[k]) + "\",";} if (s.endsWith(",")) s.remove(s.length()-1); return s; }() + "]" +
             ",\"capturing\":" + String(capturing ? "true" : "false") +
             ",\"replaying\":" + String(replaying ? "true" : "false") +
             ",\"capcount\":" + String(capCount) +
             ",\"replaylog\":[";
  for (int i = 0; i < 16; i++) {
    int idx = (rlIdx + i) % 16;
    if (replayLog[idx].length()) j += "\"" + jsonEscape(replayLog[idx]) + "\",";
  }
  if (j.endsWith(",")) j.remove(j.length() - 1);
  j += "],\"cent\":[";
  for (int i = 0; i < nCentrali; i++) { j += String(centraleAddr[i]); if (i < nCentrali - 1) j += ","; }
  j += ']';
  appendSystems(j, millis());
  appendSystemSetpoint(j, millis());
  appendWebserverWifi(j, millis());
  j += ",\"lastrx\":\"" + jsonEscape(lastRxDecoded) + "\",\"last\":[";
  for (int i = 0; i < 8; i++) {
    int idx = (lfIdx + i) % 8;
    if (lastFrames[idx].length()) j += "\"" + jsonEscape(lastFrames[idx]) + "\",";
  }
  if (j.endsWith(",")) j.remove(j.length() - 1);
  j += "],\"zone\":[";
  for (int z = 0; z < MAX_ZONE; z++) {
    if (!zones[z].present) continue;
    Zone &zo = zones[z];
    j += String("{\"n\":") + (z + 1) + ",\"power\":" + (zo.power ? "true" : "false") +
         ",\"mode\":" + zo.mode + ",\"sp\":" + zo.setpoint +
         ",\"temp\":" + zo.temp + ",\"hum\":" + zo.hum +
         ",\"online\":" + (zo.online ? "true" : "false") +
         ",\"central\":" + zo.central +
         ",\"master\":" + (zo.master ? "true" : "false") +
         ",\"name\":\"" + jsonEscape(String(zo.name)) + "\"";
    appendZoneDiagnostic(j, z, millis());
    j += "},";
  }
  if (j.endsWith(",")) j.remove(j.length() - 1);
  j += "]}";
  server.send(200, "application/json", j);
}

static bool canQueueCommand(uint8_t addr) {
  if (cmdQueueCount >= CMD_QUEUE_CAP) {
    server.send(409, "text/plain", "coda comandi piena, riprova tra qualche secondo");
    return false;
  }
  if (busMode != MASTER && (!autoMaster || capturing || replaying)) {
    server.send(409, "text/plain", "sola lettura: attiva la modalità automatica per inviare comandi");
    return false;
  }
  if (busMode != MASTER && (addr != 1 || nCentrali > 1)) {
    server.send(409, "text/plain", "in condivisione con il webserver i comandi vanno solo alla centrale 1");
    return false;
  }
  return true;
}

static void acceptCommand(QueuedCommand c, const String &message) {
  c.id = ++cmdNextId;
  cmdQueue[(cmdQueueHead + cmdQueueCount) % CMD_QUEUE_CAP] = c;
  cmdQueueCount++;
  server.send(202, "application/json", "{\"id\":" + String(c.id) + ",\"message\":\"" + jsonEscape(message) + "\"}");
}

static void handleSystemSetting(const String &value, bool eco) {
  const String central = server.arg("central");
  const int addr = central.toInt();
  const int selected = value.toInt();
  if (addr < 1 || addr > SCAN_MAX || central != String(addr) ||
      value != String(selected) ||
      (eco ? (selected < 0 || selected > 4) : (selected != 0 && selected != 5))) {
    server.send(400, "text/plain", "centralina o impostazione non valida");
    return;
  }
  if (!canQueueCommand(addr)) return;
  const uint8_t master = systemMasterZone(addr);
  const CentralMasks *settings = findZoneMasks(addr);
  if (!master || (eco ? (!settings || settings->ecoValue > 4) : !supportsSystemMode(settings, selected))) {
    server.send(409, "text/plain", "zona master o impostazione dell’impianto non confermata");
    return;
  }
  if ((eco ? settings->ecoValue : zones[master - 1].mode) == selected) {
    server.send(200, "text/plain", "impostazione già attiva");
    return;
  }
  QueuedCommand c;
  c.addr = addr;
  c.zone = master;
  c.reg = eco ? 0x0003 : uint16_t(master) << 8;
  c.andMask = eco ? ECO_AND : SYSTEM_MODE_AND;
  c.orMask = uint16_t(selected) << (eco ? 2 : 8);
  c.op = 22;
  acceptCommand(c, "impostazione in coda");
}


// ---- impostazioni avanzate: tutti i campi scrivibili del catalogo registri ----
enum FieldScope : uint8_t { FS_SYSTEM, FS_ZONE, FS_IAQ, FS_OUTLET };
enum FieldKind : uint8_t { FK_BOOL, FK_ENUM, FK_NUMBER, FK_COMMAND };
struct FieldDef { const char *id; FieldScope scope; uint16_t reg; uint8_t lo, hi; FieldKind kind; uint8_t tier; uint16_t max; };
static const FieldDef FIELDS[] = {
  {"system.proportional_opening", FS_SYSTEM, 0x0003, 13, 13, FK_BOOL, 3, 1},
  {"system.auto_dst", FS_SYSTEM, 0x0004, 15, 15, FK_BOOL, 2, 1},
  {"system.centralized_controller", FS_SYSTEM, 0x0007, 0, 0, FK_BOOL, 3, 1},
  {"system.easyzone_mode", FS_SYSTEM, 0x000C, 10, 10, FK_BOOL, 3, 1},
  {"system.relay_o1", FS_SYSTEM, 0x000C, 15, 15, FK_BOOL, 3, 1},
  {"system.relay_o2", FS_SYSTEM, 0x000E, 13, 13, FK_BOOL, 3, 1},
  {"system.cool_setpoint_min", FS_SYSTEM, 0x0019, 0, 15, FK_NUMBER, 2, 400},
  {"system.heat_setpoint_max", FS_SYSTEM, 0x001A, 0, 15, FK_NUMBER, 2, 400},
  {"system.cai_priority", FS_SYSTEM, 0x0038, 13, 13, FK_BOOL, 3, 1},
  {"system.radio_channel", FS_SYSTEM, 0x003C, 3, 3, FK_BOOL, 3, 1},
  {"system.filter_reset", FS_SYSTEM, 0x003C, 8, 8, FK_COMMAND, 3, 1},
  {"system.filter_warning", FS_SYSTEM, 0x003C, 9, 9, FK_BOOL, 3, 1},
  {"system.qadapt", FS_SYSTEM, 0x0048, 0, 2, FK_ENUM, 2, 4},
  {"system.d1_input", FS_SYSTEM, 0x0048, 9, 11, FK_ENUM, 3, 3},
  {"system.standby_cool", FS_SYSTEM, 0x0073, 0, 0, FK_BOOL, 3, 1},
  {"system.standby_heat", FS_SYSTEM, 0x0073, 1, 1, FK_BOOL, 3, 1},
  {"system.filter_hours", FS_SYSTEM, 0x009B, 0, 15, FK_NUMBER, 3, 9999},
  {"zone.basic_mode", FS_ZONE, 0x00, 15, 15, FK_BOOL, 2, 1},
  {"zone.master", FS_ZONE, 0x04, 0, 0, FK_BOOL, 3, 1},
  {"zone.cool_stage", FS_ZONE, 0x16, 5, 6, FK_ENUM, 3, 1},
  {"zone.offset_cool", FS_ZONE, 0x20, 0, 3, FK_NUMBER, 2, 10},
  {"zone.offset_heat", FS_ZONE, 0x20, 4, 7, FK_NUMBER, 2, 10},
  {"zone.ionizer_mode", FS_ZONE, 0x39, 0, 1, FK_ENUM, 2, 2},
  {"iaq.vmc", FS_IAQ, 0x2101, 6, 6, FK_BOOL, 3, 1},
  {"iaq.vent_continuous", FS_IAQ, 0x2101, 7, 7, FK_BOOL, 3, 1},
  {"iaq.leds", FS_IAQ, 0x2101, 8, 8, FK_BOOL, 2, 1},
  {"iaq.factory_reset", FS_IAQ, 0x2101, 9, 9, FK_COMMAND, 3, 1},
  {"iaq.renew_air", FS_IAQ, 0x2101, 12, 12, FK_BOOL, 3, 1},
  {"iaq.free_cooling", FS_IAQ, 0x2101, 14, 14, FK_BOOL, 3, 1},
  {"iaq.vmin", FS_IAQ, 0x2102, 0, 6, FK_NUMBER, 3, 100},
  {"iaq.vmax", FS_IAQ, 0x2102, 7, 13, FK_NUMBER, 3, 100},
  {"iaq.weight_rh", FS_IAQ, 0x210C, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.weight_co2", FS_IAQ, 0x210C, 8, 15, FK_NUMBER, 2, 100},
  {"iaq.weight_tvoc", FS_IAQ, 0x210D, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.weight_pm10", FS_IAQ, 0x210D, 8, 15, FK_NUMBER, 2, 100},
  {"iaq.weight_pm2_5", FS_IAQ, 0x210E, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.weight_t", FS_IAQ, 0x210F, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.heat_delta", FS_IAQ, 0x210F, 8, 11, FK_NUMBER, 2, 15},
  {"iaq.cool_delta", FS_IAQ, 0x210F, 12, 15, FK_NUMBER, 2, 15},
  {"iaq.rh_low_gm", FS_IAQ, 0x2110, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.rh_low_mb", FS_IAQ, 0x2110, 8, 15, FK_NUMBER, 2, 100},
  {"iaq.rh_high_gm", FS_IAQ, 0x2111, 0, 7, FK_NUMBER, 2, 100},
  {"iaq.rh_high_mb", FS_IAQ, 0x2111, 8, 15, FK_NUMBER, 2, 100},
  {"iaq.co2_gm", FS_IAQ, 0x2112, 0, 7, FK_NUMBER, 2, 255},
  {"iaq.co2_mb", FS_IAQ, 0x2112, 8, 15, FK_NUMBER, 2, 255},
  {"iaq.pm2_5_gm", FS_IAQ, 0x2113, 0, 15, FK_NUMBER, 2, 1000},
  {"iaq.pm2_5_mb", FS_IAQ, 0x2114, 0, 15, FK_NUMBER, 2, 1000},
  {"iaq.pm10_gm", FS_IAQ, 0x2115, 0, 7, FK_NUMBER, 2, 255},
  {"iaq.pm10_mb", FS_IAQ, 0x2115, 8, 15, FK_NUMBER, 2, 255},
  {"iaq.tvoc_gm", FS_IAQ, 0x2116, 0, 7, FK_NUMBER, 2, 255},
  {"iaq.tvoc_mb", FS_IAQ, 0x2116, 8, 15, FK_NUMBER, 2, 255},
  {"iaq.hum_control", FS_IAQ, 0x2119, 11, 11, FK_BOOL, 3, 1},
  {"iaq.renew_interval", FS_IAQ, 0x211F, 0, 7, FK_NUMBER, 3, 255},
  {"iaq.renew_work_time", FS_IAQ, 0x211F, 8, 15, FK_NUMBER, 3, 255},
  {"outlet.zone", FS_OUTLET, 0x00, 0, 7, FK_NUMBER, 3, 32},
  {"outlet.heat_stage", FS_OUTLET, 0x01, 4, 4, FK_BOOL, 3, 1},
  {"outlet.cool_stage", FS_OUTLET, 0x01, 5, 5, FK_BOOL, 3, 1},
  {"outlet.fancoil", FS_OUTLET, 0x01, 6, 6, FK_BOOL, 3, 1},
};
constexpr size_t FIELD_COUNT = sizeof(FIELDS) / sizeof(FIELDS[0]);

static const FieldDef *findField(const String &id) {
  for (const FieldDef &f : FIELDS) if (id == f.id) return &f;
  return nullptr;
}
static uint16_t fieldMask(const FieldDef &f) {
  return uint16_t(((1UL << (f.hi - f.lo + 1)) - 1) << f.lo);
}
// Registro in cache del campo, per centrale e zona/uscita (n). nullptr = non disponibile.
static const CachedReg *fieldCache(const FieldDef &f, uint8_t central, uint8_t n) {
  const CentralCache *cc = findCache(central);
  switch (f.scope) {
    case FS_SYSTEM: return cc && f.reg < SYS_CACHE_REGS ? &cc->sys[f.reg] : nullptr;
    case FS_IAQ: return cc ? &cc->iaq[f.reg - 0x2100] : nullptr;
    case FS_OUTLET: {
      const int idx = outletCacheIndex(f.reg);
      return cc && n >= 1 && n <= OUTLET_COUNT && idx >= 0 ? &cc->outlet[n - 1][idx] : nullptr;
    }
    case FS_ZONE: {
      const int idx = zoneCacheIndex(f.reg);
      return zoneCache && n >= 1 && n <= MAX_ZONE && idx >= 0 ? &zoneCache[n - 1][idx] : nullptr;
    }
  }
  return nullptr;
}
static void appendFieldValues(String &j, FieldScope scope, uint8_t central, uint8_t n) {
  j += '{';
  bool first = true;
  for (const FieldDef &f : FIELDS) {
    if (f.scope != scope) continue;
    if (!first) j += ',';
    first = false;
    const CachedReg *r = fieldCache(f, central, n);
    j += "\"" + String(f.id) + "\":";
    if (r && cacheFresh(*r)) j += String((r->value & fieldMask(f)) >> f.lo);
    else j += "null";
  }
  j += '}';
}

static void handleFields() {
  const uint8_t central = nCentrali ? centraleAddr[0] : 1;
  const CentralCache *cc = findCache(central);
  String j = "{\"central\":" + String(central) + ",\"defs\":[";
  for (size_t i = 0; i < FIELD_COUNT; i++) {
    const FieldDef &f = FIELDS[i];
    if (i) j += ',';
    j += "{\"id\":\"" + String(f.id) + "\",\"kind\":" + String(f.kind) + ",\"tier\":" + String(f.tier) +
         ",\"max\":" + String(f.max) + ",\"reg\":" + String(f.reg) + ",\"bits\":\"" + String(f.lo) +
         (f.hi != f.lo ? "-" + String(f.hi) : String("")) + "\"}";
  }
  j += "],\"system\":";
  appendFieldValues(j, FS_SYSTEM, central, 0);
  j += ",\"zones\":[";
  bool first = true;
  for (uint8_t z = 1; z <= MAX_ZONE; z++) {
    if (!zones[z - 1].present || zones[z - 1].central != central || !zoneCanControl(z - 1)) continue;
    if (!first) j += ',';
    first = false;
    j += "{\"n\":" + String(z) + ",\"name\":\"" + jsonEscape(zones[z - 1].name) + "\",\"values\":";
    appendFieldValues(j, FS_ZONE, central, z);
    j += '}';
  }
  j += "],\"iaq\":";
  if (cc && cc->iaqPresent) appendFieldValues(j, FS_IAQ, central, 0);
  else j += "null";
  j += ",\"outlets\":[";
  first = true;
  for (uint8_t n = 1; n <= OUTLET_COUNT; n++) {
    if (!cc || !((cc->outletsPresent >> (n - 1)) & 1)) continue;
    if (!first) j += ',';
    first = false;
    j += "{\"n\":" + String(n) + ",\"values\":";
    appendFieldValues(j, FS_OUTLET, central, n);
    j += '}';
  }
  // Modi disponibili (0x0055, bit n = modo n: 5 caldo, 9 freddo, 3 ventilazione, 6 deumidifica):
  // la pagina li usa per separare i parametri che l'impianto non usa.
  const CentralMasks *modes = findZoneMasks(central);
  j += "],\"modes_available\":" + (modes && modes->modesRead ? String(modes->modesAvailable) : String("null"));
  j += ",\"probe_age_s\":" + (cc && cc->probeAt ? String((millis() - cc->probeAt) / 1000) : String("null")) + "}";
  server.send(200, "application/json", j);
}

static void handleFieldCommand() {
  const FieldDef *f = findField(server.arg("id"));
  const String value = server.arg("v");
  const long v = value.toInt();
  if (!f) { server.send(400, "text/plain", "campo sconosciuto"); return; }
  if (value != String(v) || v < 0 || v > f->max || (f->kind == FK_COMMAND && v != 1)) {
    server.send(400, "text/plain", "valore fuori intervallo");
    return;
  }
  const uint8_t central = nCentrali ? centraleAddr[0] : 0;
  if (!central) { server.send(409, "text/plain", "nessuna centrale sul bus"); return; }
  QueuedCommand c;
  c.addr = central;
  const int n = server.arg("z").toInt();
  if (f->scope == FS_ZONE) {
    if (n < 1 || n > MAX_ZONE || !zones[n - 1].present || !zoneCanControl(n - 1)) {
      server.send(400, "text/plain", "zona non controllabile");
      return;
    }
    c.addr = zones[n - 1].central;
    c.zone = n;
    c.reg = uint16_t(n) << 8 | f->reg;
  } else {
    c.generic = true;
    c.reg = f->reg;
    if (f->scope == FS_OUTLET) {
      if (n < 1 || n > OUTLET_COUNT) { server.send(400, "text/plain", "uscita non valida"); return; }
      c.reg = 0x2900 + 0x100 * (n - 1) + f->reg;
    }
  }
  if (!canQueueCommand(c.addr)) return;
  if (f->lo == 0 && f->hi == 15) {
    c.op = 6;
    c.value = v;
  } else {
    c.op = 22;
    c.andMask = ~fieldMask(*f);
    c.orMask = uint16_t(v << f->lo) & fieldMask(*f);
  }
  acceptCommand(c, String(f->id) + " in coda");
}

static void handleWifiCapture() {
  // Senza full=1 i byte oltre l'intestazione restano nascosti (possono contenere la password).
  const bool full = server.arg("full") == "1";
  String j = "{\"count\":" + String(wifiCapCount) + ",\"full\":" + (full ? "true" : "false") + ",\"frames\":[";
  for (uint8_t i = 0; wifiCap && i < wifiCapCount; i++) {
    const WifiCapFrame &f = wifiCap[(wifiCapHead + i) % WIFI_CAP_CAP];
    if (i) j += ',';
    j += "{\"ms\":" + String(f.ms) + ",\"len\":" + String(f.len) + ",\"declared\":" +
         String(f.len >= 6 ? readU16(f.d + 4) : 0) + ",\"hex\":\"";
    const uint8_t shown = full ? f.len : std::min<uint8_t>(f.len, 8);
    for (uint8_t k = 0; k < shown; k++) {
      char h[4];
      snprintf(h, sizeof(h), k ? " %02X" : "%02X", f.d[k]);
      j += h;
    }
    if (shown < f.len) j += " …";
    j += "\"}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

static void handleCmd() {
  String op = server.arg("op");
  const String value = server.arg("v");
  if (op == "system-mode" || op == "eco") {
    handleSystemSetting(value, op == "eco");
    return;
  }
  if (op == "field") {
    handleFieldCommand();
    return;
  }
  QueuedCommand c;
  int z = server.arg("z").toInt();
  int v = value.toInt();
  if (z < 1 || z > MAX_ZONE || !zones[z - 1].present) { server.send(400, "text/plain", "zona non presente"); return; }
  if (!zoneCanControl(z - 1)) {
    const char *reason = zoneDiagnostics[z - 1].thermostatReadMs ?
                         "zona disabilitata: firmware del termostato a zero" :
                         "in attesa di leggere il firmware del termostato";
    server.send(409, "text/plain", reason);
    return;
  }
  uint8_t a = zones[z - 1].central;
  if (!canQueueCommand(a)) return;
  if (busMode == PASSIVO && !zones[z - 1].online) {
    server.send(409, "text/plain", "zona in attesa di dati dal bus");
    return;
  }
  uint16_t base = z * 0x100;
  c.zone = z;
  if (op == "6") {
    c.op = 6; c.addr = a;
    c.reg = base + 3; c.value = v;
  } else if (op == "power" || op == "16p" || op == "6m" || op == "6off") {
    if ((op == "power" || op == "16p") && value != "0" && value != "1") {
      server.send(400, "text/plain", "accensione: usa 0 o 1");
      return;
    }
    if (op == "6m" && v != zones[z - 1].mode) {
      server.send(409, "text/plain", "usa il comando di modalità dell’impianto");
      return;
    }
    const bool on = op == "6m" || ((op == "power" || op == "16p") && v == 1);
    // L'app Airzone modifica solo il bit di accensione della zona.
    c.op = 22; c.addr = a; c.reg = base;
    c.andMask = 0xFFFB;
    c.orMask = on ? 0x0004 : 0x0000;
  } else if (op == "sleep" || op == "antifreeze" || op == "led") {
    const bool sleep = op == "sleep";
    if (value != String(v) || v < 0 || (sleep ? v > 90 || v % 30 : v > 1)) {
      server.send(400, "text/plain", "valore non valido");
      return;
    }
    if (op == "led" && !zoneHasLed(z - 1)) {
      server.send(409, "text/plain", "Stato LED disponibile per il termostato Lite cablato");
      return;
    }
    c.addr = a;
    c.reg = base + (sleep ? 0 : op == "antifreeze" ? 4 : 0x1A);
    c.andMask = sleep ? 0xFF3F : op == "antifreeze" ? 0xFFEF : 0xFFF7;
    c.orMask = sleep ? (v / 30) << 6 : v * (op == "antifreeze" ? 16 : 8);
    c.op = 22;
  } else if (op == "name") {
    // L'app scrive sei registri singoli e riempie con zeri i caratteri rimanenti.
    String nm = server.arg("name");
    nm.trim();
    if (!nm.length() || nm.length() > sizeof(c.nameBuf)) {
      server.send(400, "text/plain", "il nome deve avere da 1 a 12 caratteri");
      return;
    }
    for (size_t i = 0; i < nm.length(); i++) {
      if (uint8_t(nm[i]) < 32 || uint8_t(nm[i]) > 126) {
        server.send(400, "text/plain", "usa caratteri ASCII nel nome della zona");
        return;
      }
    }
    memset(c.nameBuf, 0, sizeof(c.nameBuf));
    memcpy(c.nameBuf, nm.c_str(), nm.length());
    c.op = 6; c.addr = a;
    c.reg = base + 0x000E;
    c.name = true;
    acceptCommand(c, "rinomina in coda: " + nm);
    return;
  } else if (op == "16m") {
    server.send(409, "text/plain", "usa il comando di modalità dell’impianto");
    return;
  } else { server.send(400, "text/plain", "op sconosciuta"); return; }
  acceptCommand(c, "comando in coda");
}

static void handleMode() {
  const String mode = server.arg("m");
  if (mode != "auto" && mode != "master" && mode != "passivo") {
    server.send(400, "text/plain", "modalità non valida");
    return;
  }
  autoMaster = mode != "passivo";
  if (!autoMaster) {
    enterPassive();
    replaying = false;
  }
  prefs.begin("cfg", false);
  prefs.putBool("auto", autoMaster);
  prefs.end();
  server.send(200, "text/plain", "ok");
}

static void handleLog() {
  uint32_t from = (uint32_t)server.arg("from").toInt();
  int maxn = server.arg("max").toInt();
  if (maxn <= 0 || maxn > 400) maxn = 200;
  uint32_t oldest = logSeq - logCount;         // primo seq presente nel ring
  uint32_t newest = logSeq;                    // prossimo seq da assegnare
  const uint32_t first = std::max(from, oldest);
  const uint32_t limit = std::min(newest, first + uint32_t(maxn));
  String chunk = "{\"total\":" + String(newest) + ",\"oldest\":" + String(oldest) +
                 ",\"newest\":" + String(newest) + ",\"log\":[";
  chunk.reserve(2048);
  server.chunkResponseBegin("application/json");
  bool firstEntry = true;
  for (uint32_t seq = first; seq < limit && server.client().connected(); seq++) {
    // Il polling fra i blocchi può far avanzare il ring. Evita record sovrascritti.
    const LogEntry &e = logBuf[seq % LOG_CAP];
    if (e.seq != seq) continue;
    char hexbuf[3 * sizeof(e.d) + 1]{};
    int pos = 0;
    for (uint8_t k = 0; k < e.len; k++)
      pos += snprintf(hexbuf + pos, sizeof(hexbuf) - pos, "%02X%s", e.d[k], k + 1 < e.len ? " " : "");
    char line[400];
    snprintf(line, sizeof(line),
      "%s{\"n\":%lu,\"ms\":%lu,\"tx\":%s,\"addr\":%u,\"func\":%u,\"len\":%u,"
      "\"wire_len\":%u,\"redacted\":%s,\"hex\":\"%s\"}",
      firstEntry ? "" : ",", (unsigned long)e.seq, (unsigned long)e.ms, e.tx ? "true" : "false",
      unsigned(e.len ? e.d[0] : 0), unsigned(e.len > 1 ? e.d[1] : 0), unsigned(e.len),
      unsigned(e.meta & ~LOG_REDACTED), e.meta & LOG_REDACTED ? "true" : "false", hexbuf);
    firstEntry = false;
    chunk += line;
    if (chunk.length() >= 1400) {
      server.chunkWrite(chunk.c_str(), chunk.length());
      chunk = "";
      esp_task_wdt_reset();
      pollBus();
      POINT(3);
    }
  }
  chunk += "]}";
  server.chunkWrite(chunk.c_str(), chunk.length());
  server.chunkResponseEnd();
}

static void handleSave() {
  File f = LittleFS.open("/frames_export.json", "w");
  if (!f) { server.send(500, "text/plain", "errore apertura file su flash"); return; }
  uint32_t oldest = logSeq - logCount;
  f.print("{\"total\":"); f.print(logSeq);
  f.print(",\"oldest\":"); f.print(oldest);
  f.print(",\"newest\":"); f.print(logSeq);
  f.print(",\"log\":[");
  int emitted = 0;
  for (int i = 0; i < logCount; i++) {
    if ((i & 31) == 0) esp_task_wdt_reset();   // scrittura flash lunga: tieni vivo il watchdog
    LogEntry &e = logBuf[(logHead + LOG_CAP - logCount + i) % LOG_CAP];
    char hexbuf[220]{}; int p = 0;
    for (int k = 0; k < e.len && p < (int)sizeof(hexbuf) - 4; k++)
      p += snprintf(hexbuf + p, sizeof(hexbuf) - p, "%02X%s", e.d[k], k < e.len - 1 ? " " : "");
    if (emitted) f.print(",");
    f.print("{\"n\":"); f.print(e.seq);
    f.print(",\"ms\":"); f.print(e.ms);
    f.print(",\"tx\":"); f.print(e.tx ? "true" : "false");
    f.print(",\"addr\":"); f.print(e.len ? e.d[0] : 0);
    f.print(",\"func\":"); f.print(e.len > 1 ? e.d[1] : 0);
    f.print(",\"len\":"); f.print(e.len);
    f.print(",\"wire_len\":"); f.print(e.meta & ~LOG_REDACTED);
    f.print(",\"redacted\":"); f.print(e.meta & LOG_REDACTED ? "true" : "false");
    f.print(",\"hex\":\""); f.print(hexbuf); f.print("\"}");
    emitted++;
  }
  f.print("]}");
  f.close();
  server.send(200, "application/json", "{\"salvati\":" + String(emitted) + "}");
}

static void handleDownload() {
  File f = LittleFS.open("/frames_export.json", "r");
  if (!f) { server.send(404, "text/plain", "nessun file: premi Salva prima"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=airzone_frames.json");
  server.setContentLength(f.size());
  server.send(200, "application/json", "");
  // invio manuale a blocchi: streamFile() bloccherebbe il loop (e il watchdog) con un client lento
  static uint8_t buf[2048];
  int n;
  while ((n = f.read(buf, sizeof buf)) > 0) {
    esp_task_wdt_reset();
    if (!server.writeAll(buf, n)) break;      // client perso
  }
  f.close();
}

static void handleScan() {
  if (busMode != MASTER) {
    server.send(409, "text/plain", "scansione disponibile quando il gateway è master");
    return;
  }
  scanRequested = true;
  server.send(200, "text/plain", "scansione in coda (1..250)");
}

// ---------- test del MAX485 ----------
// L'eco del nostro segnale nasce DENTRO il modulo (driver → A/B → ricevitore → RO): dice se il percorso
// ESP32 → DI → driver → ricevitore → RO → ESP32 è intatto, a prescindere da centrale e webserver.
static void handleSelfTest() {
  if (busMode != PASSIVO || capturing || replaying || !busSilent()) {
    server.send(409, "application/json", "{\"verdict\":\"Test disponibile a bus libero e in ascolto\"}");
    return;
  }
  passiveRead = {};
  digitalWrite(pinDERE, LOW);                              // driver spento, ricevitore acceso
  int hiIdle = 0;                                          // linea a riposo: alta al 100% = bus fermo e pulito
  for (int i = 0; i < 200; i++) { hiIdle += gpio_get_level((gpio_num_t)pinRX); delayMicroseconds(200); }
  if (!busSilent() || hiIdle < 180) {
    server.send(409, "application/json", "{\"verdict\":\"Linea attiva o instabile. Test interrotto.\"}");
    return;
  }
  digitalWrite(pinDERE, HIGH);                             // driver acceso, nessun dato: DI idle = linea alta
  int dePin = gpio_get_level((gpio_num_t)pinDERE);
  int hiDrv = 0;
  for (int i = 0; i < 100; i++) { hiDrv += gpio_get_level((gpio_num_t)pinRX); delayMicroseconds(200); }
  static const uint8_t pat[4] = {0x55, 0x55, 0x55, 0x55};  // indirizzo 0x55 + funzione inesistente: innocuo
  busSerial.write(pat, 4);
  busSerial.flush();
  digitalWrite(pinDERE, LOW);
  uint8_t got[32]; int n = 0;
  uint32_t t = millis();
  while (millis() - t < 60) {
    while (busSerial.available() && n < 32) got[n++] = busSerial.read();
    delay(1);
  }
  // rumore a riposo: 300ms senza trasmettere
  uint8_t nz[32]; int nn = 0, noise = 0;
  uint32_t t2 = millis();
  while (millis() - t2 < 300) {
    while (busSerial.available()) { uint8_t b = busSerial.read(); if (nn < 32) nz[nn++] = b; noise++; }
    delay(1);
  }
  int match = 0;
  for (int i = 0; i < n && i < 4; i++) if (got[i] == pat[i]) match++;
  char hb[3];
  String eh = "", nh = "";
  for (int i = 0; i < n; i++) { snprintf(hb, sizeof hb, "%02X", got[i]); if (eh.length()) eh += ' '; eh += hb; }
  for (int i = 0; i < nn; i++) { snprintf(hb, sizeof hb, "%02X", nz[i]); if (nh.length()) nh += ' '; nh += hb; }
  String verdict;
  if (n == 4 && match == 4) verdict = "✅ MAX485 funziona: l'eco del nostro segnale torna perfetta";
  else if (n > 0) verdict = "⚠️ MAX485 trasmette ma l'eco è rovinata: controlla i fili A/B e i collegamenti del modulo";
  else verdict = "❌ Nessuna eco: il modulo MAX485 non riceve il nostro segnale — controlla DI (da GPIO" + String(pinTX) +
                 "), DE (GPIO" + String(pinDERE) + "), RO (verso GPIO" + String(pinRX) + "), alimentazione 5V e GND";
  if (hiIdle < 180) verdict += " · linea a riposo instabile o bassa";
  if (noise > 0) verdict += " · rumore o traffico sul bus a riposo (" + String(noise) + " byte)";
  lastBusByte = millis();
  lastWireUs = micros();
  String j = "{\"idle_hi\":" + String(hiIdle / 2) + ",\"drv_hi\":" + String(hiDrv) +
             ",\"de_pin\":" + String(dePin) + ",\"echo_n\":" + String(n) + ",\"echo_hex\":\"" + eh + "\"" +
             ",\"noise_n\":" + String(noise) + ",\"noise_hex\":\"" + nh + "\"" +
             ",\"verdict\":\"" + jsonEscape(verdict) + "\"}";
  server.send(200, "application/json", j);
}

static void handleRec() {
  String on = server.arg("on");
  if (on == "1") {
    enterPassive();
    capCount = 0; capturing = true; replaying = false;
    lastFrameEnd = millis();
    replaySay("registrazione avviata (passivo)");
  } else {
    capturing = false;
    if (replaying) { replaying = false; replaySay("replay interrotto a frame " + String(replayIdx)); }
    saveCapture();
    replaySay("registrazione fermata: " + String(capCount) + " frame catturati e salvati");
  }
  server.send(200, "text/plain", capturing ? "registrazione in corso" : "registrati " + String(capCount));
}

static void handleReplay() {
  if (capCount == 0) { server.send(400, "text/plain", "nessun frame registrato"); return; }
  if (busMode != PASSIVO || !busSilent()) {
    server.send(409, "text/plain", "replay disponibile in ascolto dopo 5 s di silenzio");
    return;
  }
  for (int i = 0; i < capCount; i++) {
    const CapFrame &frame = caps[i];
    if (frame.len > sizeof(frame.d) || !AirzoneRtu::validCrc(frame.d, frame.len) ||
        diagnosticPayload(frame.d, frame.len)) {
      server.send(409, "text/plain", "questa cattura contiene frame non adatti al replay; registra di nuovo");
      return;
    }
  }
  capturing = false;
  replaying = true; replayIdx = 0; lastReplayStep = millis();
  replaySay("replay avviato: " + String(capCount) + " frame");
  server.send(200, "text/plain", "replay avviato");
}

static void handleRecClear() {
  capturing = false; replaying = false; capCount = 0;
  replaySay("buffer replay cancellato");
  server.send(200, "text/plain", "cancellato");
}

static void handleWifi() {
  String s = server.arg("ssid"), p = server.arg("pass");
  if (s.length() < 1 || s.length() > 32 || p.length() > 64) { server.send(400, "text/plain", "ssid/pass non validi"); return; }
  if (!prefs.begin("wifi", false)) { server.send(500, "text/plain", "memoria Wi-Fi non disponibile"); return; }
  prefs.putString("ssid", s);
  prefs.putString("pass", p);
  prefs.end();
  server.send(200, "text/plain", "salvato — riavvio e riconnessione alla nuova rete");
  delay(500);
  ESP.restart();
}

static void startWifiScan() {
  if (WiFi.scanComplete() != WIFI_SCAN_RUNNING && WiFi.scanNetworks(true, false, false, 120) == WIFI_SCAN_FAILED) {
    server.send(503, "text/plain", "scansione non avviata");
    return;
  }
  server.send(202, "application/json", "{\"scanning\":true}");
}

static void handleWifiScan() {
  const int count = WiFi.scanComplete();
  server.sendHeader("Cache-Control", "no-store");
  if (count == WIFI_SCAN_RUNNING) {
    server.send(200, "application/json", "{\"scanning\":true}");
    return;
  }
  if (count == WIFI_SCAN_FAILED) { server.send(503, "text/plain", "scansione non disponibile"); return; }
  String j = "{\"scanning\":false,\"networks\":[";
  j.reserve(1600);
  String unique[20];
  uint8_t listed = 0;
  for (int i = 0; i < count && listed < 20; i++) {
    const String name = WiFi.SSID(i);
    if (!name.length() || std::find(unique, unique + listed, name) != unique + listed) continue;
    if (listed) j += ',';
    unique[listed++] = name;
    j += "{\"ssid\":\"" + jsonEscape(name) + "\",\"rssi\":" + String(WiFi.RSSI(i));
    j += WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? ",\"open\":true}" : ",\"open\":false}";
  }
  j += "]}";
  server.send(200, "application/json", j);
}

static bool stationServicesStarted = false;

static void startStationServices() {
  if (stationServicesStarted || WiFi.status() != WL_CONNECTED) return;
  stationServicesStarted = true;
  configTzTime("CET-1CEST,M3.5.0,M10.5.0/3", "it.pool.ntp.org", "time.cloudflare.com", "pool.ntp.org");
  MDNS.begin("airzone-sniffer");
  ArduinoOTA.setHostname("airzone-sniffer");
  // upload via protocollo ArduinoOTA (porta 3232): il transfer gira tutto dentro ArduinoOTA.handle()
  // → nutre il watchdog a ogni blocco, altrimenti il riavvio spezza l'upload
  ArduinoOTA.onProgress([](unsigned int, unsigned int) { esp_task_wdt_reset(); });
  ArduinoOTA.onEnd([]() { esp_task_wdt_reset(); });
  ArduinoOTA.begin();
  Serial.printf("[wifi] IP: %s — OTA attivo\n", WiFi.localIP().toString().c_str());
}

#include "stats.inc"     // statistiche dei termostati (cicli di calore, totali giornalieri)
#include "ha_mqtt.inc"   // Home Assistant via MQTT

void setup() {
  Serial.begin(115200);
  zoneDiagnostics = std::make_unique<ZoneDiagnostic[]>(MAX_ZONE);
  // watchdog hardware sul loop: se loop() resta bloccato troppo a lungo la scheda si resetta da sola.
  // ⚠️ il loopTask viene iscritto SOLO a fine setup(), e durante upload OTA / scritture flash il
  // watchdog va "nutrito" (esp_task_wdt_reset) altrimenti ammazza l'upload: è il bug del 2 dic.
  esp_task_wdt_config_t wdtcfg = {
    .timeout_ms = WDT_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true,
  };
  wdtInitErr = esp_task_wdt_init(&wdtcfg);                 // ESP_OK = nostra config applicata
  if (wdtInitErr == ESP_ERR_INVALID_STATE)                 // già inizializzato dal sistema → ri-configura
    wdtInitErr = esp_task_wdt_reconfigure(&wdtcfg);
  // leggi la telemetria della sessione precedente (memoria RTC .noinit: sopravvive a EN, sw, watchdog)
  int rr = esp_reset_reason();
  lastResetCode = rr;
  lastResetReason = "[" + String(rr) + "] " + resetName(rr);
  if (rtcMagic == RTC_MAGIC && rtcBootSeq < 100000) {   // 100000 riavvii sono impossibili: oltre è spazzatura
    prevSessionValid = true;
    prevUptimeSec = rtcUptimeSec;
  } else {                                 // corrente mancata: la memoria RTC contiene spazzatura → riparti da zero
    prevSessionValid = false;
    rtcBootSeq = 0;
    rtcHangs = 0;
    rtcUptimeSec = 0;
    stallRec.magic = 0;
  }
  // reset anomali: panic(4), watchdog(5,6,7), brownout(9), lockup(15). Il riavvio sw (3) è normale.
  if (rr == 4 || rr == 5 || rr == 6 || rr == 7 || rr == 9 || rr == 15) rtcHangs++;
  resetHangs = rtcHangs;                    // contatore aggiornato (include il reset che ci ha appena riavviato)
  rtcBootSeq++;
  rtcMagic = RTC_MAGIC;
  // blocco del loop registrato dal registratore (se la sessione precedente ne ha avuto uno)
  stallValid = (stallRec.magic == STALL_MAGIC);
  if (prevSessionValid) prevBseq = rtcBootSeq - 1;
  Serial.printf("[boot] #%lu reset=%s | sessione prima: %lus (hang totali: %lu)\n",
                (unsigned long)rtcBootSeq, lastResetReason.c_str(),
                (unsigned long)prevUptimeSec, (unsigned long)resetHangs);
  Serial.printf("[boot] ultimo blocco: %s\n", stallValid ? stallText(rr, stallValid && stallRec.bseq == prevBseq).c_str() : "(nessuno registrato)");
  LittleFS.begin(true);                 // monta la flash interna (formatta se vuota)
  statsSetup();
  mqttSetup();
  if (loadCapture())
    Serial.printf("[replay] cattura ripristinata dalla flash: %d frame\n", capCount);
  loadState();
  wifiCap = new (std::nothrow) WifiCapFrame[WIFI_CAP_CAP]();
  wsNets = new (std::nothrow) WsNet[WS_NET_CAP]();
  wsJob = new (std::nothrow) WsJob();
  centralCache = new (std::nothrow) CentralCache[CENTRAL_CACHE_COUNT]();
  zoneCache = new (std::nothrow) CachedReg[MAX_ZONE][sizeof(ZONE_CACHE_OFFSETS)]();
  wifiCapLoad();
  nCentrali = std::min<size_t>(nCentrali, sizeof(centraleAddr) / sizeof(centraleAddr[0]));
  for (Zone &z : zones) z.online = false;
  Serial.printf("[stato] ripristinato: %u centrali, zone presenti %d\n",
                nCentrali, (int)std::count_if(zones, zones + MAX_ZONE,
                                              [](const Zone &z) { return z.present; }));
  prefs.begin("cfg", true);
  pinRX = prefs.getInt("rx", 16);
  pinTX = prefs.getInt("tx", 17);
  pinDERE = prefs.getInt("de", 4);
  prefs.end();
  prefs.begin("wifi", true);
  wifiSsid = prefs.getString("ssid", wifiSsid);
  wifiPass = prefs.getString("pass", wifiPass);
  prefs.end();
  prefs.begin("wsnet", true);
  wsNetSsid = prefs.getString("ssid", "");
  wsNetPass = prefs.getString("pass", "");
  wsIP = IPAddress(prefs.getUInt("ip", 0));
  prefs.end();
  wsIpSaved = uint32_t(wsIP);
  // Auto è l'impostazione di fabbrica; il blocco manuale in ascolto è persistente.
  prefs.begin("cfg", true);
  autoMaster = prefs.getBool("auto", true);
  wsRecoverOn = prefs.getBool("wsrec", true);
  stockWsNvs = prefs.getBool("stockws", false);
  if (stockWsNvs) stockWsLastMs = millis() | 1;  // visto prima del riavvio: si assume presente
  prefs.end();
  digitalWrite(pinDERE, LOW);
  pinMode(pinDERE, OUTPUT);
  pinMode(2, OUTPUT);
  busSerial.setRxBufferSize(4096);
  busSerial.begin(BUS_BAUD, SERIAL_8E1, pinRX, pinTX);
  busSerial.setRxFIFOFull(1);

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("AirzoneSniffer", "airzone123");
  WiFi.setSleep(false);                 // niente modem-sleep: niente ping a 100ms e stream TCP stabili
  WiFi.setAutoReconnect(true);
  if (!wifiSsid.length()) {
    // Niente in "wifi": usa l'ultima rete conservata dal driver (firmware precedenti con la rete
    // scritta nel codice), così un aggiornamento OTA non lascia la scheda fuori dalla LAN.
    wifi_config_t last = {};
    if (esp_wifi_get_config(WIFI_IF_STA, &last) == ESP_OK && last.sta.ssid[0]) {
      wifiSsid = fixedText(last.sta.ssid, sizeof(last.sta.ssid));
      wifiPass = fixedText(last.sta.password, sizeof(last.sta.password));
      prefs.begin("wifi", false);
      prefs.putString("ssid", wifiSsid);
      prefs.putString("pass", wifiPass);
      prefs.end();
    }
  }
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(100);
  startStationServices();
  const char *hdr[] = {"If-None-Match", "Accept-Encoding"};
  server.collectHeaders(hdr, sizeof(hdr) / sizeof(hdr[0]));   // servono a handleRoot (304 e gzip)
  server.on("/", handleRoot);
  server.on("/update", HTTP_GET, []() { server.send_P(200, "text/html", UPDATE_HTML); });
  server.on("/update", HTTP_POST,
    []() {
      esp_task_wdt_reset();              // Update.end (fine upload) può cancellare flash per secondi
      if (Update.hasError()) {
        server.send(500, "text/plain", "ERRORE aggiornamento — firmware precedente intatto, riavvio");
        delay(1500);                     // dà tempo al TCP di ritrasmettere la risposta prima di spegnere la rete
        ESP.restart();
      } else {
        server.send(200, "text/plain", "OK — riavvio in corso");
        delay(1500);                     // la risposta può perdersi sul WiFi: se parte un ritrasmettitore, la spediamo
        esp_task_wdt_reset();
        ESP.restart();
      }
    },
    []() {
      esp_task_wdt_reset();              // l'upload intero gira dentro server.handleClient(): nutre il watchdog a ogni blocco
      static size_t total = 0;
      HTTPUpload &up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        server.client().setTimeout(5000);      // il firmware può arrivare a singhiozzo: attese più lunghe
        Serial.printf("[ota] inizio: %s\n", up.filename.c_str());
        Update.begin();
      } else if (up.status == UPLOAD_FILE_WRITE) {
        total += up.currentSize;
        if (Update.write(up.buf, up.currentSize) != up.currentSize)
          Serial.println("[ota] errore scrittura");
      } else if (up.status == UPLOAD_FILE_END) {
        if (Update.end(true)) Serial.printf("[ota] completato: %u byte\n", total);
        else Serial.printf("[ota] fallito: %s\n", Update.errorString());
        total = 0;
      }
    });
  server.on("/api/state", handleState);
  server.on("/api/v1/diagnostics", HTTP_GET, handleDiagnostics);
  server.on("/api/cmd", handleCmd);
  server.on("/api/mode", handleMode);
  server.on("/api/scan", handleScan);
  server.on("/api/restart", HTTP_GET, []() {
    server.send(200, "text/plain", "riavvio programmato");
    delay(300);
    ESP.restart();
  });
  server.on("/api/selftest", HTTP_GET, handleSelfTest);
  // SOLO DIAGNOSTICA: blocca il loop 12s senza nutrire il watchdog → la scheda si riavvia da sola e in
  // "Salute scheda" deve comparire il blocco registrato (sezione HTTP) con esito "riavviato dal watchdog".
  server.on("/api/stalltest", HTTP_GET, []() {
    server.send(200, "text/plain", "test: loop bloccato 12s, attendo il watchdog…");
    uint32_t t = millis();
    while (millis() - t < 12000) { }      // niente esp_task_wdt_reset qui: è voluto
    server.send(200, "text/plain", "il watchdog NON è scattato!");
  });
  server.on("/api/log", handleLog);
  server.on("/api/wifi", HTTP_POST, handleWifi);
  server.on("/api/wifi/scan", HTTP_POST, startWifiScan);
  server.on("/api/wifi/scan", HTTP_GET, handleWifiScan);
  server.on("/api/webserver/recover", HTTP_POST, handleWsRecover);
  server.on("/api/stats", HTTP_GET, handleStats);
  server.on("/api/stats/reset", HTTP_POST, handleStatsReset);
  server.on("/api/stats/enable", HTTP_POST, handleStatsEnable);
  server.on("/api/mqtt", handleMqtt);
  server.on("/api/webserver/check", HTTP_POST, []() {
    if (WiFi.status() != WL_CONNECTED) {
      server.send(409, "text/plain", "l’ESP32 attende la rete locale");
      return;
    }
    wsProbeRequested = probeResult.load() != PROBE_RUNNING;
    server.send(202, "text/plain", "verifica LAN in corso");
  });
  server.on("/api/save", HTTP_GET, handleSave);
  server.on("/api/fields", HTTP_GET, handleFields);
  server.on("/api/wifi/capture", HTTP_GET, handleWifiCapture);
  server.on("/api/ws/wifi/networks", HTTP_GET, handleWsNetworks);
  server.on("/api/ws/wifi/probe", HTTP_POST, handleWsProbe);
  server.on("/api/ws/wifi/scan", HTTP_POST, handleWsScan);
  server.on("/api/ws/wifi/config", HTTP_POST, handleWsConfig);
  server.on("/api/wifi/capture/clear", HTTP_POST, []() {
    wifiCapHead = wifiCapCount = 0;
    LittleFS.remove("/wifi_cap.bin");
    server.send(200, "text/plain", "cattura Wi-Fi cancellata");
  });
  server.on("/download", HTTP_GET, handleDownload);
  server.on("/api/busrec", handleBusRec);
  server.on("/api/busrec/download", HTTP_GET, handleBusRecDownload);
  server.on("/api/busrec/clear", HTTP_POST, []() {
    busRecStop();
    LittleFS.remove(BUSREC_FILE);
    server.send(200, "text/plain", "registrazione cancellata");
  });
  server.on("/api/rec", handleRec);
  server.on("/api/replay", handleReplay);
  server.on("/api/recclear", handleRecClear);
  server.begin();
  // iscrivi il loopTask al watchdog SOLO ORA (fine setup): prima l'attesa WiFi e il mount della
  // LittleFS possono durare >timeout e con il watchdog già armato la scheda partirebbe in loop
  esp_task_wdt_add(NULL);
  Serial.printf("[wdt] init=%s timeout=%dms\n", esp_err_to_name(wdtInitErr), WDT_TIMEOUT_MS);
  // registratore di blocchi su core 0 (il loop gira su core 1): vede se il loop si ferma
  xTaskCreatePinnedToCore(stallTask, "stall", 3072, nullptr, 1, nullptr, 0);
  lastBusByte = millis();
  lastWireUs = micros();
  Serial.println("\n== Gateway Airzone avviato in ascolto ==");
}

static void updateBusRole(uint32_t now) {
  if (autoMaster && busMode == PASSIVO && !capturing && !replaying && busSilent()) {
    busMode = MASTER;
    passiveRead = {};
    lastHeartbeat = lastIdent = now;
    uint8_t limit = SCAN_DEFAULT;
    for (uint8_t i = 0; i < nCentrali; i++)
      if (centraleAddr[i] > limit && centraleAddr[i] <= SCAN_MAX) limit = SCAN_MAX;
    startScan(limit);
    identStep = 0;
    identityDone = false;
  }
}

// L'IP arriva a 0x1001 solo quando il webserver si collega: dopo un riavvio dell'ESP32 si usa quello
// memorizzato o quello che il webserver scrive nei registri d'identità (0x002E-0x002F).
static void wsNetStore() {
  const RegisterReading *w = webserverBus.ip;
  if (!uint32_t(wsIP) && w[0].readMs && w[1].readMs && w[0].value && w[0].value != 0xFFFF)
    wsIP = IPAddress(w[0].value >> 8, w[0].value & 255, w[1].value >> 8, w[1].value & 255);
  if (!wsNetDirty && uint32_t(wsIP) == wsIpSaved) return;
  prefs.begin("wsnet", false);
  if (wsNetDirty) { prefs.putString("ssid", wsNetSsid); prefs.putString("pass", wsNetPass); }
  prefs.putUInt("ip", uint32_t(wsIP));
  prefs.end();
  wsNetDirty = false;
  wsIpSaved = uint32_t(wsIP);
}

static void probeWebserver(void *) {
  bool ok;
  {
    WiFiClient probe;
    ok = probe.connect(wsIP, 22, 1500);
    probe.stop();
  }
  NetworkProbe result = ok ? PROBE_OK : PROBE_FAILED;
  if (!ok) {
    // Se non risponde nemmeno il router, il problema è la rete (o il Wi-Fi dell'ESP32), non il webserver.
    // Un rifiuto immediato della connessione conta come risposta.
    WiFiClient gateway;
    const uint32_t t0 = millis();
    if (!gateway.connect(WiFi.gatewayIP(), 80, 1500) && millis() - t0 > 700) result = PROBE_UNSURE;
    gateway.stop();
  }
  probeResult.store(result);
  vTaskDelete(nullptr);
}

static void updateWebserverProbe() {
  const uint32_t now = millis();
  const bool lanReady = WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress();
  if (!lanReady) {
    wsLanReady = wsChecked = wsOnline = false;
    wsFailCount = 0;
    lastWsProbe = PROBE_IDLE;
    wsProbeRequested = false;
  } else if (!wsLanReady) {
    wsLanReady = true;
    wsLanReadyAt = lastWsCheck = now;
  }
  const NetworkProbe result = probeResult.load();
  if (result == PROBE_RUNNING) return;
  if (result != PROBE_IDLE) {
    probeResult.store(PROBE_IDLE);
    if (!lanReady || now - wsLanReadyAt < 10000) return;
    lastWsProbe = result;
    if (result == PROBE_OK) {
      if (wsChecked && !wsOnline)
        wsSay("webserver tornato raggiungibile dopo " + String((now - wsOfflineSince) / 1000) + " s");
      wsChecked = wsOnline = true;
      wsFailCount = 0;
      wsLastSeen = now;
    } else if (result == PROBE_FAILED && wsFailCount < WS_FAIL_TRESHOLD && ++wsFailCount == WS_FAIL_TRESHOLD) {
      if (wsOnline) wsDropEvents++;
      wsOnline = false;
      wsChecked = true;
      wsOfflineSince = now;
      const bool polling = lastForeignPollMs && now - lastForeignPollMs < 10000;
      wsSay(polling ? "LAN non raggiungibile, polling RS-485 ancora presente" :
                     "LAN non raggiungibile, polling esterno assente");
    }
  }
  const uint32_t interval = wsOnline && !wsFailCount ? WS_CHECK_MS : 10000;
  if (!lanReady || !uint32_t(wsIP) || now - wsLanReadyAt < 10000 ||
      (!wsProbeRequested && now - lastWsCheck < interval)) return;
  wsProbeRequested = false;
  lastWsCheck = now;
  probeResult.store(PROBE_RUNNING);
  if (xTaskCreate(probeWebserver, "ws-probe", 4096, nullptr, 1, nullptr) == pdPASS) wsChecks++;
  else probeResult.store(PROBE_IDLE);
}

// ---- Watchdog del webserver Airzone ----
// Se il webserver non risponde in LAN ma il router sì, gli si ridà la rete memorizzata (wsflow.inc), fingendo
// aperta la schermata "Webserver" del termostato (wsspoof.inc). Se qualcuno la apre davvero si parte prima.
constexpr uint32_t WS_RECOVER_AFTER_MS = 180000;
constexpr uint32_t WS_RECOVER_OPEN_AFTER_MS = 60000;   // con la schermata aperta davvero
constexpr uint32_t WS_RECOVER_SCREEN_MS = 15000;
// Attesa prima del tentativo successivo: 5, 10, 20, 40, poi 60 minuti.
static uint32_t wsRecoverWaitMs(uint8_t attempts) {
  return attempts >= 5 ? 3600000UL : 300000UL << (attempts ? attempts - 1 : 0);
}
static uint8_t wsRecoverAttempts = 0;
static uint32_t wsRecoverLastMs = 0, wsRecoverJobId = 0, wsRecoverOkCount = 0;
static bool wsRecoverReported = true, wsRecoverPendingOk = false;
static char wsRecoverMsg[72] = "";

static bool wsRecoverStart(bool manual, String &err) {
  String ssid, pass;
  if (!wsKnownNetwork(ssid, pass)) { err = "rete del webserver sconosciuta: impostala da Servizi"; return false; }
  if (!wsFlowStart(4, ssid, pass, err)) return false;
  wsRecoverJobId = wsFlow.id;
  wsRecoverReported = false;
  wsRecoverLastMs = millis();
  if (wsRecoverAttempts < 255) wsRecoverAttempts++;
  wsRecoverPendingOk = !wsOnline;          // già in rete: non conta come ricollegamento
  wsSay(String(manual ? "ricollegamento manuale" : "watchdog") + ": tentativo " + String(wsRecoverAttempts) +
        " di ricollegare il webserver al Wi-Fi");
  return true;
}

static void wsRecoverTick(uint32_t now) {
  // esito del tentativo appena fatto
  if (!wsRecoverReported && !wsFlowActive()) {
    wsRecoverReported = true;
    strlcpy(wsRecoverMsg, wsFlow.id == wsRecoverJobId ? wsFlow.msg : "", sizeof(wsRecoverMsg));
    if (wsRecoverMsg[0]) wsSay(String("watchdog: ") + wsRecoverMsg);
  }
  if (wsOnline) {
    if (wsRecoverPendingOk && wsRecoverAttempts) {
      wsRecoverOkCount++;
      wsSay("watchdog: webserver di nuovo in rete dopo " + String(wsRecoverAttempts) + " tentativi");
    }
    wsRecoverPendingOk = false;
    wsRecoverAttempts = 0;
    return;
  }
  if (!wsRecoverOn || !wsChecked || !wsLanReady || lastWsProbe != PROBE_FAILED || wsJobActive() || wsFlowActive()) return;
  // Niente intromissioni se una persona sta già cercando o collegando una rete.
  if (wsCmdUsedAt && now - wsCmdUsedAt < 180000) return;
  const uint32_t offline = now - wsOfflineSince, last = now - wsRecoverLastMs;
  if (wsScreenOpen(now)) {
    if (offline < WS_RECOVER_OPEN_AFTER_MS || now - wsCmdOpenAt < WS_RECOVER_SCREEN_MS) return;
    if (wsRecoverLastMs && last < 60000) return;
  } else {
    if (offline < WS_RECOVER_AFTER_MS || (wsRecoverLastMs && last < wsRecoverWaitMs(wsRecoverAttempts))) return;
  }
  String err;
  if (!wsRecoverStart(false, err)) {
    strlcpy(wsRecoverMsg, err.c_str(), sizeof(wsRecoverMsg));
    wsRecoverLastMs = now;                  // riprova più tardi (es. bus occupato)
  }
}

static String wsRecoverJson(uint32_t now) {
  String j = "{\"on\":";
  j += wsRecoverOn ? "true" : "false";
  j += ",\"attempts\":" + String(wsRecoverAttempts) + ",\"recovered\":" + String(wsRecoverOkCount);
  j += ",\"last_s\":" + (wsRecoverLastMs ? String((now - wsRecoverLastMs) / 1000) : String("null"));
  j += ",\"screen\":" + String(wsScreenOpen(now) ? "true" : "false");
  j += ",\"busy\":" + String(wsFlowActive() ? "true" : "false");
  j += ",\"spoofed\":" + String(wsSpoof.sent) + ",\"spoof_missed\":" + String(wsSpoof.missed);
  j += ",\"offline_s\":" + (wsChecked && !wsOnline ? String((now - wsOfflineSince) / 1000) : String("null"));
  j += ",\"msg\":\"" + jsonEscape(wsRecoverMsg) + "\"}";
  return j;
}

static void handleWsRecover() {
  if (server.hasArg("on")) {
    wsRecoverOn = server.arg("on") == "1";
    prefs.begin("cfg", false); prefs.putBool("wsrec", wsRecoverOn); prefs.end();
    server.send(200, "application/json", wsRecoverJson(millis()));
    return;
  }
  String err;
  if (!wsRecoverStart(true, err)) { sendJson(409, "{\"error\":\"" + jsonEscape(err) + "\"}"); return; }
  sendJson(202, "{\"id\":" + String(wsFlow.id) + "}");
}

void loop() {
  esp_task_wdt_reset();                 // "sono vivo" — se non arriva entro 10s, reset automatico
  loopIters = loopIters + 1;           // (non ++ : con volatile C++20 lo segnala come deprecato)
  loopTotal = loopTotal + 1;
  if (millis() - lastHzMs >= 1000) {    // battito del loop: quante iterazioni/s
    loopHz = loopIters; loopIters = 0; lastHzMs = millis();
    rxRate = rxBytesWindow; rxBytesWindow = 0;
    if (!bootEpoch) {                   // NTP sincronizzato? fissa l'epoch del boot
      time_t n = time(nullptr);
      if (n > 1600000000) {
        bootEpoch = n - millis() / 1000;
        rtcBootEpoch = (uint32_t)bootEpoch;   // per datare un eventuale blocco nella prossima sessione
      }
    }
    if (millis() - lastRtcMs > 5000) {  // ogni 5s: registra uptime in RTC (vedibile dopo un hang)
      rtcUptimeSec = millis() / 1000; lastRtcMs = millis();
    }
  }
  pollBus();
  wsSpoofRun();
  startStationServices();
  POINT(8);
  if (stationServicesStarted) ArduinoOTA.handle();
  POINT(3);
  server.busBusy = wsFlowActive();
  server.handleClient();

  pollBus();
  wsSpoofRun();
  POINT(6);
  busRecTick();
  wsNetStore();
  POINT(4);
  updateWebserverProbe();
  wsRecoverTick(millis());
  POINT(9);
  statsLoop();
  mqttLoop();

  const uint32_t now = millis();
  if (now - lastBusByte > 500) digitalWrite(2, LOW);
  if (busSilent()) altroMasterVisto = false;
  if (wifiCapDirty && now - wifiCapLastAt > 5000) wifiCapSave();
  promoteCommand(now);
  sendSharedCommand(now);
  wsJobTick(now);
  wsFlowTick(now);
  for (size_t i = 0; i < MAX_ZONE; i++)
    if (zones[i].online && now - zoneDataMs[i] >= 30000) zones[i].online = false;

  if (replaying) {
    if (replayIdx >= capCount) {
      replaying = false;
      replaySay("replay terminato: " + String(capCount) + " frame ritrasmessi");
    } else {
      const CapFrame &frame = caps[replayIdx];
      if (now - lastReplayStep >= frame.gap && transmit(frame.d, frame.len)) {
        lastReplayStep = millis();
        lastBusByte = lastReplayStep;
        replayIdx++;
      }
    }
    return;
  }

  updateBusRole(now);
  if (busMode == MASTER) masterAdvance();
}
