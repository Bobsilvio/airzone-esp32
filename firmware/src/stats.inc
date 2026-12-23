// ---- Statistiche dei termostati: cicli di calore e totali giornalieri ----
// Incluso da main.cpp (stessa unità di compilazione: usa zones[], zoneDiagnostics, server...).
//
// Memoria FISSA, mai crescente:
//   /st_cyc.bin   anello di CYC_CAP cicli   (20 byte l'uno → ~30 KB)
//   /st_day.bin   anello di DAY_CAP giorni  (20 byte l'uno → ~14 KB, 90 giorni × 8 zone)
//   /st_today.bin accumulatori del giorno in corso, così un riavvio non perde la giornata
// Quando un anello è pieno il record più vecchio viene sovrascritto.
// Gira tutto nel loop principale (stesso thread del web server): nessun lock necessario.

constexpr uint16_t CYC_CAP = 1500;
constexpr uint16_t DAY_CAP = 720;
constexpr uint32_t STATS_MAGIC = 0x53545A41;   // "AZTS"
constexpr uint32_t STATS_SAMPLE_MS = 10000;     // campionamento zone ogni 10 s
constexpr uint32_t STATS_TODAY_SAVE_MS = 600000;// salva il giorno in corso ogni 10 min
constexpr uint32_t CYCLE_MIN_S = 30;            // cicli più brevi non vengono registrati
constexpr uint32_t STALE_MS = 300000;           // zona muta da 5 min: chiude il ciclo

// motivo di inizio/fine del ciclo
constexpr uint8_t CF_SP_RAISED = 1;   // partito entro 3 min da un aumento del setpoint
constexpr uint8_t CF_POWER_ON = 2;    // partito entro 3 min dall'accensione della zona
constexpr uint8_t CF_END_OFF = 4;     // finito perché la zona è stata spenta
constexpr uint8_t CF_END_STALE = 8;   // finito per mancanza di dati (riavvio, bus muto)

#pragma pack(push, 1)
struct CycleRec {            // 20 byte
  uint32_t start;            // epoch
  uint32_t durS;
  uint8_t zone, flags;
  int16_t tStart, tEnd, tMin; // decimi di °C
  uint16_t sp;               // decimi di °C all'inizio
  uint16_t spEnd;
};
struct DayRec {              // 20 byte
  uint32_t ymd;              // es. 20261203
  uint8_t zone, cycles;
  uint16_t heatMin, onMin;
  int16_t tMin, tMax, tAvg;
  uint16_t spAvg;
  uint8_t humAvg, samples10m;  // umidità media, campioni (÷60 = ore coperte)
};
struct RingHdr { uint32_t magic; uint16_t cap, recSize; uint16_t head, count; uint32_t pad; };
#pragma pack(pop)
static_assert(sizeof(CycleRec) == 20 && sizeof(DayRec) == 20, "record da 20 byte");

struct ZoneAcc {              // accumulatori del giorno in corso, in RAM
  uint32_t heatS = 0, onS = 0, samples = 0;
  int32_t tSum = 0, spSum = 0, humSum = 0;
  uint16_t humN = 0;
  int16_t tMin = 32767, tMax = -32768;
  uint8_t cycles = 0;
};
struct ActiveCycle {
  bool active = false;
  uint32_t startEpoch = 0, lastSeenMs = 0;
  int16_t tStart = 0, tMin = 0, tLast = 0;
  uint16_t sp = 0, spLast = 0;
  uint8_t flags = 0;
};
struct ZoneTrack {            // memoria di breve periodo per capire il motivo del ciclo
  bool seen = false, lastPower = false;
  uint16_t lastSp = 0;
  uint32_t spRaisedMs = 0, powerOnMs = 0;
};

static ZoneAcc *statAcc = nullptr;
static ActiveCycle *statCyc = nullptr;
static ZoneTrack *statTrk = nullptr;
static uint32_t statDay = 0;         // giorno (yyyymmdd) degli accumulatori
static uint32_t statLastSampleMs = 0, statLastTodaySaveMs = 0;
static RingHdr statCycHdr{}, statDayHdr{};
static bool statsReady = false;
static bool statsOn = true;          // interruttore dalla pagina (NVS cfg/stats)

static uint32_t ymdOf(time_t t) {
  struct tm tmv; localtime_r(&t, &tmv);
  return uint32_t(tmv.tm_year + 1900) * 10000 + uint32_t(tmv.tm_mon + 1) * 100 + tmv.tm_mday;
}
static bool epochValid(time_t t) { return t > 1700000000; }

// ---- anelli su file ----
static bool ringOpen(const char *path, RingHdr &h, uint16_t cap, uint16_t recSize) {
  File f = LittleFS.open(path, "r");
  if (f && f.size() == sizeof(RingHdr) + size_t(cap) * recSize &&
      f.read((uint8_t *)&h, sizeof h) == sizeof h && h.magic == STATS_MAGIC &&
      h.cap == cap && h.recSize == recSize && h.head < cap && h.count <= cap) {
    f.close();
    return true;
  }
  if (f) f.close();
  // file assente o di formato diverso: lo ricrea alla dimensione finale, una volta sola
  h = {STATS_MAGIC, cap, recSize, 0, 0, 0};
  f = LittleFS.open(path, "w");
  if (!f) return false;
  f.write((const uint8_t *)&h, sizeof h);
  uint8_t zero[64] = {};
  size_t left = size_t(cap) * recSize;
  while (left) { size_t n = std::min(left, sizeof zero); f.write(zero, n); left -= n; esp_task_wdt_reset(); }
  f.close();
  return true;
}
static void ringAppend(const char *path, RingHdr &h, const void *rec) {
  File f = LittleFS.open(path, "r+");
  if (!f) return;
  f.seek(sizeof(RingHdr) + size_t(h.head) * h.recSize);
  f.write((const uint8_t *)rec, h.recSize);
  h.head = (h.head + 1) % h.cap;
  if (h.count < h.cap) h.count++;
  f.seek(0);
  f.write((const uint8_t *)&h, sizeof h);
  f.close();
}
// i = 0 il più recente
static bool ringRead(File &f, const RingHdr &h, uint16_t i, void *rec) {
  if (i >= h.count) return false;
  const uint16_t idx = (h.head + h.cap - 1 - i) % h.cap;
  f.seek(sizeof(RingHdr) + size_t(idx) * h.recSize);
  return f.read((uint8_t *)rec, h.recSize) == h.recSize;
}

// ---- giorno in corso: salvataggio e ripristino ----
static void saveToday() {
  if (!statDay) return;
  File f = LittleFS.open("/st_today.bin", "w");
  if (!f) return;
  f.write((const uint8_t *)&STATS_MAGIC, 4);
  f.write((const uint8_t *)&statDay, 4);
  f.write((const uint8_t *)statAcc, sizeof(ZoneAcc) * MAX_ZONE);
  f.close();
}
static void restoreToday(uint32_t today) {
  File f = LittleFS.open("/st_today.bin", "r");
  if (!f) return;
  uint32_t magic = 0, day = 0;
  if (f.size() == 8 + sizeof(ZoneAcc) * MAX_ZONE && f.read((uint8_t *)&magic, 4) == 4 &&
      magic == STATS_MAGIC && f.read((uint8_t *)&day, 4) == 4 && day == today)
    f.read((uint8_t *)statAcc, sizeof(ZoneAcc) * MAX_ZONE);
  f.close();
}

static DayRec dayRecOf(uint8_t zone, const ZoneAcc &a, uint32_t ymd) {
  DayRec d{};
  d.ymd = ymd; d.zone = zone; d.cycles = a.cycles;
  d.heatMin = uint16_t(std::min<uint32_t>(a.heatS / 60, 1440));
  d.onMin = uint16_t(std::min<uint32_t>(a.onS / 60, 1440));
  d.tMin = a.samples ? a.tMin : 0; d.tMax = a.samples ? a.tMax : 0;
  d.tAvg = a.samples ? int16_t(a.tSum / int32_t(a.samples)) : 0;
  d.spAvg = a.samples ? uint16_t(a.spSum / int32_t(a.samples)) : 0;
  d.humAvg = a.humN ? uint8_t(a.humSum / a.humN) : 0;
  d.samples10m = uint8_t(std::min<uint32_t>(a.samples / 60, 255));
  return d;
}

static void flushDay() {
  for (int i = 0; i < MAX_ZONE; i++) {
    if (!statAcc[i].samples) continue;
    DayRec d = dayRecOf(i + 1, statAcc[i], statDay);
    ringAppend("/st_day.bin", statDayHdr, &d);
    statAcc[i] = ZoneAcc{};
    esp_task_wdt_reset();
  }
}

static bool zoneDemand(int i, uint32_t now) {
  const RegisterReading &s = zoneDiagnostics[i].status;
  return recentReading(now, s.readMs) && s.value != 0xFFFF && (s.value & 0xA0);
}

static void closeCycle(int i, uint8_t endFlag) {
  ActiveCycle &c = statCyc[i];
  if (!c.active) return;
  c.active = false;
  const time_t nowE = time(nullptr);
  const uint32_t endMsAgo = millis() - c.lastSeenMs;
  const uint32_t endEpoch = endFlag & CF_END_STALE ? uint32_t(nowE) - endMsAgo / 1000 : uint32_t(nowE);
  const uint32_t dur = endEpoch > c.startEpoch ? endEpoch - c.startEpoch : 0;
  if (dur < CYCLE_MIN_S) return;
  CycleRec r{};
  r.start = c.startEpoch; r.durS = dur; r.zone = i + 1; r.flags = c.flags | endFlag;
  r.tStart = c.tStart; r.tEnd = c.tLast; r.tMin = c.tMin; r.sp = c.sp; r.spEnd = c.spLast;
  ringAppend("/st_cyc.bin", statCycHdr, &r);
  statAcc[i].cycles++;
}

static void statsSetup() {
  statAcc = new (std::nothrow) ZoneAcc[MAX_ZONE]();
  statCyc = new (std::nothrow) ActiveCycle[MAX_ZONE]();
  statTrk = new (std::nothrow) ZoneTrack[MAX_ZONE]();
  if (!statAcc || !statCyc || !statTrk) return;
  statsReady = ringOpen("/st_cyc.bin", statCycHdr, CYC_CAP, sizeof(CycleRec)) &&
               ringOpen("/st_day.bin", statDayHdr, DAY_CAP, sizeof(DayRec));
  prefs.begin("cfg", true); statsOn = prefs.getBool("stats", true); prefs.end();
}

static void statsLoop() {
  if (!statsReady || !statsOn) return;
  const uint32_t now = millis();
  if (now - statLastSampleMs < STATS_SAMPLE_MS) return;
  const uint32_t dt = statLastSampleMs ? (now - statLastSampleMs) / 1000 : 0;
  statLastSampleMs = now;
  const time_t e = time(nullptr);
  if (!epochValid(e)) return;                       // senza orario NTP non si registra niente
  const uint32_t today = ymdOf(e);
  if (!statDay) { statDay = today; restoreToday(today); }
  if (today != statDay) {                           // mezzanotte: chiude il giorno
    flushDay();
    statDay = today;
    saveToday();
  }
  for (int i = 0; i < MAX_ZONE; i++) {
    const Zone &z = zones[i];
    ActiveCycle &c = statCyc[i];
    ZoneTrack &t = statTrk[i];
    const bool fresh = z.present && zoneDataMs[i] && now - zoneDataMs[i] < 60000 && zoneCanControl(i);
    if (!fresh) {
      if (c.active && now - c.lastSeenMs > STALE_MS) closeCycle(i, CF_END_STALE);
      continue;
    }
    // motivo: aumento del setpoint o accensione recenti
    if (t.seen) {
      if (z.setpoint > t.lastSp) t.spRaisedMs = now;
      if (z.power && !t.lastPower) t.powerOnMs = now;
    }
    t.seen = true; t.lastSp = z.setpoint; t.lastPower = z.power;

    const bool demand = z.power && zoneDemand(i, now);
    const int16_t temp = int16_t(z.temp);
    ZoneAcc &a = statAcc[i];
    if (dt && dt < 120) {
      if (z.power) a.onS += dt;
      if (demand) a.heatS += dt;
    }
    a.samples++;
    a.tSum += temp; a.spSum += z.setpoint;
    a.tMin = std::min(a.tMin, temp); a.tMax = std::max(a.tMax, temp);
    if (z.hum > 0 && z.hum <= 100) { a.humSum += z.hum; a.humN++; }

    if (demand && !c.active) {
      c = ActiveCycle{};
      c.active = true; c.startEpoch = uint32_t(e); c.tStart = c.tMin = c.tLast = temp;
      c.sp = c.spLast = z.setpoint;
      if (t.spRaisedMs && now - t.spRaisedMs < 180000) c.flags |= CF_SP_RAISED;
      if (t.powerOnMs && now - t.powerOnMs < 180000) c.flags |= CF_POWER_ON;
    }
    if (c.active) {
      c.lastSeenMs = now; c.tLast = temp; c.spLast = z.setpoint;
      c.tMin = std::min(c.tMin, temp);
      if (!demand) closeCycle(i, z.power ? 0 : CF_END_OFF);
    }
  }
  if (now - statLastTodaySaveMs > STATS_TODAY_SAVE_MS) { statLastTodaySaveMs = now; saveToday(); }
}

// ---- API: /api/stats?days=30&cycles=60  (risposta a blocchi, RAM costante) ----
static void handleStats() {
  int days = server.arg("days").toInt(); if (days <= 0 || days > 90) days = 30;
  int maxCyc = server.arg("cycles").toInt(); if (maxCyc <= 0 || maxCyc > 300) maxCyc = 80;
  const time_t e = time(nullptr);
  const uint32_t now = millis();
  server.chunkResponseBegin("application/json");
  String out; out.reserve(1600);
  auto flush = [&](bool force) { if (force || out.length() > 1300) { server.chunkWrite(out.c_str(), out.length()); out = ""; } };
  out += "{\"ready\":"; out += statsReady ? "true" : "false";
  out += ",\"enabled\":"; out += statsOn ? "true" : "false";
  out += ",\"clock\":"; out += epochValid(e) ? "true" : "false";
  out += ",\"now\":" + String(uint32_t(e));
  out += ",\"mem\":{\"cycles\":" + String(statCycHdr.count) + ",\"cycles_cap\":" + String(CYC_CAP) +
         ",\"days\":" + String(statDayHdr.count) + ",\"days_cap\":" + String(DAY_CAP) +
         ",\"bytes\":" + String(2 * sizeof(RingHdr) + size_t(CYC_CAP) * sizeof(CycleRec) +
                                 size_t(DAY_CAP) * sizeof(DayRec) + 8 + sizeof(ZoneAcc) * MAX_ZONE) +
         ",\"fs_free\":" + String(LittleFS.totalBytes() - LittleFS.usedBytes()) + "}";
  out += ",\"zones\":[";
  bool first = true;
  for (int i = 0; i < MAX_ZONE && statsReady; i++) {
    if (!zones[i].present || !zoneCanControl(i)) continue;
    const DayRec d = dayRecOf(i + 1, statAcc[i], statDay);
    const ActiveCycle &c = statCyc[i];
    out += first ? "" : ","; first = false;
    out += "{\"z\":" + String(i + 1) + ",\"name\":\"" + jsonEscape(zones[i].name) + "\"";
    out += ",\"today\":{\"h\":" + String(d.heatMin) + ",\"o\":" + String(d.onMin) + ",\"c\":" + String(d.cycles) +
           ",\"mn\":" + String(d.tMin) + ",\"mx\":" + String(d.tMax) + ",\"av\":" + String(d.tAvg) +
           ",\"sp\":" + String(d.spAvg) + ",\"hu\":" + String(d.humAvg) + ",\"n\":" + String(statAcc[i].samples) + "}";
    if (c.active)
      out += ",\"active\":{\"s\":" + String(c.startEpoch) + ",\"t0\":" + String(c.tStart) + ",\"t\":" + String(c.tLast) +
             ",\"mn\":" + String(c.tMin) + ",\"sp\":" + String(c.sp) + ",\"f\":" + String(c.flags) + "}";
    out += "}";
    flush(false);
  }
  out += "],\"days\":[";
  first = true;
  if (statsReady && epochValid(e)) {
    File f = LittleFS.open("/st_day.bin", "r");
    const uint32_t oldest = ymdOf(e - time_t(days) * 86400);
    for (uint16_t i = 0; f && i < statDayHdr.count; i++) {
      DayRec d;
      if (!ringRead(f, statDayHdr, i, &d)) break;
      if (d.ymd < oldest) break;                     // più recenti per primi: il resto è più vecchio
      out += first ? "" : ","; first = false;
      out += "[" + String(d.ymd) + "," + String(d.zone) + "," + String(d.heatMin) + "," + String(d.onMin) + "," +
             String(d.cycles) + "," + String(d.tMin) + "," + String(d.tMax) + "," + String(d.tAvg) + "," +
             String(d.spAvg) + "," + String(d.humAvg) + "]";
      flush(false);
      if ((i & 15) == 0) esp_task_wdt_reset();
    }
    if (f) f.close();
  }
  out += "],\"cycles\":[";
  first = true;
  if (statsReady) {
    File f = LittleFS.open("/st_cyc.bin", "r");
    for (uint16_t i = 0; f && i < statCycHdr.count && i < maxCyc; i++) {
      CycleRec r;
      if (!ringRead(f, statCycHdr, i, &r)) break;
      out += first ? "" : ","; first = false;
      out += "[" + String(r.start) + "," + String(r.durS) + "," + String(r.zone) + "," + String(r.flags) + "," +
             String(r.tStart) + "," + String(r.tEnd) + "," + String(r.tMin) + "," + String(r.sp) + "," + String(r.spEnd) + "]";
      flush(false);
      if ((i & 15) == 0) esp_task_wdt_reset();
    }
    if (f) f.close();
  }
  out += "]}";
  (void)now;
  flush(true);
  server.chunkResponseEnd();
}

// accende/spegne la registrazione: spegnendo, salva il giorno e scarta i cicli in corso
static void handleStatsEnable() {
  const bool on = server.arg("on") == "1";
  if (!on && statsOn && statsReady) {
    saveToday();
    for (int i = 0; i < MAX_ZONE; i++) statCyc[i] = ActiveCycle{};
  }
  if (on && !statsOn) statLastSampleMs = 0;         // niente tempo "fantasma" dal periodo spento
  statsOn = on;
  prefs.begin("cfg", false); prefs.putBool("stats", on); prefs.end();
  server.send(200, "text/plain", on ? "statistiche attive" : "statistiche spente");
}

static void handleStatsReset() {
  for (const char *p : {"/st_cyc.bin", "/st_day.bin", "/st_today.bin"}) LittleFS.remove(p);
  if (statAcc) for (int i = 0; i < MAX_ZONE; i++) { statAcc[i] = ZoneAcc{}; statCyc[i] = ActiveCycle{}; }
  statDay = 0;
  statsReady = ringOpen("/st_cyc.bin", statCycHdr, CYC_CAP, sizeof(CycleRec)) &&
               ringOpen("/st_day.bin", statDayHdr, DAY_CAP, sizeof(DayRec));
  server.send(200, "text/plain", "statistiche azzerate");
}
