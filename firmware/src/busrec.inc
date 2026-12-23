// ---- registratore completo del bus ----
// Salva ogni frame intero, compresi quelli Wi-Fi (08/0003), che contengono la password: il file resta
// sulla scheda, si scarica solo dalla LAN e va cancellato dopo l'uso (/api/busrec/clear).
// I frame identici a uno recente occupano 4 byte. I dati restano in RAM finché c'è posto, perché
// scrivere la flash ferma per decine di ms anche la ricezione seriale.
// Formato: "ABR1", u32 ms di avvio, u32 epoch del boot, poi record little-endian:
//   tipo 1 (nuovo):     u8 flag|1, u8 slot, u32 ms, u16 len, dati
//   tipo 2 (ripetuto):  u8 flag|2, u8 slot, u16 ms dal record precedente
//   flag: 0x10 trasmesso dall'ESP32, 0x20 CRC errato
#define BUSREC_FILE "/busrec.bin"
constexpr size_t BR_CHUNK = 4096;
constexpr uint8_t BR_CHUNKS = 7, BR_SLOTS = 128;
constexpr uint32_t BR_MIN_HEAP = 36000;        // sotto questa soglia scarica in flash invece di allocare
constexpr uint32_t BR_MAX_MS = 30UL * 60 * 1000;
struct BusRec {
  uint8_t *chunk[BR_CHUNKS] = {};
  uint8_t used = 0;                            // blocchi in uso; l'ultimo è quello in scrittura
  size_t pos = 0;                              // byte nell'ultimo blocco
  uint32_t hash[BR_SLOTS] = {};
  uint8_t nextSlot = 0;
  uint32_t startedAt = 0, lastMs = 0, frames = 0, unique = 0, lost = 0, flushes = 0;
};
static BusRec *busRec = nullptr;               // esiste solo durante la registrazione

static void busRecFlush() {
  if (!busRec || !busRec->used) return;
  File f = LittleFS.open(BUSREC_FILE, "a");
  for (uint8_t i = 0; i < busRec->used; i++) {
    const size_t n = i + 1 == busRec->used ? busRec->pos : BR_CHUNK;
    if (!f || f.write(busRec->chunk[i], n) != n) busRec->lost++;
    esp_task_wdt_reset();
  }
  if (f) f.close();
  for (uint8_t i = 1; i < busRec->used; i++) { free(busRec->chunk[i]); busRec->chunk[i] = nullptr; }
  busRec->used = 1;
  busRec->pos = 0;
  busRec->flushes++;
}

static void busRecPut(const void *data, size_t n) {
  const uint8_t *p = static_cast<const uint8_t *>(data);
  while (n) {
    if (busRec->pos == BR_CHUNK) {
      uint8_t *next = busRec->used < BR_CHUNKS && ESP.getFreeHeap() > BR_MIN_HEAP + BR_CHUNK
                        ? static_cast<uint8_t *>(malloc(BR_CHUNK)) : nullptr;
      if (next) { busRec->chunk[busRec->used++] = next; busRec->pos = 0; }
      else busRecFlush();
    }
    const size_t k = std::min(n, BR_CHUNK - busRec->pos);
    memcpy(busRec->chunk[busRec->used - 1] + busRec->pos, p, k);
    busRec->pos += k; p += k; n -= k;
  }
}

static void busRecFrame(const uint8_t *data, size_t size, bool txFrame, bool ok) {
  if (!busRec) return;
  const uint32_t now = millis();
  const uint8_t flags = (txFrame ? 0x10 : 0) | (ok ? 0 : 0x20);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < size; i++) h = (h ^ data[i]) * 16777619u;
  h = (h ^ size) * 16777619u;
  if (!h) h = 1;                               // 0 = slot libero
  const uint32_t gap = now - busRec->lastMs;
  int slot = -1;
  for (int i = 0; i < BR_SLOTS && slot < 0; i++) if (busRec->hash[i] == h) slot = i;
  if (slot >= 0 && gap <= 0xFFFF) {
    const uint8_t r[4] = {uint8_t(flags | 2), uint8_t(slot), uint8_t(gap), uint8_t(gap >> 8)};
    busRecPut(r, sizeof r);
  } else {
    if (slot < 0) { slot = busRec->nextSlot; busRec->nextSlot = (busRec->nextSlot + 1) % BR_SLOTS; }
    busRec->hash[slot] = h;
    const uint8_t r[8] = {uint8_t(flags | 1), uint8_t(slot), uint8_t(now), uint8_t(now >> 8), uint8_t(now >> 16),
                          uint8_t(now >> 24), uint8_t(size), uint8_t(size >> 8)};
    busRecPut(r, sizeof r);
    busRecPut(data, size);
    busRec->unique++;
  }
  busRec->lastMs = now;
  busRec->frames++;
}

static void busRecStop() {
  if (!busRec) return;
  busRecFlush();
  free(busRec->chunk[0]);
  delete busRec;
  busRec = nullptr;
}

static bool busRecStart() {
  busRecStop();
  LittleFS.remove(BUSREC_FILE);
  BusRec *r = new (std::nothrow) BusRec();
  if (!r) return false;
  r->chunk[0] = static_cast<uint8_t *>(malloc(BR_CHUNK));
  if (!r->chunk[0]) { delete r; return false; }
  r->used = 1;
  r->startedAt = r->lastMs = millis();
  busRec = r;
  const uint32_t head[3] = {0x31524241, r->startedAt, uint32_t(bootEpoch)};   // "ABR1"
  busRecPut(head, sizeof head);
  return true;
}

static void busRecTick() {
  if (busRec && millis() - busRec->startedAt > BR_MAX_MS) busRecStop();
}

static void handleBusRec() {
  if (server.method() == HTTP_POST) {
    if (server.arg("on") == "1") {
      if (!busRecStart()) { server.send(500, "text/plain", "memoria insufficiente"); return; }
    } else busRecStop();
  }
  size_t size = 0;
  if (LittleFS.exists(BUSREC_FILE)) { File f = LittleFS.open(BUSREC_FILE, "r"); if (f) { size = f.size(); f.close(); } }
  String j = "{\"on\":" + String(busRec ? "true" : "false") + ",\"file\":" + String(size) +
             ",\"heap\":" + String(ESP.getFreeHeap());
  if (busRec)
    j += ",\"ms\":" + String(millis() - busRec->startedAt) + ",\"frames\":" + String(busRec->frames) +
         ",\"unique\":" + String(busRec->unique) + ",\"ram\":" + String((busRec->used - 1) * BR_CHUNK + busRec->pos) +
         ",\"flushes\":" + String(busRec->flushes) + ",\"lost\":" + String(busRec->lost);
  server.send(200, "application/json", j + "}");
}

// Un pezzo per richiesta (?from=byte): il client può ripetere solo quello perso.
static void handleBusRecDownload() {
  File f = LittleFS.exists(BUSREC_FILE) ? LittleFS.open(BUSREC_FILE, "r") : File();
  if (!f) { server.send(404, "text/plain", "nessuna registrazione"); return; }
  uint8_t buf[1024];
  f.seek(strtoul(server.arg("from").c_str(), nullptr, 10));
  const int n = f.read(buf, sizeof buf);
  f.close();
  server.setContentLength(n > 0 ? n : 0);
  server.send(200, "application/octet-stream", "");
  if (n > 0) server.writeAll(buf, n);
}
