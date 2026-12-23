// ---- schermata Webserver aperta "per finta" ----
// Il webserver esegue i comandi Wi-Fi solo se nella zona 1 legge 0x011B = 1 (schermata Webserver aperta su un
// termostato). La centrale non lascia scrivere quel registro, quindi durante una sequenza Wi-Fi risponde l'ESP32.
// Il webserver legge la zona 1 (01 03 01 00 00 34) a ogni giro: l'ESP32 attacca subito alla domanda l'intera
// risposta (l'ultima vera, con solo 0x011B cambiato). Senza pausa in mezzo, per la centrale è un unico messaggio
// con CRC errato e tace; il webserver riceve una risposta valida. Nessuna sovrapposizione sul bus.
// Provati e scartati: due byte accodati (il webserver abbandona la lettura) e ultimo byte della domanda coperto
// (vince il webserver, la centrale risponde).
// La copia vale 20 s: poi un giro passa alla centrale, così i dati della zona 1 restano aggiornati.
struct WsSpoof {
  uint8_t reply[109] = {};
  uint32_t replyAt = 0, sent = 0, missed = 0;
  bool ready = false;
};
static WsSpoof wsSpoof;
constexpr uint32_t WS_SPOOF_FRESH_MS = 20000;
constexpr size_t WS_SPOOF_FLAG = 3 + 0x1B * 2;

static bool wsSpoofWanted() { return wsFlowActive() && wsFlow.state != WF_CLOSE; }

// Da processRxFrame, per ogni risposta riconosciuta della centrale 1.
static void wsSpoofObserve(uint16_t start, uint16_t count, const uint8_t *data, size_t size, uint32_t now) {
  if (start == 0x0100 && count == 0x34 && size == sizeof wsSpoof.reply) {
    memcpy(wsSpoof.reply, data, size);
    wsSpoof.replyAt = now;
  } else if (start == 0x0050 && wsSpoofWanted()) {
    wsSpoof.ready = true;                        // la prossima domanda (tra ~15 ms) è quella della zona 1
  }
}

static void wsSpoofRun() {
  if (!wsSpoof.ready) return;
  wsSpoof.ready = false;
  if (!wsSpoofWanted() || busMode != PASSIVO || rlen || busSerial.available() > 6 ||
      (wsJobActive() && wsJob->waiting) || !wsSpoof.replyAt || millis() - wsSpoof.replyAt > WS_SPOOF_FRESH_MS) return;
  if (wsSpoof.reply[WS_SPOOF_FLAG + 1] == 1) return;   // schermata aperta davvero
  static const uint8_t ask[8] = {0x01, 0x03, 0x01, 0x00, 0x00, 0x34, 0x45, 0xE1};
  uint8_t f[sizeof wsSpoof.reply];               // pronta prima della domanda
  memcpy(f, wsSpoof.reply, sizeof f);
  f[WS_SPOOF_FLAG] = 0;
  f[WS_SPOOF_FLAG + 1] = 1;
  const uint16_t crc = AirzoneRtu::crc16(f, sizeof f - 2);
  f[sizeof f - 2] = crc & 0xFF;
  f[sizeof f - 1] = crc >> 8;
  const uint32_t t0 = micros();
  while (rlen < sizeof ask) {
    if (micros() - t0 > 60000) { wsSpoof.missed++; return; }
    const int b = busSerial.available() ? busSerial.read() : -1;
    if (b < 0) continue;
    rbuf[rlen++] = b;                            // se non è la domanda attesa la gestisce pollBus()
    rawBytes++;
    rxBytesWindow++;
    lastBusByte = lastBusRxMs = millis();
    lastWireUs = micros();
    if (uint8_t(b) != ask[rlen - 1]) { wsSpoof.missed++; return; }
  }
  delayMicroseconds(300);                        // il webserver rilascia la linea; meno della pausa tra messaggi
  if (busSerial.available()) { wsSpoof.missed++; return; }
  digitalWrite(pinDERE, HIGH);
  busSerial.write(f, sizeof f);
  busSerial.flush(true);
  digitalWrite(pinDERE, LOW);
  lastWireUs = micros();
  busRecFrame(ask, sizeof ask, false, true);
  busRecFrame(f, sizeof f, true, true);
  rlen = 0;
  passiveRead = {};
  lastBusByte = lastForeignPollMs = millis();
  wsSpoof.sent++;
}
