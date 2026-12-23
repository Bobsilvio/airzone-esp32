// ---- sequenza Wi-Fi del webserver, uguale a quella del termostato (registrata il 23 dic 2026) ----
// Il webserver legge la casella dei comandi (0x1000) SOLO mentre un termostato è nella schermata
// "Webserver", cioè con il registro 0x1B della zona a 1: senza, i comandi restano lì senza effetto.
// Quel registro è in sola lettura (la centrale rifiuta le funzioni 6, 16 e 22 con codice 4), quindi
// la schermata va aperta a mano; il resto lo fa l'ESP32.
// Per collegarsi usa il BSSID scritto nel blocco rete: va preso da una ricerca appena fatta, perché
// quello memorizzato può essere di un punto d'accesso che non c'è più.
//   schermata aperta → cerca reti (01 03) → rete a 0x1020 → applica (01 04) → esito a 0x1001 → riposo (01 01)
enum WsFlowState : uint8_t { WF_NONE, WF_OPEN, WF_SCAN, WF_APPLY, WF_JOIN, WF_CLOSE };
struct WsFlow {
  WsFlowState state = WF_NONE;
  uint8_t kind = 0;                // 2 cerca reti, 3 rete dalla pagina, 4 ripristino
  bool sent = false, failed = false;   // sent: comando finale consegnato alla centrale
  uint8_t closeTries = 0;
  uint32_t id = 0, since = 0;      // since = inizio dello stato corrente
  String ssid, pass;
  char msg[72] = "";
};
static WsFlow wsFlow;
constexpr uint32_t WS_OPEN_MS = 180000;    // tempo per aprire la schermata sul termostato
constexpr uint32_t WS_SCAN_MS = 60000;
constexpr uint32_t WS_JOIN_MS = 120000;

static bool wsFlowActive() { return wsFlow.state != WF_NONE; }

static void wsFlowEnter(WsFlowState s) { wsFlow.state = s; wsFlow.since = millis(); }

// Prepara un'operazione sul bus; gli step li riempie il chiamante.
static bool wsFlowJob(uint8_t count, String &err) {
  if (!wsJobStart(wsFlow.kind, err)) return false;
  wsJob->id = wsFlow.id;
  wsJob->count = count;
  return true;
}

static void wsFlowClose(bool failed, const char *msg) {
  wsFlow.failed = failed;
  strlcpy(wsFlow.msg, msg, sizeof wsFlow.msg);
  wsFlow.pass = "";
  if (wsJobActive()) wsJobFinish(WJ_FAILED, msg);
  wsFlow.closeTries = 0;
  wsFlowEnter(WF_CLOSE);
}

static bool wsFlowStart(uint8_t kind, const String &ssid, const String &pass, String &err) {
  if (wsFlowActive()) { err = "un'operazione Wi-Fi è già in corso"; return false; }
  if (!wsJob) { err = "memoria non disponibile"; return false; }
  if (wsJobActive()) { err = "un'operazione Wi-Fi è già in corso"; return false; }
  if (!stockWsPresent()) { err = "webserver Airzone non presente sul bus"; return false; }
  wsFlow = WsFlow{};
  wsFlow.kind = kind;
  wsFlow.id = ++wsJobNextId;
  wsFlow.ssid = ssid;
  wsFlow.pass = pass;
  wsFlowEnter(WF_OPEN);
  return true;
}

static void wsFlowTick(uint32_t now) {
  if (!wsFlowActive() || !wsJob) return;
  String err;
  const uint32_t age = now - wsFlow.since;
  if ((wsFlow.state == WF_SCAN || wsFlow.state == WF_APPLY) && wsJob->stage == WJ_FAILED) {
    char m[72]; strlcpy(m, wsJob->msg, sizeof m);
    wsFlowClose(true, m);
    return;
  }
  switch (wsFlow.state) {
    case WF_OPEN:
      if (age > WS_OPEN_MS) { wsFlowClose(true, "schermata Webserver non aperta sul termostato"); return; }
      if (!wsScreenOpen(now)) return;
      if (!wsFlowJob(1, err)) return;
      wsSetCommandStep(wsJob->steps[0], 3);
      wsNetCount = 0;
      wsFlowEnter(WF_SCAN);
      return;
    case WF_SCAN: {
      if (!wsJobActive() && wsFlow.kind == 2) wsFlow.sent = true;
      if (age > WS_SCAN_MS) { wsFlowClose(true, "il webserver non ha restituito l'elenco delle reti"); return; }
      if (wsJobActive() || !wsNetCount || int32_t(wsNetsAt - wsFlow.since) <= 0) return;
      if (wsFlow.kind == 2) { wsFlowClose(false, "ricerca reti completata"); return; }
      bool found = false;
      for (uint8_t i = 0; wsNets && i < wsNetCount; i++) found |= wsFlow.ssid == wsNets[i].ssid;
      if (!found) { wsFlowClose(true, "il webserver non vede la rete da collegare"); return; }
      if (!wsFlowJob(0, err)) return;
      wsSetNetworkSteps(wsFlow.ssid, wsFlow.pass);
      wsFlowEnter(WF_APPLY);
      return;
    }
    case WF_APPLY:
      if (wsJobActive()) return;
      wsFlow.sent = true;
      wsFlowEnter(WF_JOIN);
      return;
    case WF_JOIN:
      // Eseguito il comando (~40 s) il webserver lo conferma a 0x1001. Lo stato completo lo riscrive solo
      // se è cambiato, quindi vale anche una risposta in LAN successiva alla conferma.
      if (!wsCmdDoneAt || int32_t(wsCmdDoneAt - wsFlow.since) <= 0) {
        if (age > WS_JOIN_MS) wsFlowClose(true, "rete inviata, ma il webserver non ha confermato");
        return;
      }
      if (!wsOnline || int32_t(wsLastSeen - wsCmdDoneAt) <= 0) wsProbeRequested = true;
      if ((wsLink.at && int32_t(wsLink.at - wsFlow.since) > 0 && wsLink.flags[0] == 1 && wsLink.ip[0]) ||
          (wsOnline && int32_t(wsLastSeen - wsCmdDoneAt) > 0))
        wsFlowClose(false, "webserver collegato al Wi-Fi");
      else if (age > WS_JOIN_MS)
        wsFlowClose(true, "rete inviata, ma il webserver non si è collegato");
      return;
    case WF_CLOSE:
      // Casella a riposo, altrimenti il webserver potrebbe ripetere il comando.
      if (wsJobActive()) return;
      if (wsFlow.closeTries && (wsJob->stage == WJ_DONE || wsFlow.closeTries >= 3)) {
        wsFlow.state = WF_NONE;
        return;
      }
      if (age < 1000 || (wsFlow.closeTries && age < 5000)) return;
      if (!wsFlowJob(1, err)) { if (age > 60000) wsFlow.state = WF_NONE; return; }
      wsSetCommandStep(wsJob->steps[0], 1);
      wsFlow.closeTries++;
      return;
    default: return;
  }
}
