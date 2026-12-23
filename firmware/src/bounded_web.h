#pragma once
// WebServer con attese limitate.
// Il server web gira dentro loop(), insieme alla lettura del bus. NetworkClient::write() ritenta 10 volte
// da 1 s: un client che smette di leggere (pagina chiusa, Wi-Fi perso) fermava il loop per 10 s e il
// watchdog riavviava la scheda. Qui un client fermo viene scollegato dopo HTTP_STALL_MS.
#include <WebServer.h>
#include <esp_task_wdt.h>
#include <lwip/sockets.h>

constexpr uint32_t HTTP_STALL_MS = 2000;       // nessun byte accettato dal client → scollegato
constexpr uint32_t HTTP_RESPONSE_MS = 15000;   // durata massima di un'intera risposta
constexpr uint32_t HTTP_STALL_BUSY_MS = 250;    // le stesse due attese mentre il bus ha bisogno del loop
constexpr uint32_t HTTP_RESPONSE_BUSY_MS = 1500;
constexpr uint32_t HTTP_LINE_MS = 1500;        // attesa di una riga della richiesta
constexpr uint32_t HTTP_IDLE_MS = 5000;        // connessione aperta senza richiesta (non ferma il loop)

class BoundedWebServer : public WebServer {
public:
  explicit BoundedWebServer(int port) : WebServer(port) {}

  // true durante una sequenza Wi-Fi del webserver: le scritture sul bus hanno finestre di decine di ms e
  // un client lento, tenendo fermo il loop, le farebbe perdere quasi tutte (visto il 23 dic 2026).
  bool busBusy = false;

  // Come WebServer::handleClient(), con attese di lettura più brevi.
  void handleClient() override {
    if (_currentStatus == HC_NONE) {
      _currentClient = _server.accept();
      if (!_currentClient) {
        if (_nullDelay) delay(1);
        return;
      }
      _currentStatus = HC_WAIT_READ;
      _statusChange = millis();
    }
    bool keep = false;
    if (_currentClient.connected()) {
      if (_currentClient.available()) {
        _currentClient.setTimeout(HTTP_LINE_MS);
        // limita anche la chiusura del socket, che altrimenti può attendere fino a 20 s
        const timeval tv = {HTTP_STALL_MS / 1000, (HTTP_STALL_MS % 1000) * 1000};
        _currentClient.setSocketOption(SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
        _responseStarted = false;
        _chunked = false;
        if (_parseRequest(_currentClient)) {
          _contentLength = CONTENT_LENGTH_NOT_SET;
          _responseCode = 0;
          _clearResponseHeaders();
          _handleRequest();
        }
      } else if (millis() - _statusChange <= HTTP_IDLE_MS) {
        keep = true;
      }
    }
    if (!keep) {
      _currentClient = NetworkClient();
      _currentStatus = HC_NONE;
      _currentUpload.reset();
      _currentRaw.reset();
    } else {
      yield();
    }
  }

  // Scrive tutto oppure scollega il client. false = client perso: le scritture successive escono subito.
  bool writeAll(const void *data, size_t size) {
    const uint8_t *p = static_cast<const uint8_t *>(data);
    if (!_responseStarted) { _responseStarted = true; _responseAt = millis(); }
    uint32_t progressAt = millis();
    const uint32_t stallMs = busBusy ? HTTP_STALL_BUSY_MS : HTTP_STALL_MS;
    const uint32_t responseMs = busBusy ? HTTP_RESPONSE_BUSY_MS : HTTP_RESPONSE_MS;
    while (size) {
      const int fd = _currentClient.fd();
      if (fd < 0) return false;
      const int n = ::send(fd, p, size, MSG_DONTWAIT);
      if (n > 0) {
        p += n; size -= n;
        progressAt = millis();
        esp_task_wdt_reset();                  // c'è progresso, e la durata totale è comunque limitata
      } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        _currentClient.stop();
        return false;
      }
      if (size && (millis() - progressAt > stallMs || millis() - _responseAt > responseMs)) {
        _currentClient.stop();
        return false;
      }
      if (size && n <= 0) delay(5);
    }
    return true;
  }

  // Le versioni di WebServer scrivono su una copia del client, fuori da writeAll().
  void chunkResponseBegin(const char *contentType) {
    setContentLength(CONTENT_LENGTH_UNKNOWN);
    send(200, contentType, "");
  }
  bool chunkWrite(const char *data, size_t length) {
    if (!length) return true;                  // un blocco vuoto chiuderebbe la risposta
    if (!_chunked) return writeAll(data, length);
    char head[12];
    const int n = snprintf(head, sizeof head, "%x\r\n", unsigned(length));
    return writeAll(head, n) && writeAll(data, length) && writeAll("\r\n", 2);
  }
  void chunkResponseEnd() {
    if (_chunked) writeAll("0\r\n\r\n", 5);
    _chunked = false;
  }

protected:
  size_t _currentClientWrite(const char *b, size_t l) override { return writeAll(b, l) ? l : 0; }
  size_t _currentClientWrite_P(PGM_P b, size_t l) override { return writeAll(b, l) ? l : 0; }

private:
  bool _responseStarted = false;
  uint32_t _responseAt = 0;
};
