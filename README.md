<p align="center">
  <img src="assets/logo.svg" alt="Airzone ESP32 Gateway" width="440">
</p>

<h1 align="center">Airzone ESP32 Gateway</h1>

<p align="center">
  Gateway open source su ESP32 per leggere (e comandare) un impianto di climatizzazione
  <b>Airzone</b> sul bus domotico <b>RS-485 / Modbus RTU</b>, con pagina web integrata,
  integrazione Home Assistant via MQTT e aggiornamento OTA.
</p>

---

## Cos'è

Le centraline Airzone AZ6/Flexa espongono un bus domotico Modbus RTU documentato nel
[manuale di integrazione ufficiale Airzone](https://doc.airzonecloud.com/Documentation/AZ6/X6/MI_AZX6_MODBUS_MUL.pdf).
Questo progetto usa **solo quel protocollo ufficiale**: l'ESP32 si collega al bus, legge i
registri delle zone (temperatura, setpoint, modalità, umidità, richieste) e può scriverli
come qualsiasi integratore Modbus. Nessun reverse engineering, nessun attacco: è lo stesso
canale che Airzone mette a disposizione per domotica di terze parti.

L'ESP32 può lavorare in due modi, scelti in automatico:

- **Passivo** — ascolta il bus mentre il webserver Airzone originale fa da master. Non scrive nulla.
- **Master** — se sul bus non c'è nessun master (es. webserver assente), risponde lui alla
  centrale e interroga le zone.

## Caratteristiche

- 🌡️ Lettura zone: temperatura, setpoint, umidità, modalità, richiesta caldo/freddo
- 🎛️ Comandi: on/off zona, setpoint, modalità impianto (da master)
- 🌐 Pagina web in italiano servita dal firmware (compressa, mDNS `airzone-sniffer.local`)
- 🏠 Integrazione **Home Assistant** via MQTT discovery
- 🔄 Aggiornamento **OTA** (ArduinoOTA + upload dalla pagina web)
- 📟 Scansione automatica indirizzi 1–250, multi-centralina
- 🧩 Case stampabile in 3D incluso (`hardware/case/`)

## Cosa serve

| Componente | Note |
|---|---|
| **ESP32** (devkit, es. ESP32-DevKitC / WROOM-32) | il cervello del gateway |
| **Transceiver RS-485 TTL** (MAX485 / MAX3485 / SP3485) | converte UART ↔ RS-485; DE/RE su un unico GPIO |
| **Step-down 12 V → 5 V** (es. MP1584) | il bus Airzone porta 12 V: alimenta l'ESP32 dal bus |
| Morsetti / connettore | per agganciarsi al bus della centralina |
| (opz.) stampa 3D del case | file in `hardware/case/` |

## Come si collega

Il bus Airzone è **RS-485 a 2 fili (A, B) + 12 V + GND** sullo stesso connettore della
centralina (nelle foto, connettori tipo J17 / J22). Parametri bus: **19200 baud, 8E1**
(8 bit dati, parità pari, 1 stop), frame terminato da ≥ 1,75 ms di silenzio.

```
 Centralina Airzone            MAX485 (TTL)             ESP32
 ┌───────────────┐          ┌──────────────┐        ┌───────────┐
 │ A  ───────────┼──────────┤ A        RO ─┼────────┤ GPIO16 RX │
 │ B  ───────────┼──────────┤ B        DI ─┼────────┤ GPIO17 TX │
 │                │          │     DE+RE ───┼────────┤ GPIO4     │
 │ 12V ──────┐    │          │ VCC ─ 3V3/5V─┼────────┤ 3V3/5V    │
 │ GND ──┐   │    │          │ GND ─────────┼────────┤ GND       │
 └───────┼───┼────┘          └──────────────┘        └───────────┘
         │   │
         │   └──► step-down 12V→5V ──► ESP32 5V (VIN)
         └──────► GND comune
```

Pin di default nel firmware (configurabili da codice):

| Segnale | GPIO |
|---|---|
| RX (RO) | 16 |
| TX (DI) | 17 |
| DE + RE | 4 |

> ⚠️ **A e B non invertiti.** Se non vedi frame validi, prova a scambiare A/B.
> L'ESP32 e il transceiver lavorano a 3,3 V: usa un modulo RS-485 compatibile 3,3 V.

## Flash del firmware

### Opzione A — PlatformIO (dai sorgenti)

```bash
cd firmware
pio run -t upload
```

Lo script `tools/embed_web.py` rigenera automaticamente `src/web_gz.h` dalla pagina
`web/index.html` prima di ogni build. Dipendenza libreria: `knolleary/PubSubClient`.

### Opzione B — binario già compilato

In `firmware/prebuilt/airzone-gateway.bin`:

```bash
esptool.py --chip esp32 --port /dev/ttyUSB0 --baud 921600 write_flash 0x10000 firmware/prebuilt/airzone-gateway.bin
```

## Primo avvio

1. Al primo avvio l'ESP32 crea un access point **`AirzoneSniffer`** (password `airzone123`).
2. Collegati e apri `http://192.168.4.1/`.
3. Imposta la tua rete WiFi dalla pagina (salvata in NVS): l'ESP32 si riavvia sulla tua LAN.
4. Poi raggiungibile su `http://airzone-sniffer.local/` (mDNS).

> Le credenziali WiFi **non** sono nel codice: si inseriscono dalla pagina web e restano
> sulla scheda. Cambia la password dell'access point di default prima dell'uso in produzione.

## Home Assistant (MQTT)

Dalla pagina web abiliti MQTT indicando broker, porta (1883), utente e password del tuo
broker. Il firmware pubblica le entità via MQTT discovery: compaiono in automatico in Home
Assistant come climate/sensori per ogni zona.

## Struttura del repo

```
firmware/        sorgenti ESP32 (PlatformIO) + binario precompilato
  src/           main.cpp, airzone_rtu.h, ha_mqtt.inc, stats.inc, web_gz.h (generato)
  web/           pagina web (index.html, compressa in web_gz.h al build)
  tools/         embed_web.py (genera web_gz.h)
  prebuilt/      firmware .bin pronto da flashare
hardware/case/   case stampabile 3D (STL, 3MF, sorgente OpenSCAD)
assets/photos/   foto PCB e connettori del bus
```

## Foto

| PCB centralina | Connettore bus |
|---|---|
| ![PCB](assets/photos/pcb_1.jpg) | ![Connettore](assets/photos/j17_zoom.jpg) |

## Note legali

Progetto non ufficiale, **non affiliato ad Airzone**. Usa l'interfaccia Modbus pubblicata
da Airzone per l'integrazione domotica. "Airzone" è un marchio del rispettivo proprietario,
citato solo per interoperabilità. Nessuna garanzia: collegarsi al bus di un impianto è a
tuo rischio. Verifica sempre il tuo contratto di assistenza/garanzia.

## Licenza

[MIT](LICENSE).
