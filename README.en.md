<p align="center">
  <img src="assets/logo.svg" alt="Airzone ESP32 Gateway" width="440">
</p>

<h1 align="center">Airzone ESP32 Gateway</h1>

<p align="center">
  <a href="README.md">🇮🇹 Italiano</a> ·
  <b>🇬🇧 English</b> ·
  <a href="README.es.md">🇪🇸 Español</a>
</p>

<p align="center">
  Open-source ESP32 gateway to read (and control) an <b>Airzone</b> HVAC system over the
  <b>RS-485 / Modbus RTU</b> home-automation bus, with a built-in web page, Home Assistant
  integration over MQTT and OTA updates.
</p>

---

## What it is

Airzone AZ6/Flexa centrals expose a Modbus RTU automation bus documented in the
[official Airzone integration manual](https://doc.airzonecloud.com/Documentation/AZ6/X6/MI_AZX6_MODBUS_MUL.pdf).
This project uses **only that official protocol**: the ESP32 joins the bus, reads the zone
registers (temperature, setpoint, mode, humidity, demand) and can write them like any Modbus
integrator. No reverse engineering, no exploits — it is the very channel Airzone provides for
third-party automation.

The ESP32 runs in two modes, chosen automatically:

- **Passive** — listens to the bus while the original Airzone webserver acts as master. Writes nothing.
- **Master** — if no master is present on the bus (e.g. webserver absent), it answers the
  central itself and polls the zones.

## Features

- 🌡️ Zone readout: temperature, setpoint, humidity, mode, heat/cool demand
- 🎛️ Commands: zone on/off, setpoint, system mode (as master)
- 🌐 Web page served by the firmware (gzip-compressed, mDNS `airzone-sniffer.local`)
- 🏠 **Home Assistant** integration via MQTT discovery
- 🔄 **OTA** updates (ArduinoOTA + upload from the web page)
- 📟 Automatic address scan 1–250, multi-central
- 🧩 3D-printable case included (`hardware/case/`)

## What you need

| Part | Notes |
|---|---|
| **ESP32** (devkit, e.g. ESP32-DevKitC / WROOM-32) | the gateway's brain |
| **RS-485 TTL transceiver** (MAX485 / MAX3485 / SP3485) | UART ↔ RS-485; DE/RE on a single GPIO |
| **USB charger 220V → 5V** + USB-C cable | powers the ESP32 from mains (like a phone charger): the central already has 220 V |
| Terminals / connector | to tap into the central's bus |
| (opt.) 3D-printed case | files in `hardware/case/` |

## Wiring

From the Airzone bus you only need the **2 RS-485 wires (A, B) + GND**. The ESP32 is **not**
powered from the bus: use a plain **220V → 5V USB charger** with a USB-C cable (the central is
already wired to 220 V mains). The bus GND must still be connected as a common reference.
Bus parameters: **19200 baud, 8E1** (8 data bits, even parity, 1 stop), frame ends after
≥ 1.75 ms of silence.

<p align="center">
  <img src="assets/wiring.svg" alt="Airzone ESP32 wiring diagram" width="760">
</p>

Default firmware pins (configurable in code):

| Signal | GPIO |
|---|---|
| RX (from RO) | 16 |
| TX (to DI) | 17 |
| DE + RE | 4 |

> ⚠️ **A and B not swapped.** If you see no valid frames, try swapping A/B.
> The ESP32 and transceiver run at 3.3 V: use a 3.3 V-compatible RS-485 module.

## Flashing the firmware

### Option A — PlatformIO (from source)

```bash
cd firmware
pio run -t upload
```

`tools/embed_web.py` regenerates `src/web_gz.h` from `web/index.html` before every build.
Library dependency: `knolleary/PubSubClient`.

### Option B — prebuilt binary

In `firmware/prebuilt/airzone-gateway.bin`:

```bash
esptool.py --chip esp32 --port /dev/ttyUSB0 --baud 921600 write_flash 0x10000 firmware/prebuilt/airzone-gateway.bin
```

## First boot

1. On first boot the ESP32 creates an access point **`AirzoneSniffer`** (password `airzone123`).
2. Connect and open `http://192.168.4.1/`.
3. Set your WiFi network from the page (stored in NVS): the ESP32 reboots onto your LAN.
4. Then reachable at `http://airzone-sniffer.local/` (mDNS).

> WiFi credentials are **not** in the code: you enter them from the web page and they stay on
> the board. Change the default access-point password before production use.

## Home Assistant (MQTT)

From the web page enable MQTT with your broker host, port (1883), user and password. The
firmware publishes entities via MQTT discovery: they appear automatically in Home Assistant
as climate/sensors for each zone.

## Repository layout

```
firmware/        ESP32 sources (PlatformIO) + prebuilt binary
  src/           main.cpp, airzone_rtu.h, ha_mqtt.inc, stats.inc, web_gz.h (generated)
  web/           web page (index.html, compressed into web_gz.h at build time)
  tools/         embed_web.py (generates web_gz.h)
  prebuilt/      ready-to-flash firmware .bin
hardware/case/   3D-printable case (STL, 3MF, OpenSCAD source)
assets/photos/   PCB and bus-connector photos
```

## Photos

| Central PCB | Bus connector |
|---|---|
| ![PCB](assets/photos/pcb_1.jpg) | ![Connector](assets/photos/j17_zoom.jpg) |

## Legal notice

Unofficial project, **not affiliated with Airzone**. It uses the Modbus interface published
by Airzone for home-automation integration. "Airzone" is a trademark of its respective owner,
mentioned only for interoperability. No warranty: connecting to a system's bus is at your own
risk. Always check your service/warranty agreement.

## License

[MIT](LICENSE).
