<p align="center">
  <img src="assets/logo.svg" alt="Airzone ESP32 Gateway" width="440">
</p>

<h1 align="center">Airzone ESP32 Gateway</h1>

<p align="center">
  <a href="README.md">🇮🇹 Italiano</a> ·
  <a href="README.en.md">🇬🇧 English</a> ·
  <b>🇪🇸 Español</b>
</p>

<p align="center">
  Gateway de código abierto sobre ESP32 para leer (y controlar) un sistema de climatización
  <b>Airzone</b> en el bus domótico <b>RS-485 / Modbus RTU</b>, con página web integrada,
  integración con Home Assistant por MQTT y actualización OTA.
</p>

---

## Qué es

Las centrales Airzone AZ6/Flexa exponen un bus domótico Modbus RTU documentado en el
[manual de integración oficial de Airzone](https://doc.airzonecloud.com/Documentation/AZ6/X6/MI_AZX6_MODBUS_MUL.pdf).
Este proyecto usa **solo ese protocolo oficial**: el ESP32 se conecta al bus, lee los
registros de las zonas (temperatura, consigna, modo, humedad, demanda) y puede escribirlos
como cualquier integrador Modbus. Sin ingeniería inversa, sin exploits: es el mismo canal que
Airzone ofrece para la domótica de terceros.

El ESP32 funciona en dos modos, elegidos automáticamente:

- **Pasivo** — escucha el bus mientras el webserver original de Airzone actúa como maestro. No escribe nada.
- **Maestro** — si no hay ningún maestro en el bus (p. ej. webserver ausente), responde él
  mismo a la central e interroga las zonas.

## Características

- 🌡️ Lectura de zonas: temperatura, consigna, humedad, modo, demanda de calor/frío
- 🎛️ Comandos: on/off de zona, consigna, modo del sistema (como maestro)
- 🌐 Página web servida por el firmware (comprimida en gzip, mDNS `airzone-sniffer.local`)
- 🏠 Integración con **Home Assistant** por MQTT discovery
- 🔄 Actualización **OTA** (ArduinoOTA + subida desde la página web)
- 📟 Escaneo automático de direcciones 1–250, multicentral
- 🧩 Carcasa imprimible en 3D incluida (`hardware/case/`)

## Qué necesitas

| Componente | Notas |
|---|---|
| **ESP32** (devkit, p. ej. ESP32-DevKitC / WROOM-32) | el cerebro del gateway |
| **Transceptor RS-485 TTL** (MAX485 / MAX3485 / SP3485) | convierte UART ↔ RS-485; DE/RE en un único GPIO |
| **Cargador USB 220V → 5V** + cable USB-C | alimenta el ESP32 desde la red (como un cargador de móvil): la central ya tiene 220 V |
| Bornes / conector | para conectarse al bus de la central |
| (opc.) carcasa impresa en 3D | archivos en `hardware/case/` |

## Cómo se conecta

Del bus Airzone solo se necesitan los **2 hilos RS-485 (A, B) + GND**. El ESP32 **no** se
alimenta del bus: usa un **cargador USB 220V → 5V** normal con cable USB-C (la central ya está
conectada a la red de 220 V). El GND del bus debe conectarse igualmente como referencia común.
Parámetros del bus: **19200 baudios, 8E1** (8 bits de datos, paridad par, 1 stop), la trama
termina tras ≥ 1,75 ms de silencio.

<p align="center">
  <img src="assets/wiring.svg" alt="Esquema de conexiones Airzone ESP32" width="760">
</p>

Pines por defecto del firmware (configurables en el código):

| Señal | GPIO |
|---|---|
| RX (desde RO) | 16 |
| TX (hacia DI) | 17 |
| DE + RE | 4 |

> ⚠️ **A y B sin invertir.** Si no ves tramas válidas, prueba a intercambiar A/B.
> El ESP32 y el transceptor trabajan a 3,3 V: usa un módulo RS-485 compatible con 3,3 V.

## Flashear el firmware

### Opción A — PlatformIO (desde el código fuente)

```bash
cd firmware
pio run -t upload
```

`tools/embed_web.py` regenera `src/web_gz.h` a partir de `web/index.html` antes de cada build.
Dependencia de librería: `knolleary/PubSubClient`.

### Opción B — binario precompilado

En `firmware/prebuilt/airzone-gateway.bin`:

```bash
esptool.py --chip esp32 --port /dev/ttyUSB0 --baud 921600 write_flash 0x10000 firmware/prebuilt/airzone-gateway.bin
```

## Primer arranque

1. En el primer arranque el ESP32 crea un punto de acceso **`AirzoneSniffer`** (contraseña `airzone123`).
2. Conéctate y abre `http://192.168.4.1/`.
3. Configura tu red WiFi desde la página (guardada en NVS): el ESP32 se reinicia en tu LAN.
4. Luego accesible en `http://airzone-sniffer.local/` (mDNS).

> Las credenciales WiFi **no** están en el código: se introducen desde la página web y quedan
> en la placa. Cambia la contraseña del punto de acceso por defecto antes de usarlo en producción.

## Home Assistant (MQTT)

Desde la página web activas MQTT indicando el broker, el puerto (1883), el usuario y la
contraseña de tu broker. El firmware publica las entidades por MQTT discovery: aparecen
automáticamente en Home Assistant como climate/sensores para cada zona.

## Estructura del repositorio

```
firmware/        código ESP32 (PlatformIO) + binario precompilado
  src/           main.cpp, airzone_rtu.h, ha_mqtt.inc, stats.inc, web_gz.h (generado)
  web/           página web (index.html, comprimida en web_gz.h en el build)
  tools/         embed_web.py (genera web_gz.h)
  prebuilt/      firmware .bin listo para flashear
hardware/case/   carcasa imprimible en 3D (STL, 3MF, fuente OpenSCAD)
assets/photos/   fotos del PCB y del conector del bus
```

## Fotos

| PCB de la central | Conector del bus |
|---|---|
| ![PCB](assets/photos/pcb_1.jpg) | ![Conector](assets/photos/j17_zoom.jpg) |

## Aviso legal

Proyecto no oficial, **sin afiliación con Airzone**. Usa la interfaz Modbus publicada por
Airzone para la integración domótica. "Airzone" es una marca de su respectivo propietario,
citada solo por interoperabilidad. Sin garantía: conectarse al bus de una instalación es bajo
tu propia responsabilidad. Revisa siempre tu contrato de asistencia/garantía.

## Licencia

[MIT](LICENSE).
