# mmWave Radar — Spatial Awareness Prototype

Arduino ESP32 project with an Ai-Thinker RD-03D V2 radar for multi-target position tracking, experimental X/Y velocity estimation, and proximity alerts.

## Arduino sketch

Open **[mmWave_Radar/mmWave_Radar.ino](mmWave_Radar/mmWave_Radar.ino)** in Arduino IDE, select your ESP32 board, upload, and open Serial Monitor at **115200 baud**. The radar UART runs at **256000 baud**.

| RD-03D V2 | ESP32 |
| --- | --- |
| 5V | Stable 5V supply |
| GND | GND |
| TX | GPIO16 (RX2) |
| RX | GPIO17 (TX2) |

The status LED uses **GPIO2** (if supported by your board). Aim the gold antenna side at the detection area and avoid obstructing it.

## Controls

- `+` — increase proximity alert distance by 0.25 meters
- `-` — decrease proximity alert distance by 0.25 meters
- `h` — show available commands
- The sketch **automatically captures the first 180 radar UART bytes after boot** and prints them as hexadecimal in Serial Monitor
- `x` — capture another 180 raw radar UART bytes as hexadecimal (one time)

## Features

- Parses three-target 30-byte RD-03D packets
- Reports X/Y position and calculated planar distance
- Estimates velocity between matched, sufficiently recent frames
- Proximity alert with confirmation and hysteresis
- UART byte rate, valid frame rate, bad frame count, and stale-data diagnostic
- Missing data is reported as **unknown**, not a clear area

## Known issues / next work

- Sensor output is intermittent, especially when targets are still
- Many rejected/partial frames appeared in test logs: capture raw UART hex and investigate format, parser timing, and physical UART conditions
- Validate extremely high radar-reported radial speeds and positionless target readings before using them for decisions
- Target association is experimental; it is not reliable when people cross paths
- Wearer motion is not compensated; validate only with the radar stationary for now
- The prototype **is not a collision-prevention or safety-certified device**

## References

- [RD-03D Python parser](https://github.com/TimSchimansky/RD-03D-Radar)
- [Cardputer radar tracker](https://github.com/EzP41NB0W/Cardputer-Adv-People-and-Various-Beast-Detector)

## Continuous raw UART diagnostic logger

For communication debugging, use **[diagnostics/RD03D_Raw_UART_Logger/RD03D_Raw_UART_Logger.ino](diagnostics/RD03D_Raw_UART_Logger/RD03D_Raw_UART_Logger.ino)** instead of the main sketch. It does not decode or filter target frames; it records every byte seen by ESP32's radar UART as hexadecimal. This is the module's processed UART data, **not** the radar's raw RF/IQ data.

1. Open the diagnostic sketch in Arduino IDE and upload it to the ESP32 with the **same wiring**.
2. Set Serial Monitor to **921600 baud** (the radar UART remains **256000 baud**).
3. Record approximately **60 seconds**, including periods of movement and stillness, then save the whole Serial Monitor output and share it for offline analysis.
4. Re-upload the **[main sketch](mmWave_Radar/mmWave_Radar.ino)** to return to normal tracking and proximity alerts (monitor baud **115200**).

Diagnostic output includes ordered `RAW ... hex=` byte chunks, `HEALTH` lines with per-interval traffic, and `LONG_GAP` messages for gaps of more than a second with no bytes at the ESP32 receive UART. Because timestamps are assigned when code reads buffered bytes, they are approximate and can lag actual wire arrival when the CPU is busy.
