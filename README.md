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

## Raw UART diagnostic logger (115200 baud)

For communication debugging, use **[diagnostics/RD03D_Raw_UART_Logger/RD03D_Raw_UART_Logger.ino](diagnostics/RD03D_Raw_UART_Logger/RD03D_Raw_UART_Logger.ino)** instead of the main sketch.

This diagnostic uses **115200 baud for Serial Monitor** (same as the main sketch), while the sensor UART remains **256000 baud**. It reports live `HEALTH` counts and `LONG_GAP_MS` events, and captures bounded, consecutive windows of **2048 raw UART bytes** for inspection. Unlike the earlier full-speed version, it **does not** print every UART byte continuously: at 115200 baud, continuous hexadecimal output could overflow the serial connection.

1. Open and upload the diagnostic sketch using your normal ESP32 board and wiring.
2. Open Serial Monitor at **115200 baud** and reset the ESP32 if necessary to see the startup banner.
3. The first **2048 bytes after boot** are captured automatically. When the full `BEGIN RAW UART CAPTURE ... END RAW UART CAPTURE` block prints, save it.
4. Type `x` and click Send for another sample while someone moves in front of the sensor; wait for the capture block to finish.
5. Record `HEALTH` output for about one minute too, and send it for analysis. Re-upload the main sketch to return to normal tracking.

The recorded data is the RD-03D's processed UART bytes, **not** raw radar RF/IQ samples. Timestamps indicate when the ESP32 reads bytes, not precisely when they arrived at the GPIO.
