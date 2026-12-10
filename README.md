# GridGuard — ESP32 Power Distribution Control System

SCADA-style controller for a small distribution board/substation, running on an ESP32.

## Features
- **4 feeders** switched via relays/contactors driving breaker coils
- **True-RMS measurement** of feeder currents and bus voltage (2 cycles @ 50 Hz)
- **Protection:** IEC 60255 standard-inverse IDMT overcurrent + instantaneous trip
- **Auto-reclose:** 2 shots (5 s, 15 s dead times) → lockout; reclaim after 60 s
- **Voltage supervision:** under/overvoltage, dead-bus detection
- **Priority load shedding** against transformer capacity, with hysteresis-based restoration
- **Cold-load pickup:** staggered feeder energisation after boot / overvoltage
- **Live web dashboard** + JSON API, token-protected remote control
- **Event log:** RAM ring buffer + LittleFS CSV with rotation, NTP timestamps (EAT)

## Wiring (ADC1 pins only — ADC2 is unusable with WiFi on)

| Feeder | Relay GPIO | CT input GPIO |
|-------:|:----------:|:-------------:|
| 1 | 25 | 34 |
| 2 | 26 | 35 |
| 3 | 27 | 32 |
| 4 | 14 | 33 |

- Bus voltage sensor (ZMPT101B or isolated VT) → GPIO 36 (VP)
- Status LED → GPIO 2, alarm buzzer → GPIO 13

Sensor outputs must be biased to ~1.65 V and stay within 0–3.3 V. **Never connect mains directly to the ESP32.**

## Setup
1. Open `GridGuard/GridGuard.ino` in the Arduino IDE (ESP32 core 2.x or 3.x).
2. Set `WIFI_SSID`, `WIFI_PASS` and `API_TOKEN`.
3. Edit the `CFG[]` table with your feeder names, priorities, pickup currents and TMS.
4. Set `TRANSFORMER_CAPACITY_A`.
5. For bench tests without a voltage sensor, set `VT_INSTALLED = false`.
6. Flash, then open the IP printed on Serial (115200 baud). If WiFi fails, connect to the `GridGuard-Setup` access point.

### Calibration
Set `CAL_MODE = true`, apply a known load and read the raw RMS counts from Serial:
`CT_CAL[i] = known_amps / raw_counts`, `VT_CAL = known_volts / raw_counts`.

## API

| Method | Endpoint | Description |
|-------|----------|-------------|
| GET | `/` | Dashboard |
| GET | `/api/status` | Live JSON status |
| GET | `/api/log` | Recent events (JSON) |
| GET | `/api/log.csv` | Full event log file |
| POST | `/api/cmd` | Control (header `X-Token`) |

`/api/cmd` parameters: `action` = `open` \| `close` \| `reset` \| `ack` \| `emergency_off`, plus `feeder` = 0–3 where needed.

```bash
curl -X POST -H "X-Token: change-me-token" -d "action=open&feeder=2" http://<ip>/api/cmd
```

## Safety
Intended for learning, labs and low-voltage panels. Real grid feeders need certified protection relays; use GridGuard as a monitoring and control layer on top of them.
