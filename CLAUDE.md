# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Wearable clinical gait analysis system. Seven BNO055 IMU sensors worn on the body stream quaternion + IMU data to a Teensy 4.1 microcontroller, which forwards data (over USB Serial for direct use, and over a hardware UART to an optional ESP32-C3 WiFi bridge). A Flask + SocketIO web server processes the data and drives a real-time browser dashboard with a Three.js 3D skeleton, live Plotly joint angle charts, and PDF clinical report generation.

## Repository Layout

```
firmware/
  teensy_imu/teensy_imu.ino   # Teensy 4.1 firmware (main sensor code)
  esp32_bridge/esp32_bridge.ino  # Optional WiFi bridge (ESP32-C3)
gait_app/
  app.py                # Flask + SocketIO server (entry point)
  serial_reader.py      # USB serial reader + simulated IMU
  gait_processor.py     # All quaternion math and gait parameter computation
  report_generator.py   # ReportLab PDF clinical report
  test_serial.py        # Hardware diagnostic tool (run before app.py)
  requirements.txt
  templates/index.html  # Single-page dashboard
  static/css/style.css
  static/js/skeleton3d.js   # Three.js full-body skeleton
  static/js/dashboard.js    # Socket.IO client, Plotly charts, UI logic
  patients/             # Saved CSV exports
  reports/              # Generated PDF reports
```

## Running the App

```bash
cd gait_app
pip install -r requirements.txt --break-system-packages

# Validate hardware before launching
python test_serial.py               # auto-detect Teensy
python test_serial.py /dev/cu.usbmodemXXXX  # specify port

# Launch server
python app.py --sim                 # no hardware (simulated walking data)
python app.py                       # auto-detect Teensy USB
python app.py --port /dev/cu.usbmodemXXXX  # explicit port
```

Web UI is at `http://localhost:8800` (not 5000 — `--wport` defaults to 8800).

## Hardware & Serial Protocol

**Sensor → bus mapping (Teensy firmware):**
| ID | Body Part | I2C Bus | I2C Addr |
|----|-----------|---------|----------|
| S0 | Pelvis | Wire2 (SDA=25, SCL=24) | 0x28 |
| S1 | Left Thigh | Wire (SDA=18, SCL=19) | 0x28 |
| S2 | Right Thigh | Wire1 (SDA=17, SCL=16) | 0x29 |
| S3 | Left Calf | Wire (SDA=18, SCL=19) | 0x29 |
| S4 | Right Calf | Wire2 (SDA=25, SCL=24) | 0x29 |
| S5 | Left Foot | Wire1 (SDA=17, SCL=16) | 0x28 |
| S6 | Right Foot | SoftWire (SDA=9, SCL=10) | 0x28 |

**Serial routing:**
- Teensy USB (`Serial`, 115200 baud) → outputs **both** full JSON packets and `[TEENSY]` debug lines. Used by `test_serial.py` and `app.py` directly.
- Teensy `Serial1` (TX=Pin1, 460800 baud) → ESP32-C3 WiFi bridge (optional).

**JSON packet format (50 Hz):**
```json
{"t":12345,"s":[{"id":0,"q":[w,x,y,z],"a":[ax,ay,az],"g":[gx,gy,gz]}, ...]}
```
Quaternion `q` is NDOF fusion output (unit quaternion). Accelerometer `a` is m/s². Gyroscope `g` is deg/s.

**BNO055 wiring requirements (critical):**
- I2C clock must be 100 kHz (not 400 kHz) — two Adafruit breakouts share each bus and their parallel 4.7 kΩ pull-ups give 2.35 kΩ, which fails at 400 kHz and causes reset loops (LEDs blink).
- Firmware waits 800 ms after power-on before any I2C communication (BNO055 boot time).
- Use `setExtCrystalUse(false)` — most breakout boards have no external crystal soldered.

## Architecture: Data Flow

```
BNO055 sensors
    ↓  I2C (100 kHz)
Teensy 4.1 (teensy_imu.ino)
    ↓  USB Serial 115200 / Serial1 UART 460800
SerialReader._read_loop()       ← brace-counting JSON parser
    ↓  thread-safe Queue
sensor_loop() in app.py         ← daemon thread
    ↓
GaitProcessor.process(packet)   ← quaternion math + gait event detection
    ↓
SocketIO emit 'sensor_data' @50Hz + 'params_update' @5Hz
    ↓
Browser dashboard
    ├── skeleton3d.js → Three.js 3D skeleton (world-space quaternions)
    └── dashboard.js  → Plotly charts + angle cards + param cards
```

## Gait Processor Details

All computation is in `gait_processor.py`. Key concepts:

**Calibration (N-Pose):** `GaitProcessor.start_calibration()` averages 150 samples (~3 sec). Stores `ref_quat[i]` per sensor. Every subsequent reading applies `q_body = ref_quat[i].conjugate * q_raw`.

**Joint angles:** Relative quaternion between adjacent segments: `q_rel = q_proximal.conjugate * q_distal`. Sagittal angle = `2 * atan2(x, w)` of the relative quaternion.

**Joint pairs:**
- Hip = S0 (pelvis) + S1/S2 (thigh)
- Knee = S1/S2 (thigh) + S3/S4 (calf)
- Ankle = S3/S4 (calf) + S5/S6 (foot)

**Gait events:** Heel contact detected by foot accelerometer spike > 14 m/s²; toe-off by gyroscope magnitude > 120 deg/s. 250 ms cooldown between same-foot events.

## Three.js Skeleton Architecture

`skeleton3d.js` builds a hierarchical skeleton in `GaitSkeleton`. The pelvisGroup (S0) is the root. All upper body parts (spine, shoulders, arms, head) are static geometry parented to pelvisGroup — they follow pelvis rotation without extra sensors. Left and right leg chains (thigh → calf → foot) get quaternion updates from S1–S6.

Quaternion update per sensor: `q_local = q_parent_world.invert() * q_sensor_world` — converts world-space IMU quaternions to Three.js parent-relative rotations.

## SocketIO Events

| Direction | Event | Payload | Rate |
|-----------|-------|---------|------|
| server→client | `sensor_data` | `{angles, quats, calibrated, t}` | 50 Hz |
| server→client | `params_update` | gait params dict | 5 Hz |
| server→client | `calib_status` | `{calibrated, calibrating}` | on change |
| server→client | `session_event` | session/patient/report state | on change |
| client→server | `calibrate` | — | on click |
| client→server | `start_session` | — | on click |
| client→server | `stop_session` | — | on click |
| client→server | `save_csv` | — | on click |
| client→server | `generate_report` | — | on click |
| client→server | `set_patient` | patient info dict | on save |

## Firmware Upload Notes

Arduino IDE required with Teensyduino. Required libraries (install via Library Manager):
- Adafruit BNO055
- Adafruit Unified Sensor
- SoftWire (by Steve Marple)
- AsyncDelay (SoftWire dependency)

Board: Teensy 4.1. USB Type: Serial. CPU Speed: 600 MHz.

After any firmware change, run `python test_serial.py` to validate before launching `app.py`.
