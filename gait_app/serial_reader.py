"""
serial_reader.py
────────────────
Reads JSON packets from the Teensy 4.1 over USB Serial (or from the
ESP32-C3 WebSocket bridge) and puts them on a thread-safe queue for
the Flask app to consume.

Also supports a SIMULATED MODE that generates realistic fake IMU data
so the UI can be developed and demonstrated without hardware.

Usage:
    reader = SerialReader(port='AUTO', simulated=False)
    reader.start()
    while True:
        pkt = reader.get_packet(timeout=0.1)
        if pkt:
            process(pkt)
    reader.stop()
"""

import json
import math
import queue
import random
import threading
import time

import serial
import serial.tools.list_ports


# ─────────────────────────────────────────────────────────────
#  Constants
# ─────────────────────────────────────────────────────────────
NUM_SENSORS   = 7
BAUD_RATE     = 115200   # Teensy USB Serial baud
QUEUE_MAXSIZE = 200      # Drop oldest if consumer is slow
SIM_HZ        = 50       # Simulated packet rate


# ─────────────────────────────────────────────────────────────
#  Port Auto-Detection
# ─────────────────────────────────────────────────────────────
TEENSY_VID = 0x16C0   # PJRC USB VID

def find_teensy_port():
    """Scan available serial ports and return the first Teensy port found."""
    for port in serial.tools.list_ports.comports():
        if port.vid == TEENSY_VID:
            return port.device
    # Fallback: look for common Teensy names
    for port in serial.tools.list_ports.comports():
        desc = (port.description or '').lower()
        if 'teensy' in desc or 'usb serial' in desc:
            return port.device
    return None


# ─────────────────────────────────────────────────────────────
#  Simulated IMU Data Generator
# ─────────────────────────────────────────────────────────────
class SimulatedIMU:
    """
    Generates plausible walking quaternions and accelerations
    for all 7 sensors at 50 Hz.

    The pelvis sways gently; hips/knees/ankles flex and extend
    with gait-realistic amplitudes and timing.
    """
    def __init__(self):
        self.t = 0.0          # simulated time (seconds)
        self.step_period = 1.0  # seconds per full gait cycle

    def _euler_to_quat(self, roll, pitch, yaw):
        """Convert Euler angles (radians) to quaternion [w, x, y, z]."""
        cr = math.cos(roll * 0.5);  sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5); sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5);   sy = math.sin(yaw * 0.5)
        return [
            cr*cp*cy + sr*sp*sy,
            sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy
        ]

    def _noise(self, scale=0.01):
        return (random.random() - 0.5) * 2 * scale

    def get_packet(self, timestamp_ms):
        """Return a parsed packet dict for the current simulation time."""
        t = self.t
        gp = 2 * math.pi / self.step_period  # gait phase angular freq
        ph = gp * t                            # current phase

        # Pelvis: subtle sway (frontal) and slight anterior tilt
        p_roll  = math.radians(3 * math.sin(ph)) + self._noise(0.005)
        p_pitch = math.radians(5) + self._noise(0.005)
        q0 = self._euler_to_quat(p_roll, p_pitch, 0)

        # Left thigh: hip flexion peaks at ~35° during swing
        lt_pitch = math.radians(35 * math.sin(ph + 0.3)) + self._noise(0.01)
        q1 = self._euler_to_quat(0, lt_pitch, 0)

        # Right thigh: opposite phase
        rt_pitch = math.radians(35 * math.sin(ph + math.pi + 0.3)) + self._noise(0.01)
        q2 = self._euler_to_quat(0, rt_pitch, 0)

        # Left calf: knee extends during stance, flexes ~65° during swing
        lc_pitch = math.radians(-65 * max(0, math.sin(ph + 0.8))) + self._noise(0.01)
        q3 = self._euler_to_quat(0, lt_pitch + lc_pitch, 0)

        # Right calf
        rc_pitch = math.radians(-65 * max(0, math.sin(ph + math.pi + 0.8))) + self._noise(0.01)
        q4 = self._euler_to_quat(0, rt_pitch + rc_pitch, 0)

        # Left foot: ankle dorsiflexes ~12° at heel contact
        lf_pitch = math.radians(12 * math.sin(ph + 1.2)) + self._noise(0.01)
        q5 = self._euler_to_quat(0, lt_pitch + lc_pitch + lf_pitch, 0)

        # Right foot
        rf_pitch = math.radians(12 * math.sin(ph + math.pi + 1.2)) + self._noise(0.01)
        q6 = self._euler_to_quat(0, rt_pitch + rc_pitch + rf_pitch, 0)

        quats = [q0, q1, q2, q3, q4, q5, q6]

        # ── Per-sensor accelerations and gyros ───────────────────
        # Base gait angular velocity (thigh/calf): ~100-150 deg/s peak
        base_gyro = math.degrees(gp) * 35 * math.cos(ph)   # ~220 deg/s peak

        sensors = []
        for i, q in enumerate(quats):
            accel_x = self._noise(0.5)
            accel_y = self._noise(0.5)
            accel_z = 9.81 + self._noise(0.3)

            gyro_x = self._noise(3)
            gyro_y = self._noise(3)
            gyro_z = self._noise(3)

            if i == 0:  # Pelvis — slow sway
                gyro_x = math.degrees(gp * 3 * math.cos(ph)) + self._noise(2)

            elif i in (1, 2):  # Thighs — moderate angular velocity
                sign = 1 if i == 1 else -1
                phase_off = 0 if i == 1 else math.pi
                gyro_x = math.degrees(gp * 35 * math.cos(ph + phase_off)) * sign + self._noise(5)

            elif i in (3, 4):  # Calves — slightly higher than thighs
                sign = 1 if i == 3 else -1
                phase_off = 0.8 if i == 3 else math.pi + 0.8
                gyro_x = math.degrees(gp * 45 * math.cos(ph + phase_off)) * sign + self._noise(5)

            elif i == 5:  # Left foot
                phase_l = ph % (2 * math.pi)
                # Heel contact: accel spike when foot hits ground (first half of phase)
                if phase_l < math.pi:
                    accel_z += 18 * max(0, math.sin(phase_l))
                # Toe-off: high angular velocity spike (foot rapidly rotates up) near end of stance
                gyro_x = math.degrees(gp * 50 * math.cos(ph + 1.2)) + self._noise(5)
                # Extra impulse spike at toe-off moment (~200 deg/s)
                toe_phase_l = (ph + 0.9) % (2 * math.pi)
                if math.pi * 0.7 < toe_phase_l < math.pi * 1.0:
                    gyro_x += 160 * math.sin((toe_phase_l - math.pi * 0.7) / (math.pi * 0.3) * math.pi)

            elif i == 6:  # Right foot
                phase_r = (ph + math.pi) % (2 * math.pi)
                # Heel contact
                if phase_r < math.pi:
                    accel_z += 18 * max(0, math.sin(phase_r))
                # Toe-off angular velocity
                gyro_x = math.degrees(gp * 50 * math.cos(ph + math.pi + 1.2)) + self._noise(5)
                toe_phase_r = (ph + math.pi + 0.9) % (2 * math.pi)
                if math.pi * 0.7 < toe_phase_r < math.pi * 1.0:
                    gyro_x += 160 * math.sin((toe_phase_r - math.pi * 0.7) / (math.pi * 0.3) * math.pi)

            sensors.append({
                'id': i,
                'q': q,
                'a': [accel_x, accel_y, accel_z],
                'g': [gyro_x, gyro_y, gyro_z]
            })

        self.t += 1.0 / SIM_HZ
        return {'t': timestamp_ms, 's': sensors}


# ─────────────────────────────────────────────────────────────
#  Serial Reader
# ─────────────────────────────────────────────────────────────
class SerialReader:
    """
    Reads JSON packets from Teensy USB Serial (or ESP32 WebSocket) and
    puts them on a thread-safe queue for the Flask app to consume.
    Supports simulated mode for hardware-free development.
    """

    def __init__(self, port='AUTO', baud=BAUD_RATE, simulated=False, ws_url=None):
        self.port      = port
        self.baud      = baud
        self.simulated = simulated
        self._ws_url   = ws_url      # e.g. 'ws://192.168.4.1:81' for ESP32 WiFi
        self._queue    = queue.Queue(maxsize=QUEUE_MAXSIZE)
        self._thread   = None
        self._running  = False
        self._ser      = None
        self._ws       = None        # Active websocket connection for send_command
        self._sim      = SimulatedIMU() if simulated else None
        self.connected = False
        self.error_msg = None

    # ── Public API ───────────────────────────────────────────

    def start(self):
        """Start the background reading thread."""
        self._running = True
        if self.simulated:
            target = self._sim_loop
        elif self._ws_url:
            target = self._ws_loop
        else:
            target = self._serial_loop
        self._thread = threading.Thread(target=target, daemon=True)
        self._thread.start()

    def stop(self):
        """Stop the background thread and close any open connection."""
        self._running = False
        if self._ser and self._ser.is_open:
            try:
                self._ser.close()
            except Exception:
                pass
        if self._ws:
            try:
                self._ws.close()
            except Exception:
                pass

    def get_packet(self, timeout=0.05):
        """Return next packet dict, or None if queue is empty."""
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def send_command(self, cmd: str):
        """Send a command character to the Teensy (e.g. 'c' for calibrate)."""
        if self.simulated:
            print(f"[SIM] Command: {cmd!r}")
            return
        if self._ws_url:
            if self._ws:
                try:
                    self._ws.send(cmd)
                except Exception as e:
                    print(f"[SerialReader] WebSocket send error: {e}")
            return
        if self._ser and self._ser.is_open:
            try:
                self._ser.write(cmd.encode())
            except serial.SerialException as e:
                print(f"[SerialReader] Write error: {e}")

    # ── Serial Loop ──────────────────────────────────────────

    def _serial_loop(self):
        """Continuously try to connect and read from Teensy serial port."""
        while self._running:
            # Auto-detect port
            port = self.port
            if port == 'AUTO':
                port = find_teensy_port()
                if not port:
                    print("[SerialReader] Teensy not found — retrying in 3s...")
                    self.connected = False
                    self.error_msg = "Teensy USB not detected"
                    time.sleep(3)
                    continue

            try:
                print(f"[SerialReader] Connecting to {port} @ {self.baud} baud...")
                self._ser = serial.Serial(port, self.baud, timeout=1.0)
                self.connected = True
                self.error_msg = None
                print(f"[SerialReader] Connected to {port}")
                self._read_loop()
            except serial.SerialException as e:
                self.connected = False
                self.error_msg = str(e)
                print(f"[SerialReader] Connection error: {e}")
                time.sleep(3)

    def _read_loop(self):
        """Inner loop: read lines, parse JSON, enqueue packets."""
        buf = ""
        brace_depth = 0
        in_packet = False

        while self._running and self._ser and self._ser.is_open:
            try:
                raw = self._ser.read(256)
                if not raw:
                    continue

                for byte in raw:
                    c = chr(byte)

                    if c == '{':
                        if not in_packet:
                            in_packet = True
                            brace_depth = 0
                            buf = ""
                        brace_depth += 1

                    if in_packet:
                        buf += c
                        if c == '}':
                            brace_depth -= 1
                            if brace_depth == 0:
                                in_packet = False
                                self._process_raw(buf)
                                buf = ""

                        # Safety: discard oversized garbage
                        if len(buf) > 2000:
                            print("[SerialReader] Oversized buffer — discarding")
                            buf = ""
                            in_packet = False
                            brace_depth = 0

            except serial.SerialException as e:
                print(f"[SerialReader] Read error: {e}")
                self.connected = False
                self._ser = None
                break
            except Exception as e:
                print(f"[SerialReader] Unexpected error: {e}")
                break

    def _process_raw(self, raw: str):
        """Parse a raw JSON string and enqueue it."""
        try:
            pkt = json.loads(raw)
            # Validate minimal structure
            if 't' not in pkt or 's' not in pkt:
                return
            if not isinstance(pkt['s'], list):
                return
            # Enqueue (drop oldest if full)
            if self._queue.full():
                try:
                    self._queue.get_nowait()
                except queue.Empty:
                    pass
            self._queue.put_nowait(pkt)
        except json.JSONDecodeError:
            # Malformed packet — silently skip
            pass

    # ── WebSocket Loop (ESP32 WiFi bridge) ───────────────────

    def _ws_loop(self):
        """Connect to the ESP32 WebSocket bridge and read JSON packets."""
        try:
            import websocket as _wslib
        except ImportError:
            self.error_msg = "websocket-client not installed — run: pip install websocket-client"
            print(f"[SerialReader] {self.error_msg}")
            return

        def on_open(ws):
            self._ws = ws
            self.connected = True
            self.error_msg = None
            print(f"[SerialReader] WebSocket connected: {self._ws_url}")

        def on_message(ws, message):
            # ESP32 may send event packets ({"evt":...}) — _process_raw drops them safely
            self._process_raw(message)

        def on_error(ws, error):
            self.connected = False
            self.error_msg = str(error)
            print(f"[SerialReader] WebSocket error: {error}")

        def on_close(ws, code, msg):
            self._ws = None
            self.connected = False
            print(f"[SerialReader] WebSocket closed (code={code})")

        while self._running:
            print(f"[SerialReader] Connecting to ESP32 at {self._ws_url} ...")
            try:
                ws = _wslib.WebSocketApp(
                    self._ws_url,
                    on_open=on_open,
                    on_message=on_message,
                    on_error=on_error,
                    on_close=on_close,
                )
                ws.run_forever(ping_interval=10, ping_timeout=5)
            except Exception as e:
                self.connected = False
                self.error_msg = str(e)
                print(f"[SerialReader] WebSocket exception: {e}")
            if self._running:
                print("[SerialReader] Reconnecting in 3s...")
                time.sleep(3)

    # ── Simulation Loop ──────────────────────────────────────

    def _sim_loop(self):
        """Generate fake sensor packets at SIM_HZ."""
        self.connected = True
        self.error_msg = None
        print("[SerialReader] Running in SIMULATED mode")
        interval = 1.0 / SIM_HZ
        while self._running:
            t_ms = int(time.time() * 1000)
            pkt = self._sim.get_packet(t_ms)
            if self._queue.full():
                try:
                    self._queue.get_nowait()
                except queue.Empty:
                    pass
            self._queue.put_nowait(pkt)
            time.sleep(interval)
