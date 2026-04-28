"""
test_serial.py
──────────────
Standalone diagnostic script — run this BEFORE launching app.py
to confirm the Teensy is connected and sending valid data.

Usage:
    python test_serial.py           # Auto-detect Teensy port
    python test_serial.py COM5      # Windows — specify port
    python test_serial.py /dev/ttyACM0  # Linux
    python test_serial.py --sim     # Test without hardware (simulated)

What it checks:
    [1] Lists all available serial ports
    [2] Identifies which one is the Teensy
    [3] Opens the port and reads raw bytes
    [4] Parses JSON packets and prints them
    [5] Measures packet rate (should be ~50 Hz)
    [6] Validates quaternion data (magnitude must be ~1.0)
    [7] Reports any sensors returning zeros or bad data

Note on firmware output format (v1.1+):
    The Teensy USB port now sends BOTH full JSON packets AND human-readable
    [TEENSY] debug lines on the same stream.  Example:

        {"t":1234,"s":[{"id":0,"q":[0.99,0.01,0.01,0.01],...}, ...]}
        [TEENSY] t=1234 S0:[w=0.990 x=0.010 y=0.010 z=0.010] ...

    The JSON parser below ignores [TEENSY] lines (no braces → no match).
    If you upgraded the firmware but the Teensy was NOT reflashed yet, you
    will see ONLY [TEENSY] lines and no JSON.  Fix: re-upload the firmware.
"""

import json
import sys
import time
import statistics

import serial
import serial.tools.list_ports

# ─────────────────────────────────────────────────────────────
BAUD      = 115200
TEST_SECS = 5       # How long to collect packets for rate measurement
TEENSY_VID = 0x16C0

# ─────────────────────────────────────────────────────────────
SEP  = '─' * 58
BOLD = '\033[1m'
GRN  = '\033[92m'
YLW  = '\033[93m'
RED  = '\033[91m'
RST  = '\033[0m'

def ok(msg):   print(f"  {GRN}✓{RST}  {msg}")
def warn(msg): print(f"  {YLW}⚠{RST}  {msg}")
def err(msg):  print(f"  {RED}✗{RST}  {msg}")
def info(msg): print(f"     {msg}")


# ─────────────────────────────────────────────────────────────
#  Step 1 — List all ports
# ─────────────────────────────────────────────────────────────
def list_all_ports():
    print(f"\n{BOLD}[1] Available Serial Ports{RST}")
    print(SEP)
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        err("No serial ports found. Is anything plugged in?")
        return []
    for p in ports:
        vid = f"VID:0x{p.vid:04X}" if p.vid else "no VID"
        pid = f"PID:0x{p.pid:04X}" if p.pid else ""
        print(f"  {p.device:<20} {p.description:<35} {vid} {pid}")
    return ports


# ─────────────────────────────────────────────────────────────
#  Step 2 — Find Teensy
# ─────────────────────────────────────────────────────────────
def find_teensy(ports):
    print(f"\n{BOLD}[2] Identifying Teensy{RST}")
    print(SEP)

    # Match by VID
    for p in ports:
        if p.vid == TEENSY_VID:
            ok(f"Teensy found by VID: {p.device}  ({p.description})")
            return p.device

    # Fallback: match by name
    for p in ports:
        desc = (p.description or '').lower()
        if 'teensy' in desc or 'usb serial' in desc:
            ok(f"Teensy found by name: {p.device}  ({p.description})")
            return p.device

    err("Teensy not auto-detected.")
    warn("Possible fixes:")
    info("  • Plug in the Teensy USB cable")
    info("  • Install Teensyduino drivers (Windows)")
    info("  • On Linux: sudo usermod -aG dialout $USER  (then re-login)")
    info("  • On Mac: check /dev/cu.usbmodem*")
    info("  • Specify port manually: python test_serial.py /dev/cu.usbmodemXXXX")
    return None


# ─────────────────────────────────────────────────────────────
#  Step 3 — Open Port
# ─────────────────────────────────────────────────────────────
def open_port(port, baud):
    print(f"\n{BOLD}[3] Opening Port{RST}")
    print(SEP)
    try:
        ser = serial.Serial(port, baud, timeout=2.0)
        ok(f"Opened {port} @ {baud} baud")
        return ser
    except serial.SerialException as e:
        err(f"Failed to open {port}: {e}")
        warn("Possible fixes:")
        info("  • Close Arduino IDE Serial Monitor (it blocks the port)")
        info("  • Close any other program using this port")
        info("  • On Linux: sudo chmod 666 " + port)
        return None


# ─────────────────────────────────────────────────────────────
#  Step 4 — Read Raw Bytes
# ─────────────────────────────────────────────────────────────
def check_raw_bytes(ser):
    print(f"\n{BOLD}[4] Raw Byte Check (2 seconds){RST}")
    print(SEP)
    ser.reset_input_buffer()
    deadline = time.time() + 2.0
    total = 0
    while time.time() < deadline:
        n = ser.in_waiting
        if n > 0:
            ser.read(n)
            total += n

    if total == 0:
        err("No bytes received in 2 seconds!")
        warn("Possible fixes:")
        info("  • Make sure the Teensy firmware is uploaded and running")
        info("  • Check the Serial Monitor in Arduino IDE — do you see [TEENSY] lines?")
        info("  • Press the reset button on the Teensy")
        return False
    else:
        ok(f"Received {total} bytes in 2 seconds  (~{total//2} bytes/sec)")
        ser.reset_input_buffer()
        return True


# ─────────────────────────────────────────────────────────────
#  Step 5 — Parse JSON Packets
# ─────────────────────────────────────────────────────────────
def read_packets(ser, duration=TEST_SECS):
    print(f"\n{BOLD}[5] Packet Parse Test ({duration} seconds){RST}")
    print(SEP)

    packets  = []
    errors   = 0
    buf      = ""
    depth    = 0
    in_pkt   = False
    deadline = time.time() + duration
    t_start  = time.time()

    ser.reset_input_buffer()

    while time.time() < deadline:
        raw = ser.read(256)
        if not raw:
            continue
        for byte in raw:
            c = chr(byte)
            if c == '{':
                if not in_pkt:
                    in_pkt = True
                    depth  = 0
                    buf    = ""
                depth += 1
            if in_pkt:
                buf += c
                if c == '}':
                    depth -= 1
                    if depth == 0:
                        in_pkt = False
                        try:
                            pkt = json.loads(buf)
                            if 't' in pkt and 's' in pkt:
                                packets.append(pkt)
                        except json.JSONDecodeError:
                            errors += 1
                        buf = ""
                if len(buf) > 2000:
                    buf    = ""
                    in_pkt = False
                    depth  = 0
                    errors += 1

    elapsed = time.time() - t_start

    if len(packets) == 0:
        err("No valid JSON packets received!")
        warn("Raw bytes are arriving but packets are malformed.")
        info("  • Open Arduino Serial Monitor and check [TEENSY] output")
        info("  • Make sure Teensy is printing JSON (not debug text only)")
        return packets

    rate = len(packets) / elapsed
    ok(f"Received {len(packets)} packets in {elapsed:.1f}s  →  {rate:.1f} Hz")

    if errors > 0:
        warn(f"{errors} malformed packets (partial reads — normal at start)")

    if rate < 40:
        warn(f"Rate is low ({rate:.1f} Hz, expected ~50 Hz)")
        info("  • Check SAMPLE_HZ in firmware (should be 50)")
        info("  • Check for blocking code in the Teensy loop()")
    else:
        ok(f"Packet rate OK ({rate:.1f} Hz)")

    return packets


# ─────────────────────────────────────────────────────────────
#  Step 6 — Validate Sensor Data
# ─────────────────────────────────────────────────────────────
def validate_sensors(packets):
    print(f"\n{BOLD}[6] Sensor Data Validation{RST}")
    print(SEP)

    if not packets:
        err("No packets to validate")
        return

    SENSOR_NAMES = [
        'S0 Pelvis',    'S1 L Thigh', 'S2 R Thigh',
        'S3 L Calf',    'S4 R Calf',
        'S5 L Foot',    'S6 R Foot',
    ]

    # Collect per-sensor stats
    qmags   = {i: [] for i in range(7)}
    amags   = {i: [] for i in range(7)}
    missing = {i: 0  for i in range(7)}

    for pkt in packets:
        present = {s['id'] for s in pkt['s']}
        for i in range(7):
            if i not in present:
                missing[i] += 1
                continue
            s = next(x for x in pkt['s'] if x['id'] == i)
            q = s['q']
            a = s['a']
            qmag = q[0]**2 + q[1]**2 + q[2]**2 + q[3]**2
            amag = (a[0]**2 + a[1]**2 + a[2]**2) ** 0.5
            qmags[i].append(qmag)
            amags[i].append(amag)

    all_ok = True
    for i in range(7):
        name = SENSOR_NAMES[i]

        if missing[i] == len(packets):
            err(f"{name}: MISSING in all packets — sensor not responding")
            all_ok = False
            continue

        if missing[i] > 0:
            warn(f"{name}: Missing in {missing[i]}/{len(packets)} packets")
            all_ok = False

        if not qmags[i]:
            continue

        avg_qmag = statistics.mean(qmags[i])
        avg_amag = statistics.mean(amags[i])

        # Quaternion magnitude should be ~1.0
        if abs(avg_qmag - 1.0) > 0.15:
            err(f"{name}: Bad quaternion magnitude {avg_qmag:.3f} (expected ~1.0)")
            info(f"       Sensor may not be calibrating or in wrong mode")
            all_ok = False
        # Accelerometer magnitude should be ~9.81 m/s² (gravity) when still
        elif abs(avg_amag - 9.81) > 4.0:
            warn(f"{name}: |accel|={avg_amag:.2f} m/s²  (expected ~9.81 at rest)")
            ok(f"       q_mag={avg_qmag:.4f}  — quaternion OK")
        else:
            ok(f"{name}: q_mag={avg_qmag:.4f}  |a|={avg_amag:.2f} m/s²  ✓")

    if all_ok:
        print()
        ok("All 7 sensors are sending valid data!")


# ─────────────────────────────────────────────────────────────
#  Step 7 — Show a live sample
# ─────────────────────────────────────────────────────────────
def print_sample(packets):
    print(f"\n{BOLD}[7] Sample Packet (last received){RST}")
    print(SEP)
    if not packets:
        err("No packets available")
        return
    pkt = packets[-1]
    print(f"  Timestamp: {pkt['t']} ms")
    for s in pkt['s']:
        i   = s['id']
        q   = s['q']
        a   = s['a']
        names = ['Pelvis','L Thigh','R Thigh','L Calf','R Calf','L Foot','R Foot']
        print(f"  S{i} {names[i]:<10}  "
              f"q=[{q[0]:+.3f}, {q[1]:+.3f}, {q[2]:+.3f}, {q[3]:+.3f}]  "
              f"a=[{a[0]:+5.2f}, {a[1]:+5.2f}, {a[2]:+5.2f}]")


# ─────────────────────────────────────────────────────────────
#  Simulated Mode
# ─────────────────────────────────────────────────────────────
def run_simulated():
    print(f"\n{BOLD}Running in SIMULATED mode{RST}")
    print(SEP)
    # Import the sim from serial_reader
    try:
        from serial_reader import SimulatedIMU
        sim = SimulatedIMU()
        packets = [sim.get_packet(i * 20) for i in range(250)]
        ok("SimulatedIMU generated 250 packets successfully")
        validate_sensors(packets)
        print_sample(packets)

        print(f"\n{BOLD}[8] Flask App Integration{RST}")
        print(SEP)
        ok("Run:  python app.py --sim")
        ok("Then: open http://localhost:5000 in your browser")
        ok("You should see the skeleton moving and charts updating")
    except ImportError as e:
        err(f"Could not import serial_reader: {e}")


# ─────────────────────────────────────────────────────────────
#  Flask Readiness Check
# ─────────────────────────────────────────────────────────────
def flask_readiness_hint(port):
    print(f"\n{BOLD}[8] Flask App — Next Steps{RST}")
    print(SEP)
    ok("Teensy is sending valid data — ready to run the Flask app")
    print()
    if port:
        info(f"  python app.py --port {port}")
    else:
        info(f"  python app.py              # (auto-detect Teensy)")
    info(f"  python app.py --sim        # (simulated, no hardware)")
    print()
    info("  Then open http://localhost:5000 in your browser")
    print()
    info("  Checklist after the app starts:")
    info("  □ Status dot top-left turns green (Connected)")
    info("  □ 3D skeleton appears and holds a pose")
    info("  □ Joint angle charts show live lines")
    info("  □ Click '⊕ Calibrate', stand in N-Pose for 3 sec")
    info("  □ Parameter cards update (Cadence, Step Time, etc.)")


# ─────────────────────────────────────────────────────────────
#  Main
# ─────────────────────────────────────────────────────────────
def main():
    print(f"\n{BOLD}{'═'*58}")
    print(f"  Gait Analysis — Serial Diagnostic Tool")
    print(f"{'═'*58}{RST}")

    # Simulated mode
    if '--sim' in sys.argv:
        run_simulated()
        return

    # Determine port
    user_port = None
    for arg in sys.argv[1:]:
        if not arg.startswith('-'):
            user_port = arg

    ports = list_all_ports()

    if user_port:
        port = user_port
        print(f"\n{BOLD}[2] Using specified port: {port}{RST}")
        print(SEP)
        ok(f"Port: {port}")
    else:
        port = find_teensy(ports)

    if not port:
        print(f"\n{RED}Cannot continue — no port available.{RST}")
        print("Run with --sim to test without hardware.\n")
        sys.exit(1)

    ser = open_port(port, BAUD)
    if not ser:
        sys.exit(1)

    try:
        has_bytes = check_raw_bytes(ser)
        if not has_bytes:
            sys.exit(1)

        packets = read_packets(ser, duration=TEST_SECS)
        validate_sensors(packets)

        if packets:
            print_sample(packets)
            flask_readiness_hint(port)
        else:
            print(f"\n{RED}No valid packets — fix firmware issues before running app.py{RST}\n")
            sys.exit(1)

    finally:
        ser.close()

    print(f"\n{'═'*58}\n")


if __name__ == '__main__':
    main()
