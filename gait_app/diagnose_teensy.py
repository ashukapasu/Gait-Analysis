"""
diagnose_teensy.py
──────────────────
Reads raw data from COM19 for 8 seconds and shows exactly what the Teensy
is sending. Run this WITH the Arduino IDE Serial Monitor CLOSED.

Usage:
    python diagnose_teensy.py
"""

import serial
import time
import json

PORT     = 'COM19'
BAUD     = 115200
DURATION = 8   # seconds to listen

print(f"Attempting to open {PORT} @ {BAUD} baud...")
print(">>> Make sure Arduino IDE Serial Monitor is CLOSED first! <<<\n")

try:
    ser = serial.Serial(PORT, BAUD, timeout=1.0)
    print(f"✓ Opened {PORT} successfully\n")
except Exception as e:
    print(f"✗ FAILED to open {PORT}: {e}")
    print("\nFix: Close Arduino IDE Serial Monitor, then re-run this script.")
    exit(1)

print(f"Listening for {DURATION} seconds... (Ctrl+C to stop early)\n")

raw_chars = []
t_start   = time.time()
line_count = 0
json_count = 0
bad_count  = 0

buf = ""
brace_depth = 0
in_packet   = False

try:
    while time.time() - t_start < DURATION:
        chunk = ser.read(256)
        if not chunk:
            continue

        for byte in chunk:
            c = chr(byte)
            raw_chars.append(c)

            if c == '{':
                if not in_packet:
                    in_packet   = True
                    brace_depth = 0
                    buf         = ""
                brace_depth += 1

            if in_packet:
                buf += c
                if c == '}':
                    brace_depth -= 1
                    if brace_depth == 0:
                        in_packet = False
                        json_count += 1
                        # Try parsing
                        try:
                            pkt = json.loads(buf)
                            if json_count <= 3:  # Print first 3 packets in full
                                print(f"--- Packet #{json_count} ---")
                                print(json.dumps(pkt, indent=2)[:1200])
                                print()
                            elif json_count == 4:
                                print("(further packets suppressed — still counting...)\n")

                            # Check expected structure
                            has_t = 't' in pkt
                            has_s = 's' in pkt and isinstance(pkt['s'], list)
                            num_sensors = len(pkt.get('s', []))

                            if json_count == 1:
                                print(f"Structure check:")
                                print(f"  has 't' key   : {has_t}")
                                print(f"  has 's' key   : {has_s}")
                                print(f"  sensor count  : {num_sensors}  (app needs 7)")
                                if num_sensors > 0:
                                    s0 = pkt['s'][0]
                                    print(f"  sensor[0] keys: {list(s0.keys())}")
                                    print(f"  has 'q' field : {'q' in s0}")
                                    print(f"  has 'a' field : {'a' in s0}")
                                    print(f"  has 'g' field : {'g' in s0}")
                                    print(f"  has 'id' field: {'id' in s0}")
                                print()

                        except json.JSONDecodeError as e:
                            bad_count += 1
                            if bad_count <= 3:
                                print(f"✗ Bad JSON #{bad_count}: {buf[:80]}... ({e})\n")
                        buf = ""

                if len(buf) > 4000:
                    print("WARNING: oversized buffer — discarding")
                    buf = ""
                    in_packet = False
                    brace_depth = 0

except KeyboardInterrupt:
    print("\n(Stopped by user)")
finally:
    ser.close()

elapsed = time.time() - t_start
raw_sample = ''.join(raw_chars[:200]).replace('\r', '\\r').replace('\n', '\\n')

print("=" * 60)
print(f"SUMMARY ({elapsed:.1f}s):")
print(f"  Raw bytes received  : {len(raw_chars)}")
print(f"  Valid JSON packets  : {json_count}")
print(f"  Malformed packets   : {bad_count}")
print(f"  Effective rate      : {json_count/elapsed:.1f} packets/sec")
print()
if len(raw_chars) == 0:
    print("✗ NO DATA received — port opened but Teensy sent nothing.")
    print("  Possible causes:")
    print("  1. Teensy firmware not running / not outputting serial")
    print("  2. Wrong baud rate (try 9600 or 500000)")
    print("  3. Wrong port")
elif json_count == 0:
    print("✗ Data received but NO valid JSON packets found.")
    print(f"  First 200 chars: {raw_sample}")
    print("  The Teensy output format likely doesn't match the expected JSON schema.")
else:
    print(f"✓ Receiving {json_count/elapsed:.0f} packets/sec — data is flowing!")
    if json_count > 0:
        print("  Check the packet structure above to verify all fields are present.")
