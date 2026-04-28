import serial.tools.list_ports

TEENSY_VID = 0x16C0

ports = list(serial.tools.list_ports.comports())

if not ports:
    print("No serial ports found on this machine.")
else:
    print(f"Found {len(ports)} serial port(s):\n")
    teensy_found = False
    for p in ports:
        vid_str = hex(p.vid) if p.vid else "N/A"
        pid_str = hex(p.pid) if p.pid else "N/A"
        tag = " <<< TEENSY DETECTED" if p.vid == TEENSY_VID else ""
        if p.vid == TEENSY_VID:
            teensy_found = True
        print(f"  {p.device:10s}  VID:{vid_str}  PID:{pid_str}  {p.description}  [{p.manufacturer}]{tag}")

    print()
    if teensy_found:
        print("RESULT: Teensy IS connected. You can run: python app.py")
    else:
        print("RESULT: No Teensy found. Run in simulation mode: python app.py --sim")
