"""
app.py
──────
Main Flask + SocketIO server for the Gait Analysis System.

Run:
    python app.py --sim        # Simulated mode (no hardware needed)
    python app.py              # Real hardware (auto-detect Teensy USB)
    python app.py --port COM5  # Specify serial port manually

WebSocket events (server → client):
    'sensor_data'    raw calibrated sensor + angle data at 50 Hz
    'params_update'  gait parameter update at ~5 Hz
    'calib_status'   calibration state changes
    'session_event'  session start/stop/save

WebSocket events (client → server):
    'calibrate'      start N-Pose calibration
    'start_session'  begin recording a session
    'stop_session'   stop recording, save CSV
    'generate_report' generate PDF report
    'set_patient'    set patient info
"""

import argparse
import csv
import json
import os
import sys
import threading
import time
from datetime import datetime

from flask import Flask, render_template, jsonify, send_from_directory
from flask_socketio import SocketIO, emit

from serial_reader import SerialReader
from gait_processor import GaitProcessor
from report_generator import generate_report

# ─────────────────────────────────────────────────────────────
#  App Setup
# ─────────────────────────────────────────────────────────────
BASE_DIR     = os.path.dirname(os.path.abspath(__file__))
PATIENTS_DIR = os.path.join(BASE_DIR, 'patients')
REPORTS_DIR  = os.path.join(BASE_DIR, 'reports')
os.makedirs(PATIENTS_DIR, exist_ok=True)
os.makedirs(REPORTS_DIR,  exist_ok=True)

app    = Flask(__name__)
app.config['SECRET_KEY'] = 'gait_analysis_secret_2026'
sio    = SocketIO(app, cors_allowed_origins='*', async_mode='threading')


# ─────────────────────────────────────────────────────────────
#  Global State
# ─────────────────────────────────────────────────────────────
reader     = None     # SerialReader instance
processor  = GaitProcessor()

session_active  = False
session_data    = []      # List of processed result dicts for CSV export
session_start_t = None

patient_info = {
    'name':      'Anonymous',
    'id':        'P001',
    'age':       '—',
    'clinician': '—',
    'notes':     '',
}

_last_param_emit = 0.0   # Throttle params_update to ~5 Hz

# Lock for session_data (background thread + SocketIO handlers)
_session_lock = threading.Lock()


# ─────────────────────────────────────────────────────────────
#  Background Thread: Process sensor packets
# ─────────────────────────────────────────────────────────────

def sensor_loop():
    """
    Continuously reads packets from the SerialReader queue,
    processes them, and emits results over SocketIO.
    Runs in a daemon thread.
    """
    global _last_param_emit
    _prev_calibrated = False

    print("[app] Sensor loop started")
    while True:
        if reader is None:
            time.sleep(0.1)
            continue

        pkt = reader.get_packet(timeout=0.05)
        if pkt is None:
            continue

        result = processor.process(pkt)
        if result is None:
            continue

        # Build per-sensor status + raw values for the UI status panel
        raw_by_id = {str(s['id']): s for s in pkt.get('s', [])}
        sensors_info = {}
        for i in range(7):
            sid = str(i)
            raw = raw_by_id.get(sid, {})
            cal_q = result['quats'].get(sid, [1.0, 0.0, 0.0, 0.0])
            sensors_info[sid] = {
                'ok': sid in raw_by_id,
                'q':  [round(v, 4) for v in cal_q],
                'a':  [round(v, 3) for v in raw.get('a', [0.0, 0.0, 0.0])],
                'g':  [round(v, 2) for v in raw.get('g', [0.0, 0.0, 0.0])],
            }

        # Emit raw sensor + angle data at full 50 Hz
        sio.emit('sensor_data', {
            'angles':  result['angles'],
            'quats':   result['quats'],
            'sensors': sensors_info,
            'calibrated':  result['calibrated'],
            'calibrating': result['calibrating'],
            't': result['t'],
        })

        # Broadcast calib_status when calibration just completes
        if result['calibrated'] and not _prev_calibrated:
            sio.emit('calib_status', {'calibrated': True, 'calibrating': False})
            print("[app] Calibration complete — broadcasting calib_status")
        _prev_calibrated = result['calibrated']

        # Record to session buffer
        if session_active:
            with _session_lock:
                session_data.append(result)

        # Emit gait params at ~5 Hz to avoid overwhelming the UI
        now = time.time()
        if now - _last_param_emit >= 0.2:
            _last_param_emit = now
            sio.emit('params_update', result['params'])


# ─────────────────────────────────────────────────────────────
#  SocketIO Event Handlers
# ─────────────────────────────────────────────────────────────

@sio.on('connect')
def on_connect():
    print(f"[app] Browser client connected: {request_sid()}")
    emit('calib_status', {
        'calibrated':  processor.calibrated,
        'calibrating': processor.calibrating,
    })
    emit('session_event', {
        'active': session_active,
        'patient': patient_info,
    })


@sio.on('disconnect')
def on_disconnect():
    print(f"[app] Browser client disconnected")


@sio.on('calibrate')
def on_calibrate():
    """Start N-Pose calibration."""
    print("[app] Calibration requested")
    processor.start_calibration()
    if reader:
        reader.send_command('c')  # Also trigger LED/buzzer on Teensy
    sio.emit('calib_status', {'calibrated': False, 'calibrating': True})


@sio.on('start_session')
def on_start_session(data=None):
    global session_active, session_data, session_start_t
    session_active  = True
    session_start_t = datetime.now()
    with _session_lock:
        session_data = []
    print(f"[app] Session started for patient: {patient_info['name']}")
    sio.emit('session_event', {'active': True, 'patient': patient_info,
                                'start_time': session_start_t.isoformat()})


@sio.on('stop_session')
def on_stop_session():
    global session_active
    session_active = False
    duration = None
    if session_start_t:
        dur = (datetime.now() - session_start_t).total_seconds()
        duration = f"{int(dur//60)}m {int(dur%60)}s"
        patient_info['duration'] = duration
    print(f"[app] Session stopped. Duration: {duration}")
    sio.emit('session_event', {'active': False, 'duration': duration})


@sio.on('save_csv')
def on_save_csv():
    """Export session angle data to CSV."""
    with _session_lock:
        data_snap = list(session_data)
    if not data_snap:
        emit('error', {'msg': 'No session data to export'})
        return

    ts_str   = datetime.now().strftime('%Y%m%d_%H%M%S')
    name_slug = patient_info.get('name', 'Unknown').replace(' ', '_')
    filename  = f"{name_slug}_{ts_str}.csv"
    filepath  = os.path.join(PATIENTS_DIR, filename)

    fieldnames = ['t', 'L_Hip', 'R_Hip', 'L_Knee', 'R_Knee',
                  'L_Ankle', 'R_Ankle', 'Pelvic',
                  'cadence', 'step_time', 'stance_pct_l', 'stance_pct_r',
                  'symmetry_idx', 'step_count']

    with open(filepath, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
        writer.writeheader()
        for row in data_snap:
            flat = {'t': row['t']}
            flat.update(row.get('angles', {}))
            flat.update(row.get('params', {}))
            writer.writerow(flat)

    print(f"[app] CSV saved: {filepath}")
    emit('session_event', {'csv_saved': filename})


@sio.on('generate_report')
def on_generate_report():
    """Generate PDF clinical report from current session data."""
    with _session_lock:
        data_snap = list(session_data)

    params_snap = dict(processor.params)
    history     = processor.get_angle_history()

    def _gen():
        try:
            path = generate_report(
                patient_info=patient_info,
                params=params_snap,
                angle_history=history,
                output_dir=REPORTS_DIR,
            )
            filename = os.path.basename(path)
            sio.emit('session_event', {'report_ready': filename})
            print(f"[app] Report generated: {filename}")
        except Exception as e:
            sio.emit('error', {'msg': f'Report error: {e}'})
            print(f"[app] Report error: {e}")

    threading.Thread(target=_gen, daemon=True).start()
    emit('session_event', {'report_generating': True})


@sio.on('set_patient')
def on_set_patient(data):
    global patient_info
    if isinstance(data, dict):
        patient_info.update({k: data.get(k, patient_info[k]) for k in patient_info})
        print(f"[app] Patient set: {patient_info['name']}")
        sio.emit('session_event', {'patient': patient_info})


# ─────────────────────────────────────────────────────────────
#  HTTP Routes
# ─────────────────────────────────────────────────────────────

@app.route('/')
def index():
    return render_template('index.html')


@app.route('/status')
def status():
    return jsonify({
        'connected':   reader.connected if reader else False,
        'simulated':   reader.simulated if reader else False,
        'calibrated':  processor.calibrated,
        'session':     session_active,
        'patient':     patient_info,
        'error':       reader.error_msg if reader else None,
    })


@app.route('/reports/<filename>')
def serve_report(filename):
    return send_from_directory(REPORTS_DIR, filename)


@app.route('/patients/<filename>')
def serve_csv(filename):
    return send_from_directory(PATIENTS_DIR, filename,
                               mimetype='text/csv',
                               as_attachment=True)


# ─────────────────────────────────────────────────────────────
#  Helper
# ─────────────────────────────────────────────────────────────

def request_sid():
    """Safely get current request SID (may not exist in all contexts)."""
    try:
        from flask import request
        return request.sid
    except Exception:
        return 'unknown'


# ─────────────────────────────────────────────────────────────
#  Entry Point
# ─────────────────────────────────────────────────────────────

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Gait Analysis Web Server')
    parser.add_argument('--sim',    action='store_true', help='Run in simulated mode (no hardware)')
    parser.add_argument('--wifi',   action='store_true', help='Connect via ESP32 WebSocket bridge')
    parser.add_argument('--ws-url', type=str, default='ws://192.168.4.1:81',
                        help='ESP32 WebSocket URL (default: ws://192.168.4.1:81)')
    parser.add_argument('--port',   type=str, default='AUTO', help='USB serial port (default: AUTO)')
    parser.add_argument('--host',   type=str, default='0.0.0.0', help='Web host (default: 0.0.0.0)')
    parser.add_argument('--wport',  type=int, default=8800, help='Web port (default: 8800)')
    args = parser.parse_args()

    # Create and start serial reader
    ws_url = args.ws_url if args.wifi else None
    reader = SerialReader(port=args.port, simulated=args.sim, ws_url=ws_url)
    reader.start()

    # Start background processing thread
    t = threading.Thread(target=sensor_loop, daemon=True)
    t.start()

    if args.sim:
        mode = "SIMULATED"
    elif args.wifi:
        mode = f"WiFi via ESP32 ({args.ws_url})"
    else:
        mode = f"USB Serial (port={args.port})"

    print(f"\n{'='*54}")
    print(f"  Gait Analysis System")
    print(f"  Mode   : {mode}")
    print(f"  URL    : http://localhost:{args.wport}  (open in browser)")
    print(f"{'='*54}\n")

    if args.wifi:
        print(f"  Make sure this machine is connected to WiFi:")
        print(f"    SSID     : GaitAnalysis")
        print(f"    Password : gait1234")
        print(f"  Then the ESP32 will relay Teensy data to the app.\n")

    sio.run(app, host=args.host, port=args.wport, debug=False, allow_unsafe_werkzeug=True)
