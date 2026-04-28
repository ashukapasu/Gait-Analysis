"""
gait_processor.py
─────────────────
Computes all gait parameters from raw BNO055 sensor packets.

Sensor layout:
    S0  Pelvis        S1  Left Thigh    S2  Right Thigh
    S3  Left Calf     S4  Right Calf
    S5  Left Foot     S6  Right Foot

Joint angles computed (sagittal plane, degrees):
    Left Hip    S0 + S1      Right Hip    S0 + S2
    Left Knee   S1 + S3      Right Knee   S2 + S4
    Left Ankle  S3 + S5      Right Ankle  S4 + S6
    Pelvic Tilt S0 (frontal)

Temporal / spatial gait parameters:
    Cadence, Step Time, Stride Time, Stance %, Swing %,
    Symmetry Index, Step Count, Postural Sway
"""

import math
import time
from collections import deque

import numpy as np

try:
    from pyquaternion import Quaternion
    HAS_PYQUAT = True
except ImportError:
    HAS_PYQUAT = False
    print("[GaitProcessor] pyquaternion not found — using built-in quaternion math")


# ─────────────────────────────────────────────────────────────
#  Constants
# ─────────────────────────────────────────────────────────────
NUM_SENSORS      = 7
HISTORY_LEN      = 500          # Samples kept in rolling buffers (~10 sec @ 50 Hz)
CALIB_SAMPLES    = 150          # 3 seconds @ 50 Hz for N-Pose

HEEL_ACCEL_THRESH = 14.0        # m/s² — foot acceleration spike for heel contact
TOE_GYRO_THRESH   = 120.0       # deg/s — foot angular velocity for toe-off
EVENT_COOLDOWN    = 0.25        # seconds between same-foot events

# Normal clinical ranges for flagging
NORMAL_RANGES = {
    'cadence':          (100, 120),   # steps/min
    'step_time':        (0.4, 0.7),   # seconds
    'stride_time':      (0.8, 1.4),   # seconds
    'stance_pct':       (55, 65),     # % of gait cycle
    'swing_pct':        (35, 45),     # %
    'hip_flex_peak':    (25, 45),     # degrees
    'knee_flex_peak':   (55, 75),     # degrees
    'ankle_dorsi_peak': (8, 18),      # degrees
    'symmetry_idx':     (0, 10),      # %
}


# ─────────────────────────────────────────────────────────────
#  Quaternion Utilities
# ─────────────────────────────────────────────────────────────

def quat_conjugate(q):
    """Return conjugate of quaternion [w, x, y, z]."""
    return [q[0], -q[1], -q[2], -q[3]]

def quat_multiply(q1, q2):
    """Hamilton product of two quaternions [w, x, y, z]."""
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return [
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ]

def quat_normalize(q):
    """Normalize a quaternion."""
    mag = math.sqrt(sum(x*x for x in q))
    if mag < 1e-6:
        return [1, 0, 0, 0]
    return [x / mag for x in q]

def compute_relative_quat(q_prox, q_dist):
    """
    Compute the rotation of q_dist relative to q_prox.
    q_rel = q_prox.conjugate * q_dist
    """
    return quat_multiply(quat_conjugate(q_prox), q_dist)

def extract_sagittal_angle(q_rel):
    """
    Extract the sagittal plane (flexion/extension) angle from a
    relative quaternion. Returns degrees.
    Sagittal = rotation around the Y axis (pitch).
    """
    w, x, y, z = q_rel
    angle_rad = 2.0 * math.atan2(y, w)
    return math.degrees(angle_rad)

def extract_frontal_angle(q_rel):
    """
    Extract the frontal plane (abduction/adduction) angle.
    Frontal = rotation around the X axis (roll).
    """
    w, x, y, z = q_rel
    angle_rad = 2.0 * math.atan2(x, w)
    return math.degrees(angle_rad)


# ─────────────────────────────────────────────────────────────
#  Gait Processor
# ─────────────────────────────────────────────────────────────

class GaitProcessor:
    def __init__(self):
        # Calibration (N-Pose reference quaternions)
        self.calibrated    = False
        self.calibrating   = False
        self._calib_count  = 0
        self._calib_sum    = [[0.0]*4 for _ in range(NUM_SENSORS)]
        self.ref_quat      = [[1.0, 0.0, 0.0, 0.0]] * NUM_SENSORS

        # Rolling buffers for joint angles (for Plotly charts)
        self.angle_history = {
            'L_Hip':    deque(maxlen=HISTORY_LEN),
            'R_Hip':    deque(maxlen=HISTORY_LEN),
            'L_Knee':   deque(maxlen=HISTORY_LEN),
            'R_Knee':   deque(maxlen=HISTORY_LEN),
            'L_Ankle':  deque(maxlen=HISTORY_LEN),
            'R_Ankle':  deque(maxlen=HISTORY_LEN),
            'Pelvic':   deque(maxlen=HISTORY_LEN),
        }
        self.time_history = deque(maxlen=HISTORY_LEN)

        # Gait event timestamps
        self._last_heel_l  = 0.0
        self._last_heel_r  = 0.0
        self._last_toe_l   = 0.0
        self._last_toe_r   = 0.0

        # Gait event records for temporal analysis
        self._heel_times_l = deque(maxlen=20)
        self._heel_times_r = deque(maxlen=20)
        self._toe_times_l  = deque(maxlen=20)
        self._toe_times_r  = deque(maxlen=20)

        # Current computed parameters
        self.params = self._default_params()

        # Sway buffer for pelvis during standing
        self._sway_buf = deque(maxlen=100)

    def _default_params(self):
        return {
            'cadence':          0.0,
            'step_time':        0.0,
            'stride_time_l':    0.0,
            'stride_time_r':    0.0,
            'stance_pct_l':     0.0,
            'stance_pct_r':     0.0,
            'swing_pct_l':      0.0,
            'swing_pct_r':      0.0,
            'symmetry_idx':     0.0,
            'step_count':       0,
            'postural_sway':    0.0,
            # Peak angles (updated per stride)
            'peak_hip_flex_l':  0.0,
            'peak_hip_flex_r':  0.0,
            'peak_knee_flex_l': 0.0,
            'peak_knee_flex_r': 0.0,
            'peak_ankle_l':     0.0,
            'peak_ankle_r':     0.0,
            # Current instantaneous angles
            'angle_l_hip':      0.0,
            'angle_r_hip':      0.0,
            'angle_l_knee':     0.0,
            'angle_r_knee':     0.0,
            'angle_l_ankle':    0.0,
            'angle_r_ankle':    0.0,
            'angle_pelvic':     0.0,
            # Clinical flags
            'flags':            [],
        }

    # ── Calibration ──────────────────────────────────────────

    def start_calibration(self):
        """Begin N-Pose calibration. Call for 3 seconds of packets."""
        self.calibrating   = True
        self.calibrated    = False
        self._calib_count  = 0
        self._calib_sum    = [[0.0]*4 for _ in range(NUM_SENSORS)]
        print("[GaitProcessor] N-Pose calibration started (3 seconds)...")

    def _update_calibration(self, sensors):
        """Accumulate sensor quaternions during calibration."""
        for s in sensors:
            i = s['id']
            q = s['q']
            self._calib_sum[i][0] += q[0]
            self._calib_sum[i][1] += q[1]
            self._calib_sum[i][2] += q[2]
            self._calib_sum[i][3] += q[3]
        self._calib_count += 1

        if self._calib_count >= CALIB_SAMPLES:
            n = self._calib_count
            for i in range(NUM_SENSORS):
                avg = [self._calib_sum[i][j] / n for j in range(4)]
                self.ref_quat[i] = quat_normalize(avg)
            self.calibrating = False
            self.calibrated  = True
            print("[GaitProcessor] Calibration complete. Reference quaternions stored.")
            return True
        return False

    def _apply_calibration(self, i, q_raw):
        """
        Apply N-Pose reference to get body-relative quaternion.
        q_body = ref_quat[i].conjugate * q_raw
        """
        if not self.calibrated:
            return q_raw
        return quat_multiply(quat_conjugate(self.ref_quat[i]), q_raw)

    # ── Main Processing Entry Point ───────────────────────────

    def process(self, packet):
        """
        Process one raw sensor packet.
        Returns a dict with all current angles and gait parameters.
        """
        sensors = packet.get('s', [])
        t_ms    = packet.get('t', 0)
        t_sec   = t_ms / 1000.0

        # Require at least 1 sensor (missing ones default to identity quaternion)
        if len(sensors) == 0:
            return None

        # Build indexed sensor list
        sd = {}
        for s in sensors:
            sd[s['id']] = s

        # Calibration accumulation
        if self.calibrating:
            done = self._update_calibration(sensors)
            if done:
                pass  # Calibration just finished

        # Apply N-Pose calibration to each sensor
        q = {}
        for i in range(NUM_SENSORS):
            if i in sd:
                q[i] = self._apply_calibration(i, sd[i]['q'])
            else:
                q[i] = [1.0, 0.0, 0.0, 0.0]

        # ── Compute Joint Angles ──────────────────────────────
        # Joint = relative rotation between adjacent segments
        q_l_hip   = compute_relative_quat(q[0], q[1])  # Pelvis → L Thigh
        q_r_hip   = compute_relative_quat(q[0], q[2])  # Pelvis → R Thigh
        q_l_knee  = compute_relative_quat(q[1], q[3])  # L Thigh → L Calf
        q_r_knee  = compute_relative_quat(q[2], q[4])  # R Thigh → R Calf
        q_l_ankle = compute_relative_quat(q[3], q[5])  # L Calf → L Foot
        q_r_ankle = compute_relative_quat(q[4], q[6])  # R Calf → R Foot

        a_l_hip   = extract_sagittal_angle(q_l_hip)
        a_r_hip   = extract_sagittal_angle(q_r_hip)
        a_l_knee  = extract_sagittal_angle(q_l_knee)
        a_r_knee  = extract_sagittal_angle(q_r_knee)
        a_l_ankle = extract_sagittal_angle(q_l_ankle)
        a_r_ankle = extract_sagittal_angle(q_r_ankle)
        a_pelvic  = extract_frontal_angle(compute_relative_quat([1,0,0,0], q[0]))

        # Store in history
        self.time_history.append(t_ms)
        self.angle_history['L_Hip'].append(a_l_hip)
        self.angle_history['R_Hip'].append(a_r_hip)
        self.angle_history['L_Knee'].append(a_l_knee)
        self.angle_history['R_Knee'].append(a_r_knee)
        self.angle_history['L_Ankle'].append(a_l_ankle)
        self.angle_history['R_Ankle'].append(a_r_ankle)
        self.angle_history['Pelvic'].append(a_pelvic)

        # Update current angles in params
        self.params['angle_l_hip']   = round(a_l_hip, 2)
        self.params['angle_r_hip']   = round(a_r_hip, 2)
        self.params['angle_l_knee']  = round(a_l_knee, 2)
        self.params['angle_r_knee']  = round(a_r_knee, 2)
        self.params['angle_l_ankle'] = round(a_l_ankle, 2)
        self.params['angle_r_ankle'] = round(a_r_ankle, 2)
        self.params['angle_pelvic']  = round(a_pelvic, 2)

        # ── Gait Event Detection ──────────────────────────────
        # Run if at least one foot sensor is present; use identity for the missing one
        lfoot = sd.get(5, {'a': [0.0, 0.0, 9.81], 'g': [0.0, 0.0, 0.0]})
        rfoot = sd.get(6, {'a': [0.0, 0.0, 9.81], 'g': [0.0, 0.0, 0.0]})
        if 5 in sd or 6 in sd:
            self._detect_gait_events(lfoot, rfoot, t_sec)

        # ── Temporal Parameters ───────────────────────────────
        self._update_temporal_params()

        # ── Postural Sway ─────────────────────────────────────
        self._sway_buf.append(a_pelvic)
        if len(self._sway_buf) >= 10:
            self.params['postural_sway'] = round(float(np.std(list(self._sway_buf))), 3)

        # ── Peak angles (rolling window max) ─────────────────
        if len(self.angle_history['L_Hip']) >= 50:
            self.params['peak_hip_flex_l']  = round(max(list(self.angle_history['L_Hip'])[-100:]), 1)
            self.params['peak_hip_flex_r']  = round(max(list(self.angle_history['R_Hip'])[-100:]), 1)
            self.params['peak_knee_flex_l'] = round(abs(min(list(self.angle_history['L_Knee'])[-100:])), 1)
            self.params['peak_knee_flex_r'] = round(abs(min(list(self.angle_history['R_Knee'])[-100:])), 1)
            self.params['peak_ankle_l']     = round(max(list(self.angle_history['L_Ankle'])[-100:]), 1)
            self.params['peak_ankle_r']     = round(max(list(self.angle_history['R_Ankle'])[-100:]), 1)

        # ── Clinical Flags ────────────────────────────────────
        self.params['flags'] = self._check_clinical_flags()

        # Return angles and params for broadcasting
        return {
            'angles': {
                'L_Hip':   a_l_hip,
                'R_Hip':   a_r_hip,
                'L_Knee':  a_l_knee,
                'R_Knee':  a_r_knee,
                'L_Ankle': a_l_ankle,
                'R_Ankle': a_r_ankle,
                'Pelvic':  a_pelvic,
            },
            'params':     dict(self.params),
            'calibrated': self.calibrated,
            'calibrating': self.calibrating,
            't':          t_ms,
            # Raw calibrated quaternions for 3D skeleton
            'quats': {str(i): q[i] for i in range(NUM_SENSORS)},
        }

    # ── Gait Event Detection ──────────────────────────────────

    def _detect_gait_events(self, s_lfoot, s_rfoot, t_sec):
        al = s_lfoot['a']
        gl = s_lfoot['g']
        ar = s_rfoot['a']
        gr = s_rfoot['g']

        amag_l = math.sqrt(sum(x*x for x in al))
        gmag_l = math.sqrt(sum(x*x for x in gl))
        amag_r = math.sqrt(sum(x*x for x in ar))
        gmag_r = math.sqrt(sum(x*x for x in gr))

        # Left heel contact
        if amag_l > HEEL_ACCEL_THRESH and (t_sec - self._last_heel_l) > EVENT_COOLDOWN:
            self._last_heel_l = t_sec
            self._heel_times_l.append(t_sec)
            self.params['step_count'] += 1

        # Left toe off
        if gmag_l > TOE_GYRO_THRESH and (t_sec - self._last_toe_l) > EVENT_COOLDOWN:
            self._last_toe_l = t_sec
            self._toe_times_l.append(t_sec)

        # Right heel contact
        if amag_r > HEEL_ACCEL_THRESH and (t_sec - self._last_heel_r) > EVENT_COOLDOWN:
            self._last_heel_r = t_sec
            self._heel_times_r.append(t_sec)
            self.params['step_count'] += 1

        # Right toe off
        if gmag_r > TOE_GYRO_THRESH and (t_sec - self._last_toe_r) > EVENT_COOLDOWN:
            self._last_toe_r = t_sec
            self._toe_times_r.append(t_sec)

    # ── Temporal Parameter Computation ───────────────────────

    def _update_temporal_params(self):
        # Step time: average of consecutive heel contact intervals (L and R interleaved)
        all_heels = sorted(
            [(t, 'L') for t in self._heel_times_l] +
            [(t, 'R') for t in self._heel_times_r]
        )
        if len(all_heels) >= 3:
            step_times = [all_heels[i+1][0] - all_heels[i][0]
                          for i in range(len(all_heels)-1)]
            avg_step = sum(step_times) / len(step_times)
            self.params['step_time'] = round(avg_step, 3)
            if avg_step > 0:
                self.params['cadence'] = round(60.0 / avg_step, 1)

        # Left stride time (heel-to-heel same foot)
        if len(self._heel_times_l) >= 2:
            stride_l = self._heel_times_l[-1] - self._heel_times_l[-2]
            self.params['stride_time_l'] = round(stride_l, 3)

        # Right stride time
        if len(self._heel_times_r) >= 2:
            stride_r = self._heel_times_r[-1] - self._heel_times_r[-2]
            self.params['stride_time_r'] = round(stride_r, 3)

        # Stance / Swing phase (left)
        if len(self._heel_times_l) >= 2 and len(self._toe_times_l) >= 1:
            stride_l = self.params.get('stride_time_l', 0)
            if stride_l > 0:
                # Stance = most recent heel contact to next toe-off on same side
                toe_after_heel = [t for t in self._toe_times_l
                                  if t > self._heel_times_l[-2]]
                if toe_after_heel:
                    stance_l = toe_after_heel[0] - self._heel_times_l[-2]
                    pct_l = min(100, max(0, stance_l / stride_l * 100))
                    self.params['stance_pct_l'] = round(pct_l, 1)
                    self.params['swing_pct_l']  = round(100 - pct_l, 1)

        # Stance / Swing phase (right)
        if len(self._heel_times_r) >= 2 and len(self._toe_times_r) >= 1:
            stride_r = self.params.get('stride_time_r', 0)
            if stride_r > 0:
                toe_after_heel = [t for t in self._toe_times_r
                                  if t > self._heel_times_r[-2]]
                if toe_after_heel:
                    stance_r = toe_after_heel[0] - self._heel_times_r[-2]
                    pct_r = min(100, max(0, stance_r / stride_r * 100))
                    self.params['stance_pct_r'] = round(pct_r, 1)
                    self.params['swing_pct_r']  = round(100 - pct_r, 1)

        # Symmetry Index = |L - R| / ((L + R) / 2) * 100
        stride_l = self.params.get('stride_time_l', 0)
        stride_r = self.params.get('stride_time_r', 0)
        if stride_l > 0 and stride_r > 0:
            avg = (stride_l + stride_r) / 2
            si  = abs(stride_l - stride_r) / avg * 100
            self.params['symmetry_idx'] = round(si, 1)

    # ── Clinical Flagging ─────────────────────────────────────

    def _check_clinical_flags(self):
        flags = []
        p = self.params

        def flag(name, value, lo, hi, unit=''):
            if value != 0 and not (lo <= value <= hi):
                direction = 'Low' if value < lo else 'High'
                flags.append(f"{name}: {value}{unit} ({direction}, normal {lo}–{hi}{unit})")

        flag('Cadence',        p['cadence'],         *NORMAL_RANGES['cadence'],    ' steps/min')
        flag('Step Time',      p['step_time'],        *NORMAL_RANGES['step_time'],   's')
        flag('Stance % (L)',   p['stance_pct_l'],     *NORMAL_RANGES['stance_pct'],  '%')
        flag('Stance % (R)',   p['stance_pct_r'],     *NORMAL_RANGES['stance_pct'],  '%')
        flag('Hip Flex (L)',   p['peak_hip_flex_l'],  *NORMAL_RANGES['hip_flex_peak'], '°')
        flag('Hip Flex (R)',   p['peak_hip_flex_r'],  *NORMAL_RANGES['hip_flex_peak'], '°')
        flag('Knee Flex (L)',  p['peak_knee_flex_l'], *NORMAL_RANGES['knee_flex_peak'], '°')
        flag('Knee Flex (R)',  p['peak_knee_flex_r'], *NORMAL_RANGES['knee_flex_peak'], '°')
        flag('Symmetry Idx',   p['symmetry_idx'],     *NORMAL_RANGES['symmetry_idx'],  '%')
        return flags

    # ── History Export (for report) ───────────────────────────

    def get_angle_history(self):
        """Return angle history as lists (for plotting in report)."""
        return {
            'times': list(self.time_history),
            **{k: list(v) for k, v in self.angle_history.items()}
        }
