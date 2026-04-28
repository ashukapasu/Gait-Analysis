/**
 * dashboard.js
 * ────────────
 * WebSocket client (Socket.IO) for the Gait Analysis dashboard.
 *
 * Handles:
 *   - Real-time Plotly chart updates (joint angles)
 *   - Gait parameter card updates
 *   - Calibration progress display
 *   - Session start/stop/report controls
 *   - 3D skeleton updates via GaitSkeleton
 */

// ─────────────────────────────────────────────────────────────
//  State
// ─────────────────────────────────────────────────────────────
const MAX_CHART_POINTS = 300;  // ~6 seconds at 50 Hz

const chartData = {
  Hip:   { t: [], L: [], R: [] },
  Knee:  { t: [], L: [], R: [] },
  Ankle: { t: [], L: [], R: [] },
};

let activeChart  = 'Hip';
let sessionActive = false;
let calibrating  = false;
let calibProgress = 0;
let skeleton     = null;
let socket       = null;
let chartInited  = false;
let t0           = null;   // First packet timestamp (for relative time axis)

const SENSOR_NAMES = ['Pelvis', 'L.Thigh', 'R.Thigh', 'L.Calf', 'R.Calf', 'L.Foot', 'R.Foot'];
let sensorState  = {};     // Latest per-sensor data from server

// ─────────────────────────────────────────────────────────────
//  DOM References
// ─────────────────────────────────────────────────────────────
const $  = id => document.getElementById(id);
const $$ = sel => document.querySelectorAll(sel);

// ─────────────────────────────────────────────────────────────
//  Plotly Chart Setup
// ─────────────────────────────────────────────────────────────
const CHART_COLORS = {
  L: '#4FC3F7',  // blue  — left
  R: '#FF8A65',  // orange — right
};

const CHART_LAYOUT = (title) => ({
  title: { text: title, font: { color: '#6B8099', size: 11 }, x: 0.02, xanchor: 'left' },
  paper_bgcolor: 'transparent',
  plot_bgcolor:  'transparent',
  font:   { color: '#6B8099', size: 10 },
  margin: { l: 42, r: 10, t: 30, b: 32 },
  xaxis: {
    title: 'Time (s)', color: '#3A5070',
    gridcolor: '#0F1E30', zerolinecolor: '#1A2A4A',
    tickfont: { size: 9 },
  },
  yaxis: {
    title: 'Angle (°)', color: '#3A5070',
    gridcolor: '#0F1E30', zerolinecolor: '#1A2A4A',
    tickfont: { size: 9 }, ticksuffix: '°',
  },
  legend: { font: { size: 9, color: '#6B8099' }, bgcolor: 'transparent' },
  hovermode: 'x unified',
  showlegend: true,
});

const CHART_CONFIG = {
  responsive: true,
  displayModeBar: false,
};

function initChart(joint) {
  const d = chartData[joint];
  const traces = [
    { x: [], y: [], name: 'Left', mode: 'lines', line: { color: CHART_COLORS.L, width: 1.5 } },
    { x: [], y: [], name: 'Right', mode: 'lines', line: { color: CHART_COLORS.R, width: 1.5 } },
  ];
  const titles = { Hip: 'Hip Flexion / Extension', Knee: 'Knee Flexion / Extension', Ankle: 'Ankle Dorsiflexion' };
  Plotly.newPlot('chart-container', traces, CHART_LAYOUT(titles[joint]), CHART_CONFIG);
  chartInited = true;
}

function switchChart(joint) {
  activeChart = joint;
  $$('.chart-tab').forEach(el => el.classList.toggle('active', el.dataset.joint === joint));
  initChart(joint);
  // Replay buffered data
  const d = chartData[joint];
  Plotly.update('chart-container', { x: [d.t, d.t], y: [d.L, d.R] });
}

function pushAngle(joint, t_sec, L, R) {
  const d = chartData[joint];
  d.t.push(t_sec); d.L.push(L); d.R.push(R);
  if (d.t.length > MAX_CHART_POINTS) {
    d.t.shift(); d.L.shift(); d.R.shift();
  }
  if (joint === activeChart && chartInited) {
    Plotly.update('chart-container', { x: [d.t, d.t], y: [d.L, d.R] });
  }
}

// ─────────────────────────────────────────────────────────────
//  Gait Parameter Cards
// ─────────────────────────────────────────────────────────────
const PARAM_MAP = [
  { id: 'p-cadence',    key: 'cadence',       fmt: v => v.toFixed(0),  unit: 'steps/min', lo: 100, hi: 120 },
  { id: 'p-step-time',  key: 'step_time',      fmt: v => v.toFixed(2),  unit: 's',         lo: 0.4, hi: 0.7 },
  { id: 'p-stride-l',   key: 'stride_time_l',  fmt: v => v.toFixed(2),  unit: 's',         lo: 0.8, hi: 1.4 },
  { id: 'p-stride-r',   key: 'stride_time_r',  fmt: v => v.toFixed(2),  unit: 's',         lo: 0.8, hi: 1.4 },
  { id: 'p-stance-l',   key: 'stance_pct_l',   fmt: v => v.toFixed(1),  unit: '%',         lo: 55,  hi: 65  },
  { id: 'p-stance-r',   key: 'stance_pct_r',   fmt: v => v.toFixed(1),  unit: '%',         lo: 55,  hi: 65  },
  { id: 'p-symmetry',   key: 'symmetry_idx',   fmt: v => v.toFixed(1),  unit: '%',         lo: 0,   hi: 10  },
  { id: 'p-steps',      key: 'step_count',     fmt: v => String(v),     unit: 'steps',     lo: null, hi: null },
];

const ANGLE_MAP = [
  { id: 'a-l-hip',   key: 'angle_l_hip',   color: '#4FC3F7' },
  { id: 'a-r-hip',   key: 'angle_r_hip',   color: '#FF8A65' },
  { id: 'a-l-knee',  key: 'angle_l_knee',  color: '#81C784' },
  { id: 'a-r-knee',  key: 'angle_r_knee',  color: '#F06292' },
  { id: 'a-l-ankle', key: 'angle_l_ankle', color: '#FFD54F' },
  { id: 'a-r-ankle', key: 'angle_r_ankle', color: '#CE93D8' },
  { id: 'a-pelvic',  key: 'angle_pelvic',  color: '#7B8FA8' },
];

function updateParamCards(params) {
  PARAM_MAP.forEach(({ id, key, fmt, unit, lo, hi }) => {
    const el = $(id);
    if (!el) return;
    const val = params[key] ?? 0;
    const valEl  = el.querySelector('.param-value');
    if (valEl) valEl.textContent = fmt(val);
    if (lo !== null && hi !== null) {
      const flagged = val !== 0 && (val < lo || val > hi);
      el.classList.toggle('flagged', flagged);
      el.classList.toggle('normal',  !flagged && val !== 0);
      if (valEl) valEl.classList.toggle('flagged', flagged);
    }
  });
}

function updateAngleCards(angles) {
  ANGLE_MAP.forEach(({ id, key }) => {
    const el = $(id);
    if (!el) return;
    const valEl = el.querySelector('.angle-value');
    if (valEl) valEl.textContent = (angles[key] ?? 0).toFixed(1) + '°';
  });
}

function updateFlagsDisplay(flags) {
  const el = $('flags-badge');
  if (!el) return;
  if (flags && flags.length > 0) {
    el.textContent = `⚠ ${flags.length} Flag${flags.length > 1 ? 's' : ''}`;
    el.title = flags.join('\n');
    el.style.display = '';
  } else {
    el.style.display = 'none';
  }
}

// ─────────────────────────────────────────────────────────────
//  Sensor Status Cards
// ─────────────────────────────────────────────────────────────
function updateSensorCards(sensors) {
  for (let i = 0; i < 7; i++) {
    const s = sensors[String(i)];
    if (!s) continue;
    sensorState[i] = s;
    const dot = $(`dot-${i}`);
    if (dot) dot.className = 'dot ' + (s.ok ? 'ok' : 'err');
    const wEl = $(`sw-${i}`);
    if (wEl) wEl.textContent = s.ok ? `w ${s.q[0].toFixed(3)}` : 'offline';
  }
}

// ─────────────────────────────────────────────────────────────
//  IMU Hover Tooltip
// ─────────────────────────────────────────────────────────────
const imuTooltip = document.getElementById('imu-tooltip');

function showSensorTooltip(idx, event) {
  const s = sensorState[idx];
  if (!s) return;
  const name   = SENSOR_NAMES[idx];
  const online = s.ok
    ? '<span style="color:#00E5AA">● Online</span>'
    : '<span style="color:#FF5252">● Offline</span>';

  imuTooltip.innerHTML = `
    <div style="font-weight:700;color:#4FC3F7;margin-bottom:8px;font-size:0.78rem">
      S${idx} — ${name} &nbsp;${online}
    </div>
    <div class="tt-section">Quaternion (calibrated)</div>
    <div class="tt-row"><span>w</span><span>${s.q[0].toFixed(4)}</span></div>
    <div class="tt-row"><span>x</span><span>${s.q[1].toFixed(4)}</span></div>
    <div class="tt-row"><span>y</span><span>${s.q[2].toFixed(4)}</span></div>
    <div class="tt-row"><span>z</span><span>${s.q[3].toFixed(4)}</span></div>
    <div class="tt-section">Accelerometer (m/s²)</div>
    <div class="tt-row"><span>x</span><span>${s.a[0].toFixed(3)}</span></div>
    <div class="tt-row"><span>y</span><span>${s.a[1].toFixed(3)}</span></div>
    <div class="tt-row"><span>z</span><span>${s.a[2].toFixed(3)}</span></div>
    <div class="tt-section">Gyroscope (°/s)</div>
    <div class="tt-row"><span>x</span><span>${s.g[0].toFixed(2)}</span></div>
    <div class="tt-row"><span>y</span><span>${s.g[1].toFixed(2)}</span></div>
    <div class="tt-row"><span>z</span><span>${s.g[2].toFixed(2)}</span></div>
  `;
  positionTooltip(event);
  imuTooltip.classList.add('visible');
}

function positionTooltip(event) {
  const margin = 14, w = 218, h = 310;
  let x = event.clientX + margin;
  let y = event.clientY + margin;
  if (x + w > window.innerWidth)  x = event.clientX - w - margin;
  if (y + h > window.innerHeight) y = window.innerHeight - h - margin;
  imuTooltip.style.left = x + 'px';
  imuTooltip.style.top  = y + 'px';
}

function hideSensorTooltip() {
  imuTooltip.classList.remove('visible');
}

// ─────────────────────────────────────────────────────────────
//  Calibration Progress
// ─────────────────────────────────────────────────────────────
let calibInterval = null;

function startCalibProgress() {
  const bar  = $('calib-bar');
  const fill = $('calib-fill');
  if (!bar || !fill) return;

  calibProgress = 0;
  bar.classList.add('visible');

  calibInterval = setInterval(() => {
    calibProgress = Math.min(100, calibProgress + 100 / (3000 / 100));
    fill.style.width = calibProgress + '%';
    if (calibProgress >= 100) clearInterval(calibInterval);
  }, 100);
}

function stopCalibProgress(success) {
  clearInterval(calibInterval);
  const bar  = $('calib-bar');
  const fill = $('calib-fill');
  if (bar)  bar.classList.remove('visible');
  if (fill) fill.style.width = '0%';
  showToast(success ? '✓ Calibration complete' : '✗ Calibration failed', success ? 'success' : 'error');
  $('btn-calib').disabled = false;
}

// ─────────────────────────────────────────────────────────────
//  Connection Status
// ─────────────────────────────────────────────────────────────
function setStatus(state, text) {
  const dot  = $('status-dot');
  const label = $('status-text');
  if (dot)   { dot.className = 'status-dot ' + (state || ''); }
  if (label) { label.textContent = text || ''; }
}

// ─────────────────────────────────────────────────────────────
//  Toast Notifications
// ─────────────────────────────────────────────────────────────
function showToast(msg, type = 'info', duration = 3000) {
  const el = $('toast');
  if (!el) return;
  el.textContent = msg;
  el.className   = `toast ${type} show`;
  setTimeout(() => { el.classList.remove('show'); }, duration);
}

// ─────────────────────────────────────────────────────────────
//  Patient Modal
// ─────────────────────────────────────────────────────────────
function openPatientModal() {
  $('patient-modal').classList.add('open');
}
function closePatientModal() {
  $('patient-modal').classList.remove('open');
}
function savePatient() {
  const info = {
    name:      $('pt-name').value.trim()  || 'Anonymous',
    id:        $('pt-id').value.trim()    || 'P001',
    age:       $('pt-age').value.trim()   || '—',
    clinician: $('pt-clinician').value.trim() || '—',
    notes:     $('pt-notes').value.trim(),
  };
  socket.emit('set_patient', info);
  $('header-patient-name').textContent = info.name;
  closePatientModal();
  showToast(`Patient set: ${info.name}`, 'success');
}

// ─────────────────────────────────────────────────────────────
//  Socket.IO Connection
// ─────────────────────────────────────────────────────────────
function initSocket() {
  socket = io();

  socket.on('connect', () => {
    setStatus('connected', 'Connected');
    showToast('Connected to Gait Analysis Server', 'success');
    console.log('[Dashboard] Socket connected');
  });

  socket.on('disconnect', () => {
    setStatus('', 'Disconnected');
    showToast('Server disconnected', 'error');
  });

  // ── Live sensor data at 50 Hz ────────────────────────────
  socket.on('sensor_data', (data) => {
    // Set time reference on first packet
    if (t0 === null) t0 = data.t;
    const t_sec = (data.t - t0) / 1000.0;

    const a = data.angles || {};

    // Push to chart buffers
    pushAngle('Hip',   t_sec, a.L_Hip   ?? 0, a.R_Hip   ?? 0);
    pushAngle('Knee',  t_sec, a.L_Knee  ?? 0, a.R_Knee  ?? 0);
    pushAngle('Ankle', t_sec, a.L_Ankle ?? 0, a.R_Ankle ?? 0);

    // Update angle cards
    updateAngleCards({
      angle_l_hip:   a.L_Hip   ?? 0,
      angle_r_hip:   a.R_Hip   ?? 0,
      angle_l_knee:  a.L_Knee  ?? 0,
      angle_r_knee:  a.R_Knee  ?? 0,
      angle_l_ankle: a.L_Ankle ?? 0,
      angle_r_ankle: a.R_Ankle ?? 0,
      angle_pelvic:  a.Pelvic  ?? 0,
    });

    // Update 3D skeleton
    if (skeleton && data.quats) {
      skeleton.updateFromQuaternions(data.quats);
    }

    // Update sensor status cards
    if (data.sensors) updateSensorCards(data.sensors);

    // Calibration badge
    if (data.calibrated && calibrating) {
      calibrating = false;
      stopCalibProgress(true);
    }
  });

  // ── Gait params at ~5 Hz ─────────────────────────────────
  socket.on('params_update', (params) => {
    updateParamCards(params);
    updateFlagsDisplay(params.flags);
  });

  // ── Calibration status ────────────────────────────────────
  socket.on('calib_status', (data) => {
    const badge = $('calib-badge');
    if (data.calibrated) {
      if (badge) { badge.textContent = '✓ Calibrated'; badge.className = 'status-badge ok'; }
    } else if (data.calibrating) {
      if (badge) { badge.textContent = '⟳ Calibrating...'; badge.className = 'status-badge warn'; }
    } else {
      if (badge) { badge.textContent = '○ Not calibrated'; badge.className = 'status-badge off'; }
    }
  });

  // ── Session events ────────────────────────────────────────
  socket.on('session_event', (data) => {
    if ('active' in data) {
      sessionActive = data.active;
      const btnStart = $('btn-start');
      const btnStop  = $('btn-stop');
      const btnReport = $('btn-report');
      if (btnStart)  btnStart.disabled  = sessionActive;
      if (btnStop)   btnStop.disabled   = !sessionActive;
      if (btnReport) btnReport.disabled = sessionActive;
      // Update record indicator
      if (btnStart) btnStart.classList.toggle('recording', sessionActive);
      if (data.active) showToast('Session started — recording', 'info');
    }
    if (data.duration)      showToast(`Session stopped — ${data.duration}`, 'success');
    if (data.csv_saved)     showToast(`CSV saved: ${data.csv_saved}`, 'success');
    if (data.report_generating) showToast('Generating PDF report...', 'info');
    if (data.report_ready) {
      showToast('Report ready — click to download', 'success', 5000);
      // Create download link
      const a = document.createElement('a');
      a.href = `/reports/${data.report_ready}`;
      a.download = data.report_ready;
      a.click();
    }
    if (data.patient) {
      const nameEl = $('header-patient-name');
      if (nameEl) nameEl.textContent = data.patient.name || 'Anonymous';
    }
  });

  socket.on('error', (data) => {
    showToast(data.msg || 'An error occurred', 'error');
  });
}

// ─────────────────────────────────────────────────────────────
//  Button Handlers
// ─────────────────────────────────────────────────────────────
function onCalibrate() {
  socket.emit('calibrate');
  calibrating = true;
  $('btn-calib').disabled = true;
  startCalibProgress();
  showToast('Hold N-Pose for 3 seconds...', 'info', 3500);
}

function onStartSession() {
  socket.emit('start_session');
}

function onStopSession() {
  socket.emit('stop_session');
}

function onSaveCSV() {
  socket.emit('save_csv');
}

function onGenerateReport() {
  socket.emit('generate_report');
}

// ─────────────────────────────────────────────────────────────
//  Init
// ─────────────────────────────────────────────────────────────
document.addEventListener('DOMContentLoaded', () => {
  // Init 3D skeleton
  skeleton = new GaitSkeleton('skeleton-container');

  // Init Plotly chart
  initChart('Hip');

  // Chart tab switching
  $$('.chart-tab').forEach(tab => {
    tab.addEventListener('click', () => switchChart(tab.dataset.joint));
  });

  // Button wiring
  const wire = (id, fn) => { const el = $(id); if (el) el.addEventListener('click', fn); };
  wire('btn-calib',      onCalibrate);
  wire('btn-start',      onStartSession);
  wire('btn-stop',       onStopSession);
  wire('btn-csv',        onSaveCSV);
  wire('btn-report',     onGenerateReport);
  wire('btn-patient',    openPatientModal);
  wire('modal-save',     savePatient);
  wire('modal-cancel',   closePatientModal);

  // Keyboard shortcut: Esc closes modal
  document.addEventListener('keydown', e => {
    if (e.key === 'Escape') closePatientModal();
  });

  // Sensor row hover → IMU tooltip
  $$('.sensor-row').forEach(row => {
    const idx = parseInt(row.dataset.idx);
    row.addEventListener('mouseenter', e => showSensorTooltip(idx, e));
    row.addEventListener('mousemove',  e => positionTooltip(e));
    row.addEventListener('mouseleave', hideSensorTooltip);
  });

  // Connect Socket.IO
  initSocket();

  // Fetch initial status
  fetch('/status')
    .then(r => r.json())
    .then(s => {
      const mode = s.simulated ? 'simulated' : s.connected ? 'connected' : '';
      const text = s.simulated ? 'Simulated Mode' :
                   s.connected ? 'Hardware Connected' : 'Waiting for Teensy...';
      setStatus(mode, text);
    })
    .catch(() => setStatus('', 'Server starting...'));
});
