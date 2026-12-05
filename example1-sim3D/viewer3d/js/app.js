/**
 * Mô-đun E: Digital Twin Gắp Phôi Thông Minh UR5e & Trình Mô Phỏng PolyScope
 * Tích hợp phát lại quỹ đạo CHOMP/TOPP-RA từ MATLAB, chẩn đoán FK/IK/Kỳ dị 6-DoF,
 * Teach Pendant (điểm dạy & URScript), màn hình Vision 6-DoF, đồ thị trực tiếp,
 * mô phỏng sự cố SCADA (Phân loại phôi NG + Tụt áp hút) và khóa liên động an toàn.
 */

import {
  HOME_Q,
  VEL_LIMIT_RAD_S,
  DH_TABLE,
  computeFK,
  computeJacobianAndSingularity,
  solveIK,
  interpolateJoints,
  generateURScript,
  getAutoURScriptLines,
  parseURScriptToWaypoints
} from './ur5e_kinematics.js';

import { createFactoryScene } from './factory_scene.js';
import { VisionMonitor, TelemetryCharts } from './vision_and_charts.js';

const RAD2DEG = 180 / Math.PI;
const DEG2RAD = Math.PI / 180;
const SPEED_OPTIONS = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0];
const PART_CONFIDENCES = [0.986, 0.974, 0.991, 0.968, 0.989, 0.979, 0.994, 0.965];
const MAX_CHART_HISTORY = 180;
const MAX_EVENT_LOGS = 90;

const PHASE_META = {
  home:      { pill: 'CHỜ LỆNH · HOME',        bg: 'rgba(56, 189, 248, 0.16)', color: '#38bdf8', line: 5 },
  detect:    { pill: 'NHẬN DẠNG · VISION',     bg: 'rgba(56, 189, 248, 0.22)', color: '#7dd3fc', line: 8 },
  approach:  { pill: 'TIẾP CẬN · CHOMP',       bg: 'rgba(56, 189, 248, 0.20)', color: '#38bdf8', line: 10 },
  vacOn:     { pill: 'HÚT PHÔI · VAC ON',      bg: 'rgba(16, 185, 129, 0.20)', color: '#34d399', line: 11 },
  transport: { pill: 'VẬN CHUYỂN · BÀN OK',    bg: 'rgba(16, 185, 129, 0.18)', color: '#6ee7b7', line: 16 },
  ngReject:  { pill: 'LỖI NG · KHAY ĐỎ',       bg: 'rgba(239, 68, 68, 0.24)',  color: '#fca5a5', line: 14 },
  vacOff:    { pill: 'NHẢ PHÔI · VAC OFF',     bg: 'rgba(245, 158, 11, 0.20)', color: '#fcd34d', line: 18 },
  retHome:   { pill: 'VỀ HOME · CHOMP',        bg: 'rgba(56, 189, 248, 0.16)', color: '#93c5fd', line: 21 },
  complete:  { pill: 'HOÀN THÀNH · 8/8 OK',    bg: 'rgba(16, 185, 129, 0.24)', color: '#34d399', line: 23 },
  manual:    { pill: 'THỦ CÔNG · TEACH',       bg: 'rgba(245, 158, 11, 0.20)', color: '#fbbf24', line: 5 },
  vacFault:  { pill: 'LỖI ÁP SUẤT · ALARM',    bg: 'rgba(239, 68, 68, 0.24)',  color: '#fca5a5', line: 11 },
  estop:     { pill: 'E-STOP · KHẨN CẤP',      bg: 'rgba(239, 68, 68, 0.30)',  color: '#fecaca', line: 1 }
};

// --- Các hàm tiện ích ma trận 4x4 theo cột (column-major) ---

function mulMat4(a, b, out = new Float64Array(16)) {
  for (let col = 0; col < 4; col++) {
    const c = col * 4;
    const b0 = b[c];
    const b1 = b[c + 1];
    const b2 = b[c + 2];
    const b3 = b[c + 3];
    out[c]     = a[0] * b0 + a[4] * b1 + a[8]  * b2 + a[12] * b3;
    out[c + 1] = a[1] * b0 + a[5] * b1 + a[9]  * b2 + a[13] * b3;
    out[c + 2] = a[2] * b0 + a[6] * b1 + a[10] * b2 + a[14] * b3;
    out[c + 3] = a[3] * b0 + a[7] * b1 + a[11] * b2 + a[15] * b3;
  }
  return out;
}

function invertRigidMat4(m) {
  const inv = new Float64Array(16);
  inv[0] = m[0]; inv[1] = m[4]; inv[2]  = m[8];
  inv[4] = m[1]; inv[5] = m[5]; inv[6]  = m[9];
  inv[8] = m[2]; inv[9] = m[6]; inv[10] = m[10];
  inv[15] = 1;
  const px = m[12], py = m[13], pz = m[14];
  inv[12] = -(inv[0] * px + inv[4] * py + inv[8]  * pz);
  inv[13] = -(inv[1] * px + inv[5] * py + inv[9]  * pz);
  inv[14] = -(inv[2] * px + inv[6] * py + inv[10] * pz);
  return inv;
}

function makeFlatPoseMat4(pos) {
  const m = new Float64Array(16);
  m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1;
  m[12] = pos[0];
  m[13] = pos[1];
  m[14] = pos[2];
  return m;
}

function clamp(val, lo, hi) {
  return val < lo ? lo : val > hi ? hi : val;
}

function formatSec(sec) {
  return `${Math.max(0, sec).toFixed(1)}s`;
}

function formatLogClock(sec) {
  const s = Math.max(0, sec);
  const mins = Math.floor(s / 60);
  const rem = (s % 60).toFixed(1).padStart(4, '0');
  return `${String(mins).padStart(2, '0')}:${rem}`;
}

/**
 * Chuyển chuỗi trạng thái tiếng Anh từ MATLAB `simData.status[f]` sang tiếng Việt
 * chỉ để hiển thị trên #status-text (không làm thay đổi dữ liệu gốc của simData).
 */
function formatStatusVi(rawStatus) {
  const s = String(rawStatus || '').trim();
  if (!s) return 'Đang vận hành...';
  if (/^Initializing\.{0,3}$/i.test(s)) return 'Đang khởi tạo...';

  let m = s.match(/^Home position\s*-\s*(\d+)\s*PVC fittings detected$/i);
  if (m) return `Vị trí Home — Đã nhận diện ${m[1]} chi tiết ống nối PVC`;

  m = s.match(/^Approaching\s+(.+?)\s*\((\d+\/\d+)\)$/i);
  if (m) return `Đang tiếp cận phôi ${m[1]} (${m[2]})`;

  m = s.match(/^Vacuum ON\s*-\s*Grasped\s+(.+?)\s*\((\d+\/\d+)\)$/i);
  if (m) return `Bật chân không — Đã hút phôi ${m[1]} (${m[2]})`;

  m = s.match(/^Transporting\s+(.+?)\s+to Sorting Table\s*\((\d+\/\d+)\)$/i);
  if (m) return `Đang vận chuyển phôi ${m[1]} sang bàn phân loại (${m[2]})`;

  m = s.match(/^Vacuum OFF\s*-\s*Placed\s+(.+?)\s*\((\d+\/\d+)\)$/i);
  if (m) return `Tắt chân không — Đã đặt phôi ${m[1]} (${m[2]})`;

  m = s.match(/^Returning to Home\s*\((\d+\/\d+)\s*placed\)$/i);
  if (m) return `Đang quay về vị trí Home (đã xếp ${m[1]})`;

  m = s.match(/^Completed!\s*All\s*(\d+\/\d+)\s*PVC parts sorted\.?$/i);
  if (m) return `Hoàn thành! Đã phân loại đủ ${m[1]} chi tiết PVC.`;

  return s;
}

function downloadTextFile(filename, content, mimeType) {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

// --- Tiền xử lý dữ liệu động học MATLAB & siêu dữ liệu từng chu kỳ ---

function precomputeTelemetry(simData, Q) {
  const totalFrames = Math.min(
    simData.totalFrames || simData.linkMats.length,
    simData.linkMats.length,
    simData.partMats.length,
    Q.length
  );
  const fps = Number(simData.fps) > 0 ? Number(simData.fps) : 30;
  const dt = 1 / fps;
  const numParts = Array.isArray(simData.partNames) ? simData.partNames.length : 8;

  const QD = new Array(totalFrames);
  const tcpSpeed = new Float64Array(totalFrames);
  const maxJointVel = new Float64Array(totalFrames);
  const cumVacFrames = new Int32Array(totalFrames);

  let vacAcc = 0;
  for (let f = 0; f < totalFrames; f++) {
    const qd = new Array(6);
    let maxV = 0;
    for (let j = 0; j < 6; j++) {
      let v = 0;
      if (totalFrames >= 2) {
        if (f === 0) {
          v = (Q[1][j] - Q[0][j]) / dt;
        } else if (f === totalFrames - 1) {
          v = (Q[f][j] - Q[f - 1][j]) / dt;
        } else {
          v = (Q[f + 1][j] - Q[f - 1][j]) / (2 * dt);
        }
      }
      qd[j] = v;
      const absV = Math.abs(v);
      if (absV > maxV) maxV = absV;
    }
    QD[f] = qd;
    maxJointVel[f] = maxV;

    if (f > 0 && simData.tcpPos[f] && simData.tcpPos[f - 1]) {
      const a = simData.tcpPos[f - 1];
      const b = simData.tcpPos[f];
      tcpSpeed[f] = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / dt;
    }

    if (simData.vacuum[f]) vacAcc++;
    cumVacFrames[f] = vacAcc;
  }

  // Phát hiện các khoảng thời gian bật chân không và ghép từng chu kỳ với đúng chỉ số phôi PVC đang di chuyển
  const vacIntervals = [];
  let inVac = false;
  let vacStart = 0;
  for (let f = 0; f < totalFrames; f++) {
    const vac = Boolean(simData.vacuum[f]);
    if (vac && !inVac) {
      inVac = true;
      vacStart = f;
    } else if (!vac && inVac) {
      inVac = false;
      vacIntervals.push({ vacOnStart: vacStart, vacOffStart: f });
    }
  }
  if (inVac) {
    vacIntervals.push({ vacOnStart: vacStart, vacOffStart: totalFrames - 1 });
  }

  const cycles = vacIntervals.map((iv, cIdx) => {
    const startMats = simData.partMats[iv.vacOnStart];
    const endMats = simData.partMats[Math.min(totalFrames - 1, iv.vacOffStart)];
    let partIdx = cIdx % numParts;
    let bestDist = -1;
    for (let p = 0; p < numParts; p++) {
      const off = p * 16;
      const dist = Math.hypot(
        endMats[off + 12] - startMats[off + 12],
        endMats[off + 13] - startMats[off + 13],
        endMats[off + 14] - startMats[off + 14]
      );
      if (dist > bestDist) {
        bestDist = dist;
        partIdx = p;
      }
    }

    let approachStart = iv.vacOnStart;
    while (approachStart > 0 && String(simData.status[approachStart - 1] || '').startsWith('Approaching')) {
      approachStart--;
    }

    let transportStart = iv.vacOnStart;
    while (transportStart < iv.vacOffStart && String(simData.status[transportStart] || '').startsWith('Vacuum ON')) {
      transportStart++;
    }

    let retHomeStart = iv.vacOffStart;
    while (retHomeStart < totalFrames && String(simData.status[retHomeStart] || '').startsWith('Vacuum OFF')) {
      retHomeStart++;
    }

    return {
      cycleIdx: cIdx,
      cycleNum: cIdx + 1,
      partIdx,
      partName: simData.partNames?.[partIdx] || 'Ishape',
      partLabel: simData.partLabels?.[partIdx] || 'Part',
      approachStart,
      vacOnStart: iv.vacOnStart,
      transportStart,
      vacOffStart: iv.vacOffStart,
      retHomeStart,
      cycleEnd: totalFrames - 1
    };
  });

  for (let i = 0; i < cycles.length; i++) {
    if (i + 1 < cycles.length) {
      cycles[i].cycleEnd = cycles[i + 1].approachStart - 1;
    } else {
      let endF = cycles[i].retHomeStart;
      while (endF < totalFrames && !String(simData.status[endF] || '').startsWith('Completed')) {
        endF++;
      }
      cycles[i].cycleEnd = Math.max(cycles[i].retHomeStart, endF - 1);
    }
  }

  const cycleOfPart = new Int32Array(numParts).fill(-1);
  cycles.forEach((c) => {
    cycleOfPart[c.partIdx] = c.cycleIdx;
  });

  const frameCycleIdx = new Int32Array(totalFrames).fill(-1);
  const framePhase = new Array(totalFrames).fill('home');
  const firstApproach = cycles.length > 0 ? cycles[0].approachStart : totalFrames;
  const detectLeadFrames = Math.min(6, Math.floor(firstApproach / 2));

  for (let f = 0; f < totalFrames; f++) {
    const s = String(simData.status[f] || '');
    if (s.startsWith('Completed')) {
      framePhase[f] = 'complete';
      frameCycleIdx[f] = cycles.length - 1;
      continue;
    }

    let matched = -1;
    for (let i = 0; i < cycles.length; i++) {
      if (f >= cycles[i].approachStart && f <= cycles[i].cycleEnd) {
        matched = i;
        break;
      }
    }
    frameCycleIdx[f] = matched;

    if (matched === -1) {
      framePhase[f] = f >= firstApproach - detectLeadFrames && firstApproach > 0 ? 'detect' : 'home';
    } else {
      const c = cycles[matched];
      if (f < c.vacOnStart) framePhase[f] = 'approach';
      else if (f < c.transportStart) framePhase[f] = 'vacOn';
      else if (f < c.vacOffStart) framePhase[f] = 'transport';
      else if (f < c.retHomeStart) framePhase[f] = 'vacOff';
      else framePhase[f] = 'retHome';
    }
  }

  return {
    totalFrames,
    fps,
    dt,
    numParts,
    QD,
    tcpSpeed,
    maxJointVel,
    cumVacFrames,
    cycles,
    cycleOfPart,
    frameCycleIdx,
    framePhase
  };
}

// --- Khởi động ứng dụng chính ---

async function bootDigitalTwin() {
  const $ = (id) => document.getElementById(id);

  // Bộ nhớ đệm phần tử DOM
  const dom = {
    loading: $('loading'),
    loadingText: $('loading-text'),
    canvasContainer: $('canvas-container'),

    // Thanh điều khiển phía trên
    btnModeAuto: $('btn-mode-auto'),
    btnModeManual: $('btn-mode-manual'),
    btnServo: $('btn-servo'),
    btnEstop: $('btn-estop'),
    btnResetAll: $('btn-reset-all'),
    btnToggleLeft: $('btn-toggle-left'),
    btnToggleRight: $('btn-toggle-right'),
    btnToggleFactory: $('btn-toggle-factory'),
    btnToggleFov: $('btn-toggle-fov'),
    btnToggleAxes: $('btn-toggle-axes'),
    btnToggleCabinet: $('btn-toggle-cabinet'),
    badgeMode: $('badge-mode'),
    badgeFps: $('badge-fps'),
    badgeOee: $('badge-oee'),
    badgeCycle: $('badge-cycle'),

    // Ngăn kéo & Tab điều hướng
    panelLeft: $('panel-left'),
    panelRight: $('panel-right'),
    leftTabBtns: Array.from(document.querySelectorAll('[data-left-tab]')),
    rightTabBtns: Array.from(document.querySelectorAll('[data-right-tab]')),
    leftPanes: {
      urscript: $('ltab-urscript'),
      jog: $('ltab-jog'),
      kinematics: $('ltab-kinematics'),
      teach: $('ltab-teach')
    },
    rightPanes: {
      vision: $('rtab-vision'),
      charts: $('rtab-charts'),
      scada: $('rtab-scada')
    },

    // Tab trái 1: URScript & Stateflow
    stateflowPill: $('stateflow-pill'),
    statusText: $('status-text'),
    urscriptViewer: $('urscript-viewer'),

    // Tab trái 2: Jog FK & IK Đề-các
    sliders: [1, 2, 3, 4, 5, 6].map((i) => $(`slider-j${i}`)),
    sliderVals: [1, 2, 3, 4, 5, 6].map((i) => $(`val-j${i}`)),
    jogStepBtns: Array.from(document.querySelectorAll('[data-jog-joint]')),
    btnJogHome: $('btn-jog-home'),
    btnJogBin: $('btn-jog-bin'),
    btnJogTable: $('btn-jog-table'),
    btnManualVac: $('btn-manual-vac'),
    ikX: $('ik-x'),
    ikY: $('ik-y'),
    ikZ: $('ik-z'),
    ikRx: $('ik-rx'),
    ikRy: $('ik-ry'),
    ikRz: $('ik-rz'),
    btnIkSolve: $('btn-ik-solve'),
    ikResultMsg: $('ik-result-msg'),

    // Tab trái 3: Bảng D-H, T06 & Giám sát điểm kỳ dị
    dhTableBody: $('dh-table-body'),
    t06Matrix: $('t06-matrix'),
    singBadge: $('sing-badge'),
    singW: $('sing-w'),
    singCond: $('sing-cond'),
    singDetail: $('sing-detail'),

    // Tab trái 4: Điểm dạy (Teach Waypoints)
    btnWpRecord: $('btn-wp-record'),
    btnWpPlay: $('btn-wp-play'),
    btnWpClear: $('btn-wp-clear'),
    btnWpExportJson: $('btn-wp-export-json'),
    btnWpExportUr: $('btn-wp-export-ur'),
    waypointList: $('waypoint-list'),
    teachUrscriptBox: $('teach-urscript-box'),

    // Tab phải 1: Vision 6-DoF
    btnVisRgb: $('btn-vis-rgb'),
    btnVisMask: $('btn-vis-mask'),
    btnVisPose: $('btn-vis-pose'),
    btnVisScan: $('btn-vis-scan'),
    visionCanvas: $('vision-canvas'),
    visionTelemetry: $('vision-telemetry'),
    partInventoryGrid: $('part-inventory-grid'),

    // Tab phải 2: Đồ thị & Chỉ số TCP
    chartJoints: $('chart-joints'),
    chartVelocity: $('chart-velocity'),
    kpiTcpPos: $('kpi-tcp-pos'),
    kpiTcpSpeed: $('kpi-tcp-speed'),
    kpiMaxVel: $('kpi-max-vel'),
    kpiVacDuty: $('kpi-vac-duty'),

    // Tab phải 3: SCADA, Mô phỏng lỗi & PLC I/O
    scadaPicked: $('scada-picked'),
    scadaOk: $('scada-ok'),
    scadaNg: $('scada-ng'),
    scadaThroughput: $('scada-throughput'),
    btnFaultNg: $('btn-fault-ng'),
    btnFaultVac: $('btn-fault-vac'),
    btnFaultClear: $('btn-fault-clear'),
    faultStatusText: $('fault-status-text'),
    ioDiCam: $('io-di-cam'),
    ioDiPart: $('io-di-part'),
    ioDiVacOk: $('io-di-vac-ok'),
    ioDiSafety: $('io-di-safety'),
    ioDoVac: $('io-do-vac'),
    ioDoGreen: $('io-do-green'),
    ioDoAmber: $('io-do-amber'),
    ioDoRed: $('io-do-red'),
    eventLog: $('event-log'),

    // Thanh điều khiển phía dưới
    timeCurr: $('time-curr'),
    scrubber: $('scrubber'),
    timeTotal: $('time-total'),
    frameCounter: $('frame-counter'),
    btnPlay: $('btn-play'),
    btnReplay: $('btn-replay'),
    btnSpeed: $('btn-speed'),
    btnTrail: $('btn-trail'),
    btnRecord: $('btn-record'),
    camBtns: Array.from(document.querySelectorAll('[data-cam]'))
  };

  // --- 1. Nạp song song các tệp dữ liệu mô phỏng ---
  let simData, jointData, reportMetrics;
  try {
    dom.loadingText.textContent = 'Đang tải dữ liệu MATLAB CHOMP/TOPP-RA & chuỗi khớp UR5e...';
    const [simRes, jointRes, reportRes] = await Promise.all([
      fetch('../binpicking_sim_data.json').then((r) => {
        if (!r.ok) throw new Error(`HTTP ${r.status} binpicking_sim_data.json`);
        return r.json();
      }),
      fetch('../joint_timeseries.json').then((r) => {
        if (!r.ok) throw new Error(`HTTP ${r.status} joint_timeseries.json`);
        return r.json();
      }),
      fetch('../report_metrics.json')
        .then((r) => (r.ok ? r.json() : null))
        .catch(() => null)
    ]);
    simData = simRes;
    jointData = jointRes;
    reportMetrics = reportRes;
  } catch (err) {
    dom.loadingText.textContent = `Lỗi nạp dữ liệu mô phỏng: ${err.message}`;
    return;
  }

  const Q = jointData.Q;
  const meta = precomputeTelemetry(simData, Q);
  const { totalFrames, fps, dt, numParts, QD, tcpSpeed, maxJointVel, cumVacFrames, cycles, cycleOfPart, frameCycleIdx, framePhase } = meta;

  const fallbackTotalDur = (totalFrames - 1) / fps;
  const fallbackThroughput = fallbackTotalDur > 0 ? (cycles.length / fallbackTotalDur) * 3600 : 545.1;
  const metrics = {
    totalDurationSec: reportMetrics?.totalDurationSec ?? fallbackTotalDur,
    estimatedThroughputPerHour: reportMetrics?.estimatedThroughputPerHour ?? fallbackThroughput,
    velLimitRadS: reportMetrics?.velLimitRadS ?? VEL_LIMIT_RAD_S
  };

  // --- 2. Khởi tạo cảnh 3D & các hệ thống con 2D ---
  const sceneCtrl = await createFactoryScene(dom.canvasContainer, simData, (pct, msg) => {
    dom.loadingText.textContent = `${msg} (${Math.round(pct * 100)}%)`;
  });

  const visionMonitor = new VisionMonitor(dom.visionCanvas);
  const telemetryCharts = new TelemetryCharts(dom.chartJoints, dom.chartVelocity);

  // Dựng bảng D-H một lần và lưu tham chiếu các ô góc khớp theta trực tiếp
  dom.dhTableBody.innerHTML = '';
  const dhThetaCells = DH_TABLE.map((row) => {
    const tr = document.createElement('tr');
    const alphaStr = row.alphaDeg > 0 ? `+${row.alphaDeg}` : `${row.alphaDeg}`;
    tr.innerHTML = `<td>${row.joint}</td><td>${row.a.toFixed(4)}</td><td>${row.d.toFixed(4)}</td><td>${alphaStr}</td><td>0.0</td>`;
    dom.dhTableBody.appendChild(tr);
    return tr.lastElementChild;
  });

  // Lưu tham chiếu 16 ô ma trận T0^TCP
  dom.t06Matrix.innerHTML = '';
  const t06Cells = [];
  for (let i = 0; i < 16; i++) {
    const cell = document.createElement('div');
    cell.className = 't06-cell';
    cell.textContent = '0.000';
    dom.t06Matrix.appendChild(cell);
    t06Cells.push(cell);
  }

  // Nạp chương trình URScript tự động từ mô-đun động học
  const urScriptLines = getAutoURScriptLines();
  dom.urscriptViewer.innerHTML = '';
  const urLineEls = new Map();
  for (const entry of urScriptLines) {
    const div = document.createElement('div');
    div.className = 'ur-line';
    const lnSpan = document.createElement('span');
    lnSpan.className = 'ln';
    lnSpan.textContent = String(entry.line).padStart(2, '0');
    const codeEl = document.createElement('code');
    codeEl.textContent = entry.code;
    div.appendChild(lnSpan);
    div.appendChild(codeEl);
    dom.urscriptViewer.appendChild(div);
    urLineEls.set(entry.line, div);
  }

  // Tạo 8 thẻ trạng thái phôi một lần và lưu tham chiếu ô trạng thái
  dom.partInventoryGrid.innerHTML = '';
  const partPillEls = [];
  for (let p = 0; p < numParts; p++) {
    const label = simData.partLabels?.[p] || simData.partNames?.[p] || `Phôi ${p + 1}`;
    const pill = document.createElement('div');
    pill.className = 'part-pill part-bin';
    const leftSpan = document.createElement('span');
    leftSpan.textContent = `#${p + 1} ${label}`;
    const rightSpan = document.createElement('span');
    rightSpan.textContent = 'Thùng';
    pill.appendChild(leftSpan);
    pill.appendChild(rightSpan);
    dom.partInventoryGrid.appendChild(pill);
    partPillEls.push({ pill, statusSpan: rightSpan });
  }

  // Thiết lập thanh tiến trình & các chỉ số KPI tĩnh
  dom.scrubber.min = '0';
  dom.scrubber.max = String(Math.max(0, totalFrames - 1));
  dom.timeTotal.textContent = formatSec(metrics.totalDurationSec);
  dom.scadaThroughput.textContent = `${Math.round(metrics.estimatedThroughputPerHour)} /h`;

  // --- 3. Trạng thái ứng dụng ---
  const state = {
    mode: 'AUTO',              // 'AUTO' | 'MANUAL'
    servoOn: true,
    estopActive: false,
    autoPlaying: true,
    frame: 0,
    frameFloat: 0,
    speedIdx: 2,               // 1.0x
    activeLeftTab: 'urscript',
    activeRightTab: 'vision',

    // Bật/Tắt giao diện & lớp hiển thị 3D
    leftOpen: true,
    rightOpen: true,
    factoryVisible: true,
    fovVisible: true,
    axesVisible: true,
    trailVisible: true,
    cabinetOpen: false,

    // Chế độ Thủ công / Dạy điểm
    qManual: HOME_Q.slice(),
    manualVac: false,
    manualAnim: null,          // { traj, idx, vacOnEnd, statusMsg, onDone }
    teachQueue: null,          // { steps: [{ q, vac, wpName }], idx, prevTcp }
    waypoints: [],
    qHistoryDeg: [],
    lastManualTcp: computeFK(HOME_Q).tcpPos,
    lastManualQ: HOME_Q.slice(),

    // Mô phỏng lỗi công nghiệp
    armNgNext: false,
    ngParts: new Set(),        // Tập partIdx bị đánh dấu lỗi NG trong lô hiện tại
    ngSettledMats: new Map(),  // partIdx -> Float64Array(16) nằm yên trong Khay NG Đỏ
    ngDiversion: null,         // Quỹ đạo phân loại phôi NG đang chạy
    vacFaultTimer: 0,
    vacFaultResumePlay: false,

    // Theo dõi hiển thị & nhật ký
    activeUrLine: -1,
    lastLoggedKey: '',
    lastKinRenderMs: -1000,
    lastChartRenderMs: -1000,
    scanPulseEndMs: 0,
    currentQ: Q[0].slice(),
    currentQd: new Array(6).fill(0),
    currentTcpPos: simData.tcpPos[0].slice(),
    currentTcpMat: computeFK(Q[0]).tcpMat,
    currentTcpSpeed: 0,
    currentVac: false,

    // Bộ ghi hình Video WebM
    mediaRecorder: null,
    recordedChunks: []
  };

  const partMatsBuf = new Float64Array(numParts * 16);

  // --- 4. Các hàm cập nhật giao diện (tránh cấp phát rác & giảm tần suất ghi DOM) ---

  function appendEventLog(message, level = 'info') {
    const nowSec = state.mode === 'AUTO' ? state.frame / fps : performance.now() / 1000;
    const div = document.createElement('div');
    div.className = 'log-entry' + (level === 'ok' ? ' log-ok' : level === 'warn' ? ' log-warn' : level === 'err' ? ' log-err' : '');
    div.textContent = `[${formatLogClock(nowSec)}] ${message}`;
    dom.eventLog.prepend(div);
    while (dom.eventLog.childElementCount > MAX_EVENT_LOGS) {
      dom.eventLog.lastElementChild.remove();
    }
  }

  function setLed(el, status) {
    // status: 'off' | 'on' | 'warn' | 'err'
    el.classList.remove('led-on', 'led-warn', 'led-err');
    if (status === 'on') el.classList.add('led-on');
    else if (status === 'warn') el.classList.add('led-warn');
    else if (status === 'err') el.classList.add('led-err');
  }

  function setStateflowStyle(phaseKey) {
    const metaInfo = PHASE_META[phaseKey] || PHASE_META.home;
    let pillText = metaInfo.pill;
    if (phaseKey === 'complete' && state.ngSettledMats.size > 0) {
      const ngCount = state.ngSettledMats.size;
      const okCount = Math.max(0, cycles.length - ngCount);
      pillText = `HOÀN THÀNH · ${okCount}/${cycles.length} OK · ${ngCount} NG`;
    }
    dom.stateflowPill.textContent = pillText;
    dom.stateflowPill.style.background = metaInfo.bg;
    dom.stateflowPill.style.color = metaInfo.color;
    dom.stateflowPill.style.borderColor = metaInfo.color;
    highlightURScriptLine(metaInfo.line);
  }

  function highlightURScriptLine(lineNum) {
    if (state.activeUrLine === lineNum) return;
    if (state.activeUrLine > 0) {
      urLineEls.get(state.activeUrLine)?.classList.remove('active-line');
    }
    state.activeUrLine = lineNum;
    const nextEl = urLineEls.get(lineNum);
    if (nextEl) {
      nextEl.classList.add('active-line');
      if (state.activeLeftTab === 'urscript' && state.leftOpen) {
        nextEl.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
      }
    }
  }

  function updateSafetyAndModeBadges() {
    dom.btnModeAuto.classList.toggle('active', state.mode === 'AUTO');
    dom.btnModeManual.classList.toggle('active', state.mode === 'MANUAL');

    dom.btnServo.textContent = state.servoOn ? 'SERVO ON' : 'SERVO OFF';
    dom.btnServo.classList.toggle('active', state.servoOn);
    dom.btnServo.classList.toggle('servo-off', !state.servoOn);

    document.body.classList.toggle('estop-active', state.estopActive);
    dom.btnEstop.classList.toggle('estop-active', state.estopActive);
    dom.badgeMode.classList.toggle('estop-active', state.estopActive);
    dom.badgeMode.classList.toggle('servo-off', !state.estopActive && !state.servoOn);

    if (state.estopActive) {
      dom.badgeMode.textContent = 'E-STOP';
      sceneCtrl.setTowerLamp('estop');
    } else if (!state.servoOn) {
      dom.badgeMode.textContent = 'SERVO OFF';
      sceneCtrl.setTowerLamp('idle');
    } else if (state.vacFaultTimer > 0 || state.ngDiversion) {
      dom.badgeMode.textContent = state.vacFaultTimer > 0 ? 'ALARM · ÁP SUẤT' : 'AUTO · LỖI NG';
      sceneCtrl.setTowerLamp('fault');
    } else if (state.mode === 'MANUAL') {
      dom.badgeMode.textContent = 'MANUAL · TEACH';
      sceneCtrl.setTowerLamp('manual');
    } else if (state.autoPlaying) {
      dom.badgeMode.textContent = 'AUTO · RUN';
      sceneCtrl.setTowerLamp('run');
    } else {
      dom.badgeMode.textContent = 'AUTO · PAUSE';
      sceneCtrl.setTowerLamp('idle');
    }

    dom.btnPlay.textContent = state.autoPlaying && state.mode === 'AUTO' ? 'Tạm dừng' : 'Phát';
  }

  function updatePlcIo({ partDetected, vacOn, vacOk, faultActive }) {
    const towerGreen = !state.estopActive && state.servoOn && state.mode === 'AUTO' && state.autoPlaying && !faultActive;
    const towerRed = state.estopActive || faultActive;
    const towerAmber = !state.estopActive && !towerRed && (state.mode === 'MANUAL' || !state.autoPlaying || !state.servoOn);

    setLed(dom.ioDiCam, state.estopActive ? 'off' : 'on');
    setLed(dom.ioDiPart, partDetected && !state.estopActive ? 'on' : 'off');
    setLed(dom.ioDiVacOk, state.vacFaultTimer > 0 ? 'err' : (vacOk && !state.estopActive ? 'on' : 'off'));
    setLed(dom.ioDiSafety, state.estopActive ? 'err' : 'on');

    setLed(dom.ioDoVac, vacOn && !state.estopActive ? 'on' : 'off');
    setLed(dom.ioDoGreen, towerGreen ? 'on' : 'off');
    setLed(dom.ioDoAmber, towerAmber ? 'on' : 'off');
    setLed(dom.ioDoRed, towerRed ? 'on' : 'off');
  }

  function updateKinematicsPanel(qRad, fk, force = false) {
    const now = performance.now();
    if (!force && (state.activeLeftTab !== 'kinematics' || !state.leftOpen)) return;
    if (!force && now - state.lastKinRenderMs < 50) return;
    state.lastKinRenderMs = now;

    for (let i = 0; i < 6; i++) {
      dhThetaCells[i].textContent = (qRad[i] * RAD2DEG).toFixed(1);
    }

    // Ma trận Float64Array theo cột -> lưới CSS 4x4 theo hàng
    const T = fk.tcpMat;
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        t06Cells[r * 4 + c].textContent = T[c * 4 + r].toFixed(3);
      }
    }

    const sing = computeJacobianAndSingularity(qRad);
    dom.singW.textContent = sing.w.toFixed(4);
    dom.singCond.textContent = sing.conditionNumber >= 9999 ? '>9999' : sing.conditionNumber.toFixed(2);
    dom.singDetail.textContent = sing.summary;

    dom.singBadge.classList.remove('sing-ok', 'sing-warn', 'sing-crit');
    if (sing.level === 'CRITICAL') {
      dom.singBadge.classList.add('sing-crit');
      dom.singBadge.textContent = 'NGUY HIỂM';
    } else if (sing.level === 'WARNING') {
      dom.singBadge.classList.add('sing-warn');
      dom.singBadge.textContent = 'CẢNH BÁO';
    } else {
      dom.singBadge.classList.add('sing-ok');
      dom.singBadge.textContent = 'AN TOÀN';
    }
  }

  function buildVisionPartsState(frameIdx, activePartIdx) {
    const parts = [];
    for (let p = 0; p < numParts; p++) {
      const off = p * 16;
      const pos = [partMatsBuf[off + 12], partMatsBuf[off + 13], partMatsBuf[off + 14]];
      const yawRad = Math.atan2(partMatsBuf[off + 1], partMatsBuf[off]);
      const isNg = state.ngParts.has(p);

      let inBin = false;
      if (state.mode === 'AUTO') {
        const cIdx = cycleOfPart[p];
        if (cIdx >= 0) {
          const cyc = cycles[cIdx];
          if (state.ngSettledMats.has(p) && frameIdx >= cyc.vacOnStart && state.ngDiversion?.partIdx !== p) {
            inBin = false;
          } else if (state.ngDiversion?.partIdx === p && state.ngDiversion.step >= 1) {
            inBin = false;
          } else if (!isNg && frameIdx >= cyc.transportStart) {
            inBin = false;
          } else {
            inBin = true;
          }
        }
      } else {
        inBin = pos[0] >= 0.25 && pos[0] <= 0.71 && pos[1] >= -0.32 && pos[1] <= 0.32 && pos[2] < 0.05 && !state.ngSettledMats.has(p);
      }

      parts.push({
        idx: p,
        name: simData.partNames?.[p] || 'Ishape',
        label: simData.partLabels?.[p] || 'Phôi',
        pos,
        yawRad,
        inBin,
        isTarget: activePartIdx === p,
        isNg,
        conf: PART_CONFIDENCES[p % PART_CONFIDENCES.length]
      });
    }
    return parts;
  }

  function updateVisionPanel(frameIdx, activePartIdx, force = false) {
    const pulseActive = performance.now() <= state.scanPulseEndMs;
    if (!force && !pulseActive && (state.activeRightTab !== 'vision' || !state.rightOpen)) return;

    const parts = buildVisionPartsState(frameIdx, activePartIdx);
    const cIdx = state.mode === 'AUTO' ? Math.max(0, frameCycleIdx[frameIdx]) : 0;
    const scanTimeMs = 28 + ((cIdx * 3 + Math.floor(frameIdx / 30)) % 7);

    visionMonitor.render({
      parts,
      activePartIdx,
      scanTimeMs,
      robotZ: simData.robotZ || 0.625001
    });

    const inBinCount = parts.filter((pt) => pt.inBin).length;
    const tgt = activePartIdx >= 0 ? parts[activePartIdx] : parts.find((pt) => pt.inBin);

    if (tgt && tgt.inBin) {
      const yawDeg = (tgt.yawRad * RAD2DEG).toFixed(1);
      const confPct = (tgt.conf * 100).toFixed(1);
      const tag = tgt.isNg ? '<span style="color:#f87171;">[LỖI NG]</span>' : `<span style="color:#38bdf8;">[${confPct}%]</span>`;
      dom.visionTelemetry.innerHTML =
        `Phát hiện: <b>${inBinCount}/${numParts}</b> phôi · Mục tiêu: <b>#${tgt.idx + 1} ${tgt.label}</b> ${tag}<br>` +
        `6-DoF: X=${tgt.pos[0].toFixed(3)}m · Y=${tgt.pos[1].toFixed(3)}m · Z=${tgt.pos[2].toFixed(3)}m · Yaw=${yawDeg}° · ${scanTimeMs}ms`;
    } else if (inBinCount === 0) {
      dom.visionTelemetry.textContent = `Thùng trống (0/${numParts}) · Tất cả phôi đã gắp · Xử lý ${scanTimeMs}ms`;
    } else {
      dom.visionTelemetry.textContent = `Đang giám sát ${inBinCount}/${numParts} phôi trong thùng · Mask R-CNN 6-DoF (${scanTimeMs}ms)`;
    }

    // Cập nhật 8 thẻ trạng thái phôi trong kho
    for (let p = 0; p < numParts; p++) {
      const { pill, statusSpan } = partPillEls[p];
      pill.classList.remove('part-bin', 'part-picking', 'part-ok', 'part-ng');

      const c = cycleOfPart[p];
      const isNg = state.ngParts.has(p);
      const isSettledNg = state.ngSettledMats.has(p) && (state.mode === 'MANUAL' || (c >= 0 && frameIdx >= cycles[c].vacOnStart && state.ngDiversion?.partIdx !== p));
      const isPicking = activePartIdx === p && (state.ngDiversion?.partIdx === p || (c >= 0 && frameIdx >= cycles[c].approachStart && frameIdx < cycles[c].vacOffStart));
      const isPlacedOk = !isNg && state.mode === 'AUTO' && c >= 0 && frameIdx >= cycles[c].vacOffStart;

      if (isSettledNg || (isNg && isPicking)) {
        pill.classList.add('part-ng');
        statusSpan.textContent = isPicking ? 'Loại NG' : 'Khay NG';
      } else if (isPicking) {
        pill.classList.add('part-picking');
        statusSpan.textContent = 'Đang gắp';
      } else if (isPlacedOk) {
        pill.classList.add('part-ok');
        statusSpan.textContent = 'OK';
      } else {
        pill.classList.add('part-bin');
        statusSpan.textContent = 'Thùng';
      }
    }
  }

  function updateChartsPanel(qDegHistory, qdRadS, tcpPos, tcpSpeedMS, vacDutyPct, force = false) {
    const now = performance.now();
    if (!force && (state.activeRightTab !== 'charts' || !state.rightOpen)) return;
    if (!force && now - state.lastChartRenderMs < 33) return;
    state.lastChartRenderMs = now;

    telemetryCharts.renderJointHistory(qDegHistory, MAX_CHART_HISTORY);
    telemetryCharts.renderVelocityBars(qdRadS, tcpSpeedMS, metrics.velLimitRadS);

    let maxV = 0;
    for (let i = 0; i < 6; i++) maxV = Math.max(maxV, Math.abs(qdRadS[i] || 0));

    dom.kpiTcpPos.textContent = `${tcpPos[0].toFixed(3)}, ${tcpPos[1].toFixed(3)}, ${tcpPos[2].toFixed(3)}`;
    dom.kpiTcpSpeed.textContent = `${tcpSpeedMS.toFixed(2)} m/s`;
    dom.kpiMaxVel.textContent = `${maxV.toFixed(2)} rad/s`;
    dom.kpiVacDuty.textContent = `${vacDutyPct.toFixed(1)}%`;
  }

  function updateScadaCounters(frameIdx) {
    let picked = 0;
    let ng = 0;
    for (let i = 0; i < cycles.length; i++) {
      const cyc = cycles[i];
      if (frameIdx >= cyc.vacOffStart) {
        picked++;
        if (state.ngSettledMats.has(cyc.partIdx)) ng++;
      }
    }
    if (state.ngDiversion && state.ngDiversion.settled) {
      picked = Math.max(picked, (state.ngDiversion.cycleIdx + 1));
      ng = Math.max(ng, state.ngSettledMats.size);
    }
    const ok = Math.max(0, picked - ng);
    const oeePct = picked === 0 ? 100 : Math.round((ok / picked) * 100);

    dom.scadaPicked.textContent = `${picked} / ${cycles.length}`;
    dom.scadaOk.textContent = String(ok);
    dom.scadaNg.textContent = String(ng);
    dom.badgeOee.textContent = `OEE ${oeePct}%`;

    const cIdx = frameCycleIdx[frameIdx];
    const dispCycle = cIdx >= 0 ? cIdx + 1 : 0;
    dom.badgeCycle.textContent = `Chu kỳ ${dispCycle}/${cycles.length}`;
  }

  function syncSlidersFromQ(qRad) {
    for (let i = 0; i < 6; i++) {
      const deg = qRad[i] * RAD2DEG;
      dom.sliders[i].value = deg.toFixed(1);
      dom.sliderVals[i].textContent = `${deg.toFixed(1)}°`;
    }
  }

  function syncIkInputsFromFk(fk) {
    const activeEl = document.activeElement;
    const isTypingIk = activeEl && activeEl.closest && activeEl.closest('.ik-grid');
    if (isTypingIk) return;
    dom.ikX.value = fk.tcpPos[0].toFixed(3);
    dom.ikY.value = fk.tcpPos[1].toFixed(3);
    dom.ikZ.value = fk.tcpPos[2].toFixed(3);
    dom.ikRx.value = fk.tcpRpyDeg[0].toFixed(1);
    dom.ikRy.value = fk.tcpRpyDeg[1].toFixed(1);
    dom.ikRz.value = fk.tcpRpyDeg[2].toFixed(1);
  }

  function getAutoChartHistory(frameIdx) {
    const start = Math.max(0, frameIdx - MAX_CHART_HISTORY + 1);
    const hist = [];
    for (let i = start; i <= frameIdx; i++) {
      const q = Q[i];
      hist.push([
        q[0] * RAD2DEG,
        q[1] * RAD2DEG,
        q[2] * RAD2DEG,
        q[3] * RAD2DEG,
        q[4] * RAD2DEG,
        q[5] * RAD2DEG
      ]);
    }
    return hist;
  }

  // --- 5. Đặt lại lỗi theo lô & Bộ tạo quỹ đạo loại phôi NG ---

  function resetLotFaultOverlays() {
    state.ngParts.clear();
    state.ngSettledMats.clear();
    state.ngDiversion = null;
    for (let p = 0; p < numParts; p++) {
      sceneCtrl.setPartHighlight(p, false);
    }
  }

  function buildNgDiversionTrajectory(partIdx, cycleIdx, fromQ, startPartMat) {
    const fk0 = computeFK(fromQ);
    const tcp0 = fk0.tcpPos;
    const T_rel = mulMat4(invertRigidMat4(fk0.tcpMat), startPartMat);

    const ngCountBefore = state.ngSettledMats.size;
    const ngSlot = sceneCtrl.getNgTrayDropPos(ngCountBefore);

    const liftZ = Math.min(0.32, Math.max(0.14, tcp0[2] + 0.14));
    const solLift = solveIK([tcp0[0], tcp0[1], liftZ], fk0.tcpRpyDeg, fromQ);
    const qLift = solLift.converged ? solLift.q : fromQ.slice();

    const solAbove = solveIK([ngSlot[0], ngSlot[1], 0.14], [0, 180, 0], qLift);
    const qAbove = solAbove.converged ? solAbove.q : qLift.slice();

    const solDrop = solveIK([ngSlot[0], ngSlot[1], ngSlot[2] + 0.04], [0, 180, 0], qAbove);
    const qDrop = solDrop.converged ? solDrop.q : qAbove.slice();

    const seg1 = interpolateJoints(fromQ, qLift, 36);
    const seg2 = interpolateJoints(qLift, qAbove, 45);
    const seg3 = interpolateJoints(qAbove, qDrop, 36);
    const seg4Pause = new Array(8).fill(qDrop); // dừng nhẹ tại điểm nhả chân không
    const seg5 = interpolateJoints(qDrop, qAbove, 35);
    const seg6 = interpolateJoints(qAbove, HOME_Q, 42);

    const steps = [];
    seg1.forEach((q) => steps.push({ q, vac: true, phase: 'ngReject', step: 1 }));
    seg2.forEach((q) => steps.push({ q, vac: true, phase: 'ngReject', step: 2 }));
    seg3.forEach((q) => steps.push({ q, vac: true, phase: 'ngReject', step: 3 }));
    seg4Pause.forEach((q, idx) => steps.push({ q, vac: false, phase: 'vacOff', step: 4, releaseFirst: idx === 0 }));
    seg5.forEach((q) => steps.push({ q, vac: false, phase: 'retHome', step: 5 }));
    seg6.forEach((q) => steps.push({ q, vac: false, phase: 'retHome', step: 5 }));

    state.qHistoryDeg = getAutoChartHistory(state.frame);

    return {
      partIdx,
      cycleIdx,
      ngSlot,
      settledMat: makeFlatPoseMat4(ngSlot),
      T_rel,
      steps,
      idx: 0,
      idxFloat: 0,
      step: 1,
      settled: false,
      prevTcp: tcp0.slice(),
      prevQ: fromQ.slice()
    };
  }

  function triggerNgFaultOnCycle(partIdx, cycleIdx, frameIdx, startDiversionImmediately) {
    state.armNgNext = false;
    state.ngParts.add(partIdx);
    sceneCtrl.setPartHighlight(partIdx, true);
    state.scanPulseEndMs = performance.now() + 650;
    visionMonitor.triggerScanPulse();

    const label = simData.partLabels?.[partIdx] || `Phôi #${partIdx + 1}`;
    dom.faultStatusText.textContent = `PHÁT HIỆN NG: #${partIdx + 1} ${label} — Chuyển hướng vào khay Đỏ!`;
    appendEventLog(`Cảnh báo Vision: Phôi #${partIdx + 1} (${label}) lỗi bề mặt/NG — Đang kích hoạt phân loại khay NG!`, 'err');

    if (startDiversionImmediately) {
      const m0 = simData.partMats[frameIdx].slice(partIdx * 16, partIdx * 16 + 16);
      state.ngDiversion = buildNgDiversionTrajectory(partIdx, cycleIdx, Q[frameIdx], m0);
      updateSafetyAndModeBadges();
    }
  }

  // --- 6. Áp dụng khung hình chế độ AUTO ---

  function composePartMatsForFrame(frameIdx) {
    partMatsBuf.set(simData.partMats[frameIdx]);
    for (const [pIdx, settledMat] of state.ngSettledMats.entries()) {
      const cIdx = cycleOfPart[pIdx];
      if (cIdx >= 0 && frameIdx >= cycles[cIdx].vacOnStart) {
        partMatsBuf.set(settledMat, pIdx * 16);
      }
    }
    return partMatsBuf;
  }

  function applyAutoFrame(frameIdx, prevFrameIdx = frameIdx) {
    const f = clamp(Math.floor(frameIdx), 0, totalFrames - 1);
    state.frame = f;
    state.frameFloat = f;

    const phase = framePhase[f];
    const cIdx = frameCycleIdx[f];
    const cyc = cIdx >= 0 ? cycles[cIdx] : null;
    const activePartIdx = cyc && phase !== 'home' && phase !== 'retHome' && phase !== 'complete' ? cyc.partIdx : -1;

    // Kích hoạt xung quét Vision một lần khi bước vào pha detect hoặc approach của chu kỳ mới
    if (f !== prevFrameIdx && (phase === 'detect' || phase === 'approach') && framePhase[prevFrameIdx] !== phase) {
      state.scanPulseEndMs = performance.now() + 650;
      visionMonitor.triggerScanPulse();
    }

    // Tự động kích hoạt lỗi NG ở pha tiếp cận hoặc hút chân không nếu đã gài bẫy
    if (state.armNgNext && cyc) {
      if (phase === 'approach' && !state.ngParts.has(cyc.partIdx)) {
        triggerNgFaultOnCycle(cyc.partIdx, cIdx, f, false);
      } else if ((phase === 'vacOn' || phase === 'transport') && !state.ngParts.has(cyc.partIdx)) {
        triggerNgFaultOnCycle(cyc.partIdx, cIdx, f, true);
      }
    }

    // Nếu phôi của chu kỳ hiện tại đã bị đánh dấu NG lúc tiếp cận, chuyển hướng ngay khi Vacuum ON hút giữ phôi
    if (
      cyc &&
      !state.ngDiversion &&
      state.ngParts.has(cyc.partIdx) &&
      !state.ngSettledMats.has(cyc.partIdx) &&
      (phase === 'vacOn' || phase === 'transport')
    ) {
      const m0 = simData.partMats[f].slice(cyc.partIdx * 16, cyc.partIdx * 16 + 16);
      state.ngDiversion = buildNgDiversionTrajectory(cyc.partIdx, cIdx, Q[f], m0);
      updateSafetyAndModeBadges();
    }

    // Cập nhật ma trận robot & các phôi trên cảnh 3D
    const q = Q[f];
    const fk = computeFK(q);
    const vacOn = Boolean(simData.vacuum[f]);
    const tcpPos = simData.tcpPos[f] || fk.tcpPos;

    state.currentQ = q.slice();
    state.currentQd = QD[f];
    state.currentTcpPos = tcpPos;
    state.currentTcpMat = fk.tcpMat;
    state.currentTcpSpeed = tcpSpeed[f];
    state.currentVac = vacOn;

    composePartMatsForFrame(f);
    sceneCtrl.applyLinkMatrices(simData.linkMats[f]);
    sceneCtrl.applyPartMatrices(partMatsBuf);
    sceneCtrl.setTcpState(tcpPos, fk.tcpMat, vacOn, state.vacFaultTimer > 0);
    sceneCtrl.setTrailFromHistory(simData.tcpPos, f, 140);

    // Stateflow, Trạng thái & Nhật ký sự kiện (chỉ ghi khi chuyển pha/chu kỳ)
    const displayPhase = state.estopActive ? 'estop' : state.vacFaultTimer > 0 ? 'vacFault' : phase;
    setStateflowStyle(displayPhase);

    const statusStr = (phase === 'complete' && state.ngSettledMats.size > 0)
      ? `Hoàn thành lô: ${Math.max(0, cycles.length - state.ngSettledMats.size)}/${cycles.length} phôi OK, ${state.ngSettledMats.size} phôi NG trong khay Đỏ.`
      : formatStatusVi(simData.status[f]);
    dom.statusText.textContent = statusStr;

    const transitionKey = `${cIdx}:${phase}`;
    if (transitionKey !== state.lastLoggedKey && f !== prevFrameIdx) {
      state.lastLoggedKey = transitionKey;
      if (phase === 'approach' && cyc) {
        appendEventLog(`Chu kỳ ${cyc.cycleNum}/${cycles.length}: Tiếp cận #${cyc.partIdx + 1} ${cyc.partLabel} (CHOMP)`);
      } else if (phase === 'vacOn' && cyc) {
        appendEventLog(`EPick DO_0 = ON · Đã hút phôi #${cyc.partIdx + 1} ${cyc.partLabel}`, 'ok');
      } else if (phase === 'vacOff' && cyc) {
        appendEventLog(`Đã đặt OK #${cyc.partIdx + 1} ${cyc.partLabel} lên Bàn 1`, 'ok');
      } else if (phase === 'complete') {
        const ngCount = state.ngSettledMats.size;
        const okCount = Math.max(0, cycles.length - ngCount);
        if (ngCount > 0) {
          appendEventLog(`Hoàn thành lô ${cycles.length} phôi PVC: ${okCount} OK, ${ngCount} NG!`, 'warn');
        } else {
          appendEventLog(`Hoàn thành lô 8/8 phôi PVC!`, 'ok');
        }
      }
    }

    // Thanh tiến trình phía dưới
    dom.scrubber.value = String(f);
    dom.timeCurr.textContent = formatSec(f * dt);
    dom.frameCounter.textContent = `${f + 1} / ${totalFrames}`;

    // Cập nhật các bảng giám sát bên cạnh
    const vacDutyPct = ((cumVacFrames[f] / (f + 1)) * 100);
    const activeNgFault = activePartIdx >= 0 && state.ngParts.has(activePartIdx);
    updatePlcIo({
      partDetected: activePartIdx >= 0 || phase === 'detect',
      vacOn,
      vacOk: vacOn,
      faultActive: state.vacFaultTimer > 0 || Boolean(state.ngDiversion) || activeNgFault
    });
    updateScadaCounters(f);
    updateKinematicsPanel(q, fk);
    updateVisionPanel(f, activePartIdx);

    const qHistDeg = (state.activeRightTab === 'charts' && state.rightOpen) ? getAutoChartHistory(f) : null;
    if (qHistDeg) {
      updateChartsPanel(qHistDeg, QD[f], tcpPos, tcpSpeed[f], vacDutyPct);
    }
  }

  function stepNgDiversion(dtSec) {
    const div = state.ngDiversion;
    if (!div) return;

    div.idxFloat += dtSec * fps * SPEED_OPTIONS[state.speedIdx];
    const nextIdx = Math.min(div.steps.length - 1, Math.floor(div.idxFloat));
    if (nextIdx <= div.idx) return;
    const frameAdvance = nextIdx - div.idx;
    div.idx = nextIdx;
    const stepObj = div.steps[div.idx];
    div.step = stepObj.step;

    const fk = computeFK(stepObj.q);
    const qd = new Array(6);
    const stepDt = frameAdvance * dt;
    for (let j = 0; j < 6; j++) qd[j] = (stepObj.q[j] - div.prevQ[j]) / stepDt;
    const spd = Math.hypot(
      fk.tcpPos[0] - div.prevTcp[0],
      fk.tcpPos[1] - div.prevTcp[1],
      fk.tcpPos[2] - div.prevTcp[2]
    ) / stepDt;

    div.prevQ = stepObj.q.slice();
    div.prevTcp = fk.tcpPos.slice();

    // Cập nhật phôi NG đang được gắp hoặc đặt yên vào trong Khay NG Đỏ
    partMatsBuf.set(simData.partMats[state.frame]);
    for (const [pIdx, settledMat] of state.ngSettledMats.entries()) {
      partMatsBuf.set(settledMat, pIdx * 16);
    }

    if (stepObj.vac) {
      const carriedMat = mulMat4(fk.tcpMat, div.T_rel);
      partMatsBuf.set(carriedMat, div.partIdx * 16);
    } else {
      if (!div.settled) {
        div.settled = true;
        state.ngSettledMats.set(div.partIdx, div.settledMat);
        const label = simData.partLabels?.[div.partIdx] || `Phôi #${div.partIdx + 1}`;
        appendEventLog(`Đã loại bỏ phôi NG #${div.partIdx + 1} (${label}) vào Khay NG Đỏ!`, 'warn');
        dom.faultStatusText.textContent = `Đã loại #${div.partIdx + 1} (${label}) vào Khay NG · Đang về Home...`;
      }
      partMatsBuf.set(div.settledMat, div.partIdx * 16);
    }

    state.currentQ = stepObj.q.slice();
    state.currentQd = qd;
    state.currentTcpPos = fk.tcpPos;
    state.currentTcpMat = fk.tcpMat;
    state.currentTcpSpeed = spd;
    state.currentVac = stepObj.vac;

    sceneCtrl.applyLinkMatrices(fk.visualMats);
    sceneCtrl.applyPartMatrices(partMatsBuf);
    sceneCtrl.setTcpState(fk.tcpPos, fk.tcpMat, stepObj.vac, false);
    sceneCtrl.pushTrailPoint(fk.tcpPos);

    setStateflowStyle(stepObj.phase);
    const label = simData.partLabels?.[div.partIdx] || 'Phôi';
    dom.statusText.textContent = stepObj.vac
      ? `Loại phôi NG: Đang chuyển #${div.partIdx + 1} ${label} sang Khay NG Đỏ...`
      : `Loại phôi NG: Đã thả phôi NG vào Khay Đỏ — Đang hồi về Home...`;

    updatePlcIo({
      partDetected: true,
      vacOn: stepObj.vac,
      vacOk: stepObj.vac,
      faultActive: true
    });
    updateScadaCounters(state.frame);
    updateKinematicsPanel(stepObj.q, fk);
    updateVisionPanel(state.frame, div.partIdx);

    state.qHistoryDeg.push(stepObj.q.map((v) => v * RAD2DEG));
    if (state.qHistoryDeg.length > MAX_CHART_HISTORY) state.qHistoryDeg.shift();
    updateChartsPanel(state.qHistoryDeg, qd, fk.tcpPos, spd, 50.0);

    if (div.idx >= div.steps.length - 1) {
      const nextCycleIdx = div.cycleIdx + 1;
      state.ngDiversion = null;
      dom.faultStatusText.textContent = `Hệ thống bình thường · Đã cách ly ${state.ngSettledMats.size} phôi NG.`;

      let nextFrame = totalFrames - 1;
      if (nextCycleIdx < cycles.length) {
        nextFrame = cycles[nextCycleIdx].approachStart;
      } else {
        const compIdx = framePhase.indexOf('complete');
        nextFrame = compIdx >= 0 ? compIdx : totalFrames - 1;
      }
      state.lastLoggedKey = '';
      applyAutoFrame(nextFrame, Math.max(0, nextFrame - 1));
      updateSafetyAndModeBadges();
    }
  }

  // --- 7. Thực thi chế độ MANUAL / TEACH ---

  function applyManualPose(qRad, pushTrail = true, qdOverride = null, tcpSpeedOverride = null) {
    const q = new Array(6);
    for (let i = 0; i < 6; i++) {
      const lim = DH_TABLE[i].limitDeg;
      q[i] = clamp(qRad[i], lim[0] * DEG2RAD, lim[1] * DEG2RAD);
    }

    const fk = computeFK(q);
    const qd = qdOverride || q.map((val, i) => (val - state.lastManualQ[i]) / dt);
    const spd = tcpSpeedOverride ?? (
      Math.hypot(
        fk.tcpPos[0] - state.lastManualTcp[0],
        fk.tcpPos[1] - state.lastManualTcp[1],
        fk.tcpPos[2] - state.lastManualTcp[2]
      ) / dt
    );

    state.qManual = q;
    state.lastManualQ = q.slice();
    state.lastManualTcp = fk.tcpPos.slice();
    state.currentQ = q.slice();
    state.currentQd = qd;
    state.currentTcpPos = fk.tcpPos;
    state.currentTcpMat = fk.tcpMat;
    state.currentTcpSpeed = spd;
    state.currentVac = state.manualVac;

    sceneCtrl.applyLinkMatrices(fk.visualMats);
    sceneCtrl.setTcpState(fk.tcpPos, fk.tcpMat, state.manualVac, state.vacFaultTimer > 0);
    if (pushTrail) sceneCtrl.pushTrailPoint(fk.tcpPos);

    syncSlidersFromQ(q);
    syncIkInputsFromFk(fk);

    state.qHistoryDeg.push(q.map((v) => v * RAD2DEG));
    if (state.qHistoryDeg.length > MAX_CHART_HISTORY) state.qHistoryDeg.shift();

    updateKinematicsPanel(q, fk);
    updatePlcIo({
      partDetected: false,
      vacOn: state.manualVac,
      vacOk: state.manualVac,
      faultActive: state.vacFaultTimer > 0
    });
    updateChartsPanel(state.qHistoryDeg, qd, fk.tcpPos, spd, state.manualVac ? 100 : 0);
    updateVisionPanel(state.frame, -1);
  }

  function switchToManual(seedFromCurrent = true) {
    if (state.mode === 'MANUAL') return;
    state.mode = 'MANUAL';
    state.autoPlaying = false;
    state.ngDiversion = null;
    state.manualAnim = null;
    state.teachQueue = null;

    if (seedFromCurrent) {
      state.qManual = state.currentQ.slice();
      state.manualVac = state.currentVac;
    }

    state.lastManualQ = state.qManual.slice();
    const fk = computeFK(state.qManual);
    state.lastManualTcp = fk.tcpPos.slice();
    state.qHistoryDeg = getAutoChartHistory(state.frame);

    dom.btnManualVac.classList.toggle('active', state.manualVac);
    dom.btnManualVac.textContent = state.manualVac
      ? 'Hút chân không EPick: BẬT'
      : 'Hút chân không EPick: TẮT';

    if (state.activeLeftTab === 'urscript') {
      selectLeftTab('jog');
    }

    setStateflowStyle(state.estopActive ? 'estop' : 'manual');
    dom.statusText.textContent = 'Chế độ MANUAL (Teach Pendant): Kéo thanh trượt khớp, giải IK hoặc dạy điểm.';
    dom.ikResultMsg.textContent = 'Chế độ MANUAL · Nhập tọa độ TCP và bấm Giải IK.';
    applyManualPose(state.qManual, false, new Array(6).fill(0), 0);
    updateSafetyAndModeBadges();
    appendEventLog('Chuyển sang chế độ MANUAL / TEACH.');
  }

  function switchToAuto(startPlaying = true) {
    if (state.mode === 'AUTO') return;
    state.mode = 'AUTO';
    state.manualAnim = null;
    state.teachQueue = null;
    state.autoPlaying = Boolean(startPlaying && state.servoOn && !state.estopActive);

    if (state.activeLeftTab === 'jog') {
      selectLeftTab('urscript');
    }

    applyAutoFrame(state.frame, state.frame);
    updateSafetyAndModeBadges();
    appendEventLog('Chuyển về chế độ AUTO (Quỹ đạo MATLAB CHOMP + TOPP-RA).');
  }

  function ensureReadyToMove(actionDesc) {
    if (state.estopActive) {
      appendEventLog(`Bị chặn (${actionDesc}): E-STOP đang kích hoạt!`, 'err');
      dom.statusText.textContent = 'E-STOP đang kích hoạt — Nhả nút E-STOP và bật SERVO ON để vận hành.';
      return false;
    }
    if (!state.servoOn) {
      appendEventLog(`Bị chặn (${actionDesc}): Nguồn SERVO đang TẮT!`, 'warn');
      dom.statusText.textContent = 'SERVO OFF — Nhấn SERVO ON trên thanh trên để cấp nguồn.';
      return false;
    }
    return true;
  }

  function startManualTrajectory(qTarget, stepsCount = 42, statusMsg = '', vacOnEnd = null, onDone = null) {
    const traj = interpolateJoints(state.qManual, qTarget, stepsCount);
    if (traj.length === 0) return;
    state.teachQueue = null;
    state.manualAnim = {
      traj,
      idx: 0,
      idxFloat: 0,
      vacOnEnd,
      statusMsg,
      onDone
    };
    if (statusMsg) dom.statusText.textContent = statusMsg;
  }

  function stepManualAnimations(dtSec) {
    if (state.manualAnim) {
      const anim = state.manualAnim;
      anim.idxFloat += dtSec * fps * 1.15;
      const nextIdx = Math.min(anim.traj.length - 1, Math.floor(anim.idxFloat));
      if (nextIdx <= anim.idx) return;
      const prevQ = anim.traj[Math.max(0, anim.idx)];
      const currQ = anim.traj[nextIdx];
      const stepDt = Math.max(dt, (nextIdx - anim.idx) * dt);
      const qd = currQ.map((v, i) => (v - prevQ[i]) / stepDt);

      anim.idx = nextIdx;
      applyManualPose(currQ, true, qd);

      if (anim.idx >= anim.traj.length - 1) {
        if (anim.vacOnEnd !== null) {
          state.manualVac = Boolean(anim.vacOnEnd);
          dom.btnManualVac.classList.toggle('active', state.manualVac);
          dom.btnManualVac.textContent = state.manualVac
            ? 'Hút chân không EPick: BẬT'
            : 'Hút chân không EPick: TẮT';
          sceneCtrl.setTcpState(state.currentTcpPos, state.currentTcpMat, state.manualVac, false);
        }
        const cb = anim.onDone;
        state.manualAnim = null;
        if (typeof cb === 'function') cb();
      }
      return;
    }

    if (state.teachQueue) {
      const tq = state.teachQueue;
      tq.idxFloat += dtSec * fps * 1.15;
      const nextIdx = Math.min(tq.steps.length - 1, Math.floor(tq.idxFloat));
      if (nextIdx <= tq.idx) return;
      const prevStep = tq.steps[Math.max(0, tq.idx)];
      const stepObj = tq.steps[nextIdx];
      const stepDt = Math.max(dt, (nextIdx - tq.idx) * dt);
      const qd = stepObj.q.map((v, i) => (v - prevStep.q[i]) / stepDt);

      let latestVac;
      for (let k = tq.idx + 1; k <= nextIdx; k++) {
        if (tq.steps[k].vac !== undefined) {
          latestVac = tq.steps[k].vac;
        }
      }

      tq.idx = nextIdx;
      if (latestVac !== undefined && latestVac !== state.manualVac) {
        state.manualVac = latestVac;
        dom.btnManualVac.classList.toggle('active', state.manualVac);
        dom.btnManualVac.textContent = state.manualVac
          ? 'Hút chân không EPick: BẬT'
          : 'Hút chân không EPick: TẮT';
      }

      applyManualPose(stepObj.q, true, qd);
      if (stepObj.label) {
        dom.statusText.textContent = `Chạy điểm dạy: Đang di chuyển tới ${stepObj.label}...`;
      }

      if (tq.idx >= tq.steps.length - 1) {
        state.teachQueue = null;
        dom.statusText.textContent = 'Chạy điểm dạy: Đã hoàn tất chương trình điểm dạy!';
        appendEventLog('Hoàn tất chạy chương trình điểm dạy Teach Waypoints.', 'ok');
      }
    }
  }

  // --- 8. Tiện ích giao diện Điểm dạy (Teach Waypoints) ---

  function refreshTeachUi(updateScriptBox = true) {
    dom.waypointList.innerHTML = '';
    if (state.waypoints.length === 0) {
      const hint = document.createElement('div');
      hint.className = 'empty-hint';
      hint.textContent = 'Chưa có điểm dạy nào. Chuyển sang MANUAL, Jog khớp và nhấn "+ Ghi điểm".';
      dom.waypointList.appendChild(hint);
    } else {
      state.waypoints.forEach((wp, idx) => {
        const row = document.createElement('div');
        row.className = 'wp-item';

        const info = document.createElement('span');
        const qDegStr = wp.q.slice(0, 3).map((r) => `${(r * RAD2DEG).toFixed(0)}°`).join(', ');
        info.textContent = `${wp.name} · [${qDegStr}, ...] · ${wp.vac ? 'VAC ON' : 'VAC OFF'}`;

        const actions = document.createElement('div');
        actions.className = 'wp-item-actions';

        const btnGo = document.createElement('button');
        btnGo.type = 'button';
        btnGo.className = 'wp-mini-btn';
        btnGo.textContent = 'Tới';
        btnGo.addEventListener('click', () => {
          if (!ensureReadyToMove(`Tới ${wp.name}`)) return;
          switchToManual(true);
          startManualTrajectory(wp.q, 38, `Di chuyển tới điểm dạy ${wp.name}...`, wp.vac);
        });

        const btnDel = document.createElement('button');
        btnDel.type = 'button';
        btnDel.className = 'wp-mini-btn';
        btnDel.textContent = 'Xóa';
        btnDel.addEventListener('click', () => {
          state.waypoints.splice(idx, 1);
          refreshTeachUi(true);
        });

        actions.appendChild(btnGo);
        actions.appendChild(btnDel);
        row.appendChild(info);
        row.appendChild(actions);
        dom.waypointList.appendChild(row);
      });
    }

    if (updateScriptBox) {
      dom.teachUrscriptBox.value = state.waypoints.length > 0
        ? generateURScript(state.waypoints, 'ur5e_teach_program')
        : '';
    }
  }

  // --- 9. Điều hướng Tab & Ngăn kéo ---

  function selectLeftTab(tabKey) {
    state.activeLeftTab = tabKey;
    dom.leftTabBtns.forEach((b) => b.classList.toggle('active', b.dataset.leftTab === tabKey));
    Object.entries(dom.leftPanes).forEach(([k, pane]) => pane.classList.toggle('active', k === tabKey));
    const leftBody = dom.panelLeft.querySelector('.panel-body');
    if (leftBody) leftBody.scrollTop = 0;

    if (tabKey === 'kinematics') {
      const q = state.mode === 'MANUAL' ? state.qManual : state.currentQ;
      updateKinematicsPanel(q, computeFK(q), true);
    } else if (tabKey === 'urscript' && state.activeUrLine > 0) {
      urLineEls.get(state.activeUrLine)?.scrollIntoView({ block: 'nearest' });
    }
  }

  function selectRightTab(tabKey) {
    state.activeRightTab = tabKey;
    dom.rightTabBtns.forEach((b) => b.classList.toggle('active', b.dataset.rightTab === tabKey));
    Object.entries(dom.rightPanes).forEach(([k, pane]) => pane.classList.toggle('active', k === tabKey));
    const rightBody = dom.panelRight.querySelector('.panel-body');
    if (rightBody) rightBody.scrollTop = 0;

    if (tabKey === 'vision') {
      const cIdx = state.mode === 'AUTO' ? frameCycleIdx[state.frame] : -1;
      const activePartIdx = state.ngDiversion ? state.ngDiversion.partIdx : (cIdx >= 0 ? cycles[cIdx].partIdx : -1);
      updateVisionPanel(state.frame, activePartIdx, true);
    } else if (tabKey === 'charts') {
      const hist = state.mode === 'MANUAL' ? state.qHistoryDeg : getAutoChartHistory(state.frame);
      const duty = state.mode === 'MANUAL'
        ? (state.manualVac ? 100 : 0)
        : (cumVacFrames[state.frame] / (state.frame + 1)) * 100;
      updateChartsPanel(hist, state.currentQd, state.currentTcpPos, state.currentTcpSpeed, duty, true);
    }
  }

  // --- 10. Bộ lắng nghe sự kiện ---

  dom.leftTabBtns.forEach((btn) => {
    btn.addEventListener('click', () => selectLeftTab(btn.dataset.leftTab));
  });
  dom.rightTabBtns.forEach((btn) => {
    btn.addEventListener('click', () => selectRightTab(btn.dataset.rightTab));
  });

  // Chế độ & An toàn trên thanh tiêu đề
  dom.btnModeAuto.addEventListener('click', () => switchToAuto(true));
  dom.btnModeManual.addEventListener('click', () => switchToManual(true));

  dom.btnServo.addEventListener('click', () => {
    if (state.estopActive) {
      appendEventLog('Không thể bật SERVO khi đang E-STOP! Nhấn lại nút E-STOP để nhả khóa.', 'err');
      return;
    }
    state.servoOn = !state.servoOn;
    if (!state.servoOn) {
      state.autoPlaying = false;
      state.manualAnim = null;
      state.teachQueue = null;
      dom.statusText.textContent = 'SERVO OFF — Động cơ đã ngắt nguồn an toàn.';
      appendEventLog('SERVO OFF: Ngắt nguồn bộ điều khiển UR5e.', 'warn');
    } else {
      dom.statusText.textContent = state.mode === 'AUTO'
        ? 'SERVO ON — Sẵn sàng chạy quỹ đạo AUTO.'
        : 'SERVO ON — Sẵn sàng điều khiển MANUAL / TEACH.';
      appendEventLog('SERVO ON: Đã cấp nguồn động cơ UR5e.', 'ok');
    }
    updateSafetyAndModeBadges();
    updatePlcIo({
      partDetected: false,
      vacOn: state.currentVac,
      vacOk: state.currentVac,
      faultActive: state.vacFaultTimer > 0
    });
  });

  dom.btnEstop.addEventListener('click', () => {
    state.estopActive = !state.estopActive;
    if (state.estopActive) {
      state.autoPlaying = false;
      state.manualAnim = null;
      state.teachQueue = null;
      state.ngDiversion = null;
      state.vacFaultTimer = 0;
      state.servoOn = false;
      state.manualVac = false;
      state.currentVac = false;

      dom.btnManualVac.classList.remove('active');
      dom.btnManualVac.textContent = 'Hút chân không EPick: TẮT';
      sceneCtrl.setTcpState(state.currentTcpPos, state.currentTcpMat, false, false);
      setStateflowStyle('estop');
      dom.statusText.textContent = 'DỪNG KHẨN CẤP (E-STOP)! Toàn bộ chuyển động và giác hút đã ngắt.';
      dom.faultStatusText.textContent = 'E-STOP KÍCH HOẠT · Nhả E-STOP rồi nhấn SERVO ON để phục hồi.';
      appendEventLog('KHẨN CẤP E-STOP: Kích hoạt dừng khẩn cấp! Servo TẮT, Chân không TẮT.', 'err');
    } else {
      setStateflowStyle(state.mode === 'MANUAL' ? 'manual' : framePhase[state.frame]);
      dom.statusText.textContent = 'Đã nhả E-STOP · Vui lòng bật SERVO ON để tiếp tục.';
      dom.faultStatusText.textContent = 'Đã nhả E-STOP · Chờ cấp nguồn SERVO ON.';
      appendEventLog('Đã nhả nút E-STOP — Chờ thao tác SERVO ON.', 'warn');
    }
    updateSafetyAndModeBadges();
    updatePlcIo({ partDetected: false, vacOn: false, vacOk: false, faultActive: state.estopActive });
  });

  dom.btnResetAll.addEventListener('click', () => {
    state.estopActive = false;
    state.servoOn = true;
    state.armNgNext = false;
    state.vacFaultTimer = 0;
    state.manualAnim = null;
    state.teachQueue = null;
    resetLotFaultOverlays();

    state.mode = 'AUTO';
    state.autoPlaying = true;
    state.lastLoggedKey = '';
    dom.faultStatusText.textContent = 'Hệ thống bình thường · Không có lỗi kích hoạt.';

    sceneCtrl.clearTrail();
    sceneCtrl.setCameraPreset('overview');
    dom.camBtns.forEach((b) => b.classList.toggle('active', b.dataset.cam === 'overview'));

    applyAutoFrame(0, 0);
    updateSafetyAndModeBadges();
    appendEventLog('RESET TOÀN TRẠM: Đã xóa lỗi và khởi động lại lô 8 phôi từ khung hình 0.', 'ok');
  });

  // Bật/tắt ngăn kéo & các lớp hiển thị 3D trên thanh tiêu đề
  dom.btnToggleLeft.addEventListener('click', () => {
    state.leftOpen = !state.leftOpen;
    dom.panelLeft.classList.toggle('collapsed', !state.leftOpen);
    dom.btnToggleLeft.classList.toggle('active', state.leftOpen);
    if (state.leftOpen) selectLeftTab(state.activeLeftTab);
  });

  dom.btnToggleRight.addEventListener('click', () => {
    state.rightOpen = !state.rightOpen;
    dom.panelRight.classList.toggle('collapsed', !state.rightOpen);
    dom.btnToggleRight.classList.toggle('active', state.rightOpen);
    if (state.rightOpen) selectRightTab(state.activeRightTab);
  });

  dom.btnToggleFactory.addEventListener('click', () => {
    state.factoryVisible = !state.factoryVisible;
    dom.btnToggleFactory.classList.toggle('active', state.factoryVisible);
    sceneCtrl.setFactoryVisible(state.factoryVisible);
  });

  dom.btnToggleFov.addEventListener('click', () => {
    state.fovVisible = !state.fovVisible;
    dom.btnToggleFov.classList.toggle('active', state.fovVisible);
    sceneCtrl.setCameraFovVisible(state.fovVisible);
  });

  dom.btnToggleAxes.addEventListener('click', () => {
    state.axesVisible = !state.axesVisible;
    dom.btnToggleAxes.classList.toggle('active', state.axesVisible);
    sceneCtrl.setAxesVisible(state.axesVisible);
  });

  dom.btnToggleCabinet.addEventListener('click', () => {
    state.cabinetOpen = !state.cabinetOpen;
    dom.btnToggleCabinet.classList.toggle('active', state.cabinetOpen);
    sceneCtrl.setCabinetDoorOpen(state.cabinetOpen);
    appendEventLog(state.cabinetOpen ? 'Mở cửa tủ điều khiển PLC / Servo Drive.' : 'Đóng cửa tủ điều khiển PLC.');
  });

  // Thanh trượt Jog & Nút nhấn bước -5°/+5°
  dom.sliders.forEach((slider, idx) => {
    slider.addEventListener('input', () => {
      if (!ensureReadyToMove(`Jog J${idx + 1}`)) {
        syncSlidersFromQ(state.mode === 'MANUAL' ? state.qManual : state.currentQ);
        return;
      }
      if (state.mode !== 'MANUAL') switchToManual(true);
      state.manualAnim = null;
      state.teachQueue = null;
      const nextQ = state.qManual.slice();
      nextQ[idx] = Number(slider.value) * DEG2RAD;
      applyManualPose(nextQ, true);
    });
  });

  dom.jogStepBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const j = Number(btn.dataset.jogJoint);
      const deltaDeg = Number(btn.dataset.jogDelta);
      if (!ensureReadyToMove(`Jog J${j + 1}`)) return;
      if (state.mode !== 'MANUAL') switchToManual(true);
      state.manualAnim = null;
      state.teachQueue = null;
      const nextQ = state.qManual.slice();
      const lim = DH_TABLE[j].limitDeg;
      const deg = clamp(nextQ[j] * RAD2DEG + deltaDeg, lim[0], lim[1]);
      nextQ[j] = deg * DEG2RAD;
      applyManualPose(nextQ, true);
    });
  });

  // Các tư thế đặt sẵn (Preset)
  dom.btnJogHome.addEventListener('click', () => {
    if (!ensureReadyToMove('Về Home')) return;
    switchToManual(true);
    startManualTrajectory(HOME_Q, 42, 'Đang di chuyển về tư thế HOME [-15°, -126°, 113°, -80°, -91°, 76°]...');
  });

  dom.btnJogBin.addEventListener('click', () => {
    if (!ensureReadyToMove('Trên thùng')) return;
    switchToManual(true);
    const sol = solveIK([0.48, 0.0, 0.08], [0, 180, 0], state.qManual);
    if (sol.converged) {
      dom.ikResultMsg.textContent = `IK Trên thùng: Hội tụ ${sol.iterations} vòng · Sai số ${sol.posErrMm.toFixed(2)} mm`;
      startManualTrajectory(sol.q, 42, 'Đang di chuyển TCP tới phía trên Thùng PVC [0.48, 0.00, 0.08]...');
    } else {
      dom.ikResultMsg.textContent = `Cảnh báo IK: Sai số ${sol.posErrMm.toFixed(1)} mm`;
    }
  });

  dom.btnJogTable.addEventListener('click', () => {
    if (!ensureReadyToMove('Trên bàn')) return;
    switchToManual(true);
    const sol = solveIK([0.18, 0.65, 0.08], [0, 180, 0], state.qManual);
    if (sol.converged) {
      dom.ikResultMsg.textContent = `IK Trên bàn: Hội tụ ${sol.iterations} vòng · Sai số ${sol.posErrMm.toFixed(2)} mm`;
      startManualTrajectory(sol.q, 42, 'Đang di chuyển TCP tới phía trên Bàn phân loại [0.18, 0.65, 0.08]...');
    } else {
      dom.ikResultMsg.textContent = `Cảnh báo IK: Sai số ${sol.posErrMm.toFixed(1)} mm`;
    }
  });

  dom.btnManualVac.addEventListener('click', () => {
    if (!ensureReadyToMove('Van hút EPick')) return;
    if (state.mode !== 'MANUAL') switchToManual(true);
    state.manualVac = !state.manualVac;
    state.currentVac = state.manualVac;
    dom.btnManualVac.classList.toggle('active', state.manualVac);
    dom.btnManualVac.textContent = state.manualVac
      ? 'Hút chân không EPick: BẬT'
      : 'Hút chân không EPick: TẮT';
    sceneCtrl.setTcpState(state.currentTcpPos, state.currentTcpMat, state.manualVac, state.vacFaultTimer > 0);
    updatePlcIo({
      partDetected: false,
      vacOn: state.manualVac,
      vacOk: state.manualVac,
      faultActive: state.vacFaultTimer > 0
    });
    appendEventLog(`Thủ công EPick DO_0 = ${state.manualVac ? 'ON' : 'OFF'}.`);
  });

  // Bộ giải động học ngược 6-DoF Đề-các
  dom.btnIkSolve.addEventListener('click', () => {
    if (!ensureReadyToMove('Giải IK')) return;
    switchToManual(true);

    const x = Number.parseFloat(dom.ikX.value);
    const y = Number.parseFloat(dom.ikY.value);
    const z = Number.parseFloat(dom.ikZ.value);
    const rx = Number.parseFloat(dom.ikRx.value);
    const ry = Number.parseFloat(dom.ikRy.value);
    const rz = Number.parseFloat(dom.ikRz.value);

    if (![x, y, z, rx, ry, rz].every(Number.isFinite)) {
      dom.ikResultMsg.textContent = 'Lỗi: Giá trị tọa độ IK không hợp lệ!';
      return;
    }

    const res = solveIK([x, y, z], [rx, ry, rz], state.qManual);
    if (!res.converged && res.posErrMm > 15) {
      dom.ikResultMsg.textContent = `Ngoài vùng làm việc! Sai số ${res.posErrMm.toFixed(1)} mm (${res.iterations} vòng).`;
      appendEventLog(`IK không hội tụ tới [${x.toFixed(2)}, ${y.toFixed(2)}, ${z.toFixed(2)}] (${res.posErrMm.toFixed(1)} mm).`, 'warn');
      return;
    }

    dom.ikResultMsg.textContent = `Hội tụ sau ${res.iterations} vòng · Sai số ${res.posErrMm.toFixed(2)} mm · Góc ${res.rotErrDeg.toFixed(2)}°`;
    appendEventLog(`Giải IK thành công (${res.iterations} vòng, ${res.posErrMm.toFixed(2)} mm) — Đang di chuyển TCP.`, 'ok');
    startManualTrajectory(res.q, 42, `Đang nội suy tới TCP [${x.toFixed(3)}, ${y.toFixed(3)}, ${z.toFixed(3)}]...`);
  });

  // Điểm dạy & Xuất URScript
  dom.btnWpRecord.addEventListener('click', () => {
    const qNow = state.mode === 'MANUAL' ? state.qManual : state.currentQ;
    const vacNow = state.mode === 'MANUAL' ? state.manualVac : state.currentVac;
    const name = `P${String(state.waypoints.length + 1).padStart(3, '0')}`;
    state.waypoints.push({ name, q: qNow.slice(), vac: vacNow });
    refreshTeachUi(true);
    appendEventLog(`Đã ghi điểm dạy ${name} (Vac: ${vacNow ? 'ON' : 'OFF'}).`, 'ok');
  });

  dom.btnWpPlay.addEventListener('click', () => {
    if (!ensureReadyToMove('Chạy chương trình dạy')) return;

    const scriptText = dom.teachUrscriptBox.value.trim();
    let runList = state.waypoints;
    if (scriptText) {
      const parsed = parseURScriptToWaypoints(scriptText);
      if (parsed.length === 0) {
        dom.statusText.textContent = 'Lỗi cú pháp URScript: Không tìm thấy lệnh movej()/movel() hợp lệ!';
        appendEventLog('Cảnh báo Teach: URScript trong trình biên tập không có lệnh movej()/movel() hợp lệ.', 'warn');
        return;
      }
      runList = parsed.map((wp, i) => ({
        name: state.waypoints[i]?.name || `P${String(i + 1).padStart(3, '0')}`,
        q: wp.q,
        vac: Boolean(wp.vac)
      }));
      state.waypoints = runList;
      refreshTeachUi(false);
    }

    if (!runList || runList.length === 0) {
      dom.statusText.textContent = 'Chưa có điểm dạy nào trong danh sách!';
      appendEventLog('Không thể chạy Teach: danh sách điểm dạy trống.', 'warn');
      return;
    }

    switchToManual(true);
    state.manualAnim = null;

    const steps = [];
    let qCursor = state.qManual.slice();
    for (const wp of runList) {
      const seg = interpolateJoints(qCursor, wp.q, 36);
      seg.forEach((q, idx) => {
        steps.push({
          q,
          vac: idx === seg.length - 1 ? wp.vac : undefined,
          label: wp.name
        });
      });
      qCursor = wp.q.slice();
    }

    state.teachQueue = { steps, idx: 0, idxFloat: 0 };
    appendEventLog(`Bắt đầu chạy chương trình Teach (${runList.length} điểm dạy).`, 'ok');
  });

  dom.btnWpClear.addEventListener('click', () => {
    state.waypoints = [];
    state.teachQueue = null;
    refreshTeachUi(true);
    appendEventLog('Đã xóa toàn bộ điểm dạy Teach.');
  });

  dom.btnWpExportJson.addEventListener('click', () => {
    const payload = {
      program: 'ur5e_teach_program',
      robot: 'UR5e + Robotiq EPick',
      exportedAt: new Date().toISOString(),
      waypoints: state.waypoints
    };
    downloadTextFile('ur5e_teach_program.json', JSON.stringify(payload, null, 2), 'application/json');
    appendEventLog('Đã xuất file ur5e_teach_program.json.', 'ok');
  });

  dom.btnWpExportUr.addEventListener('click', () => {
    const text = dom.teachUrscriptBox.value.trim() || generateURScript(state.waypoints, 'ur5e_teach_program');
    downloadTextFile('ur5e_teach_program.script', text + '\n', 'text/plain');
    appendEventLog('Đã xuất file ur5e_teach_program.script.', 'ok');
  });

  // Các nút chế độ hiển thị Vision
  const visModeBtns = [
    { btn: dom.btnVisRgb, mode: 'rgb' },
    { btn: dom.btnVisMask, mode: 'mask' },
    { btn: dom.btnVisPose, mode: 'pose' }
  ];
  visModeBtns.forEach(({ btn, mode }) => {
    btn.addEventListener('click', () => {
      visModeBtns.forEach((x) => x.btn.classList.toggle('active', x.mode === mode));
      visionMonitor.setMode(mode);
    });
  });

  dom.btnVisScan.addEventListener('click', () => {
    state.scanPulseEndMs = performance.now() + 650;
    visionMonitor.triggerScanPulse();
    appendEventLog('Kích hoạt quét 3D RGB-D thủ công trên vùng thùng PVC.');
  });

  // Mô phỏng lỗi công nghiệp SCADA
  dom.btnFaultNg.addEventListener('click', () => {
    if (state.estopActive) {
      appendEventLog('Không thể kích hoạt lỗi NG khi đang E-STOP.', 'err');
      return;
    }
    if (state.mode !== 'AUTO') {
      switchToAuto(true);
    }

    const phase = framePhase[state.frame];
    const cIdx = frameCycleIdx[state.frame];
    const cyc = cIdx >= 0 ? cycles[cIdx] : null;

    if (cyc && !state.ngParts.has(cyc.partIdx) && !state.ngDiversion && (phase === 'vacOn' || phase === 'transport')) {
      if (state.servoOn) state.autoPlaying = true;
      triggerNgFaultOnCycle(cyc.partIdx, cIdx, state.frame, true);
    } else if (cyc && !state.ngParts.has(cyc.partIdx) && phase === 'approach') {
      triggerNgFaultOnCycle(cyc.partIdx, cIdx, state.frame, false);
    } else {
      state.armNgNext = true;
      dom.faultStatusText.textContent = 'Đã gài bẫy NG: Phôi kế tiếp sẽ bị phân loại vào Khay Đỏ!';
      appendEventLog('Đã kích hoạt mô phỏng lỗi NG cho chu kỳ kế tiếp.', 'warn');
    }
  });

  dom.btnFaultVac.addEventListener('click', () => {
    if (state.estopActive) {
      appendEventLog('Không thể mô phỏng tụt áp hút khi đang E-STOP.', 'err');
      return;
    }
    if (state.vacFaultTimer <= 0) {
      state.vacFaultResumePlay = state.autoPlaying;
    }
    state.vacFaultTimer = 2.2;
    state.autoPlaying = false;

    dom.faultStatusText.textContent = 'CẢNH BÁO: Tụt áp suất giác hút EPick (-18 kPa < -60 kPa)!';
    setStateflowStyle('vacFault');
    appendEventLog('CẢNH BÁO ALARM: Tụt áp suất giác hút EPick (-18 kPa < -60 kPa) — Đang kích hoạt bơm dự phòng...', 'err');

    sceneCtrl.setTcpState(state.currentTcpPos, state.currentTcpMat, true, true);
    updateSafetyAndModeBadges();
    updatePlcIo({
      partDetected: false,
      vacOn: state.currentVac,
      vacOk: false,
      faultActive: true
    });
  });

  dom.btnFaultClear.addEventListener('click', () => {
    if (state.estopActive) {
      appendEventLog('Không thể reset lô khi đang kích hoạt E-STOP.', 'err');
      return;
    }
    state.armNgNext = false;
    state.vacFaultTimer = 0;
    resetLotFaultOverlays();
    state.lastLoggedKey = '';
    dom.faultStatusText.textContent = 'Hệ thống bình thường · Không có lỗi kích hoạt.';

    if (state.mode === 'AUTO') {
      state.autoPlaying = state.servoOn && !state.estopActive;
      applyAutoFrame(0, 0);
    }
    updateSafetyAndModeBadges();
    appendEventLog('Đã xóa toàn bộ lỗi và reset lô 8 phôi về trạng thái ban đầu.', 'ok');
  });

  // Thanh điều khiển phát lại & góc nhìn camera phía dưới
  dom.btnPlay.addEventListener('click', () => {
    if (!ensureReadyToMove('Phát/Tạm dừng')) return;
    if (state.mode !== 'AUTO') {
      switchToAuto(true);
      return;
    }
    if (state.vacFaultTimer > 0) return;
    state.autoPlaying = !state.autoPlaying;
    updateSafetyAndModeBadges();
    updatePlcIo({
      partDetected: false,
      vacOn: state.currentVac,
      vacOk: state.currentVac,
      faultActive: Boolean(state.ngDiversion)
    });
  });

  dom.btnReplay.addEventListener('click', () => {
    if (!ensureReadyToMove('Phát lại')) return;
    resetLotFaultOverlays();
    state.lastLoggedKey = '';
    state.vacFaultTimer = 0;
    state.mode = 'AUTO';
    state.autoPlaying = true;
    sceneCtrl.clearTrail();
    applyAutoFrame(0, 0);
    updateSafetyAndModeBadges();
    appendEventLog('Phát lại lô mô phỏng MATLAB từ khung hình 0.');
  });

  dom.btnSpeed.addEventListener('click', () => {
    state.speedIdx = (state.speedIdx + 1) % SPEED_OPTIONS.length;
    dom.btnSpeed.textContent = `${SPEED_OPTIONS[state.speedIdx]}×`;
  });

  dom.btnTrail.addEventListener('click', () => {
    state.trailVisible = !state.trailVisible;
    dom.btnTrail.classList.toggle('active', state.trailVisible);
    sceneCtrl.setTrailVisible(state.trailVisible);
  });

  dom.scrubber.addEventListener('input', () => {
    const f = clamp(Number(dom.scrubber.value) || 0, 0, totalFrames - 1);
    if (state.mode !== 'AUTO') {
      state.mode = 'AUTO';
      state.manualAnim = null;
      state.teachQueue = null;
    }
    state.ngDiversion = null;
    state.autoPlaying = false;
    state.lastLoggedKey = '';
    applyAutoFrame(f, state.frame);
    updateSafetyAndModeBadges();
  });

  dom.camBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const preset = btn.dataset.cam;
      dom.camBtns.forEach((b) => b.classList.toggle('active', b === btn));
      sceneCtrl.setCameraPreset(preset);
    });
  });

  // Bộ ghi hình Video WebM
  dom.btnRecord.addEventListener('click', () => {
    if (state.mediaRecorder && state.mediaRecorder.state === 'recording') {
      state.mediaRecorder.stop();
      return;
    }

    const canvas = sceneCtrl.renderer?.domElement;
    if (!canvas || typeof canvas.captureStream !== 'function' || typeof MediaRecorder === 'undefined') {
      appendEventLog('Trình duyệt không hỗ trợ ghi video WebM từ WebGL Canvas.', 'warn');
      return;
    }

    const mimeTypes = ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm'];
    const supportedMime = typeof MediaRecorder.isTypeSupported === 'function'
      ? mimeTypes.find((m) => MediaRecorder.isTypeSupported(m))
      : '';

    try {
      const stream = canvas.captureStream(30);
      const recorder = supportedMime
        ? new MediaRecorder(stream, { mimeType: supportedMime })
        : new MediaRecorder(stream);
      const blobMime = supportedMime || recorder.mimeType || 'video/webm';
      state.recordedChunks = [];
      state.mediaRecorder = recorder;

      recorder.ondataavailable = (ev) => {
        if (ev.data && ev.data.size > 0) state.recordedChunks.push(ev.data);
      };
      recorder.onstop = () => {
        dom.btnRecord.classList.remove('recording');
        dom.btnRecord.textContent = 'Quay Video';
        if (state.recordedChunks.length > 0) {
          const blob = new Blob(state.recordedChunks, { type: blobMime });
          const url = URL.createObjectURL(blob);
          const a = document.createElement('a');
          a.href = url;
          a.download = 'ur5e_binpicking_twin.webm';
          document.body.appendChild(a);
          a.click();
          a.remove();
          setTimeout(() => URL.revokeObjectURL(url), 1000);
          appendEventLog('Đã xuất video mô phỏng ur5e_binpicking_twin.webm.', 'ok');
        }
        state.recordedChunks = [];
        state.mediaRecorder = null;
      };

      recorder.start(250);
      dom.btnRecord.classList.add('recording');
      dom.btnRecord.textContent = 'Dừng quay ●';
      appendEventLog('Đang quay video 3D Digital Twin (WebM)...');
    } catch (err) {
      appendEventLog(`Không thể khởi tạo MediaRecorder: ${err.message}`, 'err');
    }
  });

  // Phím tắt Space (bỏ qua khi đang nhập liệu trong input hoặc textarea)
  window.addEventListener('keydown', (e) => {
    if (e.code !== 'Space') return;
    const tag = document.activeElement?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || document.activeElement?.isContentEditable) {
      return;
    }
    e.preventDefault();
    dom.btnPlay.click();
  });

  // Xử lý thay đổi kích thước cửa sổ
  window.addEventListener('resize', () => {
    sceneCtrl.resize();
    if (state.activeRightTab === 'vision' && state.rightOpen) {
      const cIdx = state.mode === 'AUTO' ? frameCycleIdx[state.frame] : -1;
      const activePartIdx = state.ngDiversion ? state.ngDiversion.partIdx : (cIdx >= 0 ? cycles[cIdx].partIdx : -1);
      updateVisionPanel(state.frame, activePartIdx, true);
    }
    if (state.activeRightTab === 'charts' && state.rightOpen) {
      const hist = state.mode === 'MANUAL' ? state.qHistoryDeg : getAutoChartHistory(state.frame);
      const duty = state.mode === 'MANUAL'
        ? (state.manualVac ? 100 : 0)
        : (cumVacFrames[state.frame] / (state.frame + 1)) * 100;
      updateChartsPanel(hist, state.currentQd, state.currentTcpPos, state.currentTcpSpeed, duty, true);
    }
  });

  // --- 11. Vẽ khung hình đầu tiên & Vòng lặp kết xuất 60 FPS ---
  applyAutoFrame(0, 0);
  updateKinematicsPanel(Q[0], computeFK(Q[0]), true);
  updateChartsPanel(getAutoChartHistory(0), QD[0], simData.tcpPos[0], tcpSpeed[0], 0, true);
  updateSafetyAndModeBadges();
  appendEventLog(`Nạp thành công ${totalFrames} khung hình MATLAB (${metrics.totalDurationSec.toFixed(1)}s @ ${fps} FPS).`, 'ok');

  requestAnimationFrame(() => {
    dom.loading.classList.add('hidden');
  });

  let lastTs = performance.now();
  let fpsCount = 0;
  let fpsTimer = 0;

  function tick(now) {
    requestAnimationFrame(tick);

    const dtSec = Math.min(0.1, Math.max(0.001, (now - lastTs) / 1000));
    lastTs = now;

    // Bộ đếm FPS
    fpsCount++;
    fpsTimer += dtSec;
    if (fpsTimer >= 0.5) {
      const measured = Math.round(fpsCount / fpsTimer);
      dom.badgeFps.textContent = `${measured} FPS`;
      fpsCount = 0;
      fpsTimer = 0;
    }

    // Xử lý đếm ngược cảnh báo tụt áp suất chân không mượt mà không gặp xung đột setTimeout
    if (state.vacFaultTimer > 0 && !state.estopActive) {
      state.vacFaultTimer -= dtSec;
      if (state.vacFaultTimer <= 0) {
        state.vacFaultTimer = 0;
        dom.faultStatusText.textContent = 'Hệ thống bình thường · Áp suất hút đã phục hồi (-72 kPa).';
        appendEventLog('OK: Bơm chân không dự phòng ổn định (-72 kPa) — Tiếp tục chu kỳ.', 'ok');
        sceneCtrl.setTcpState(state.currentTcpPos, state.currentTcpMat, state.currentVac, false);
        if (state.mode === 'AUTO' && state.servoOn) {
          state.autoPlaying = state.vacFaultResumePlay;
        }
        updateSafetyAndModeBadges();
        updatePlcIo({
          partDetected: false,
          vacOn: state.currentVac,
          vacOk: state.currentVac,
          faultActive: Boolean(state.ngDiversion)
        });
      }
    }

    // Cập nhật bước động học / quỹ đạo Robot
    if (!state.estopActive && state.servoOn && state.vacFaultTimer <= 0) {
      if (state.mode === 'AUTO') {
        if (state.autoPlaying) {
          if (state.ngDiversion) {
            stepNgDiversion(dtSec);
          } else {
            const prevF = state.frame;
            state.frameFloat += dtSec * fps * SPEED_OPTIONS[state.speedIdx];
            if (state.frameFloat >= totalFrames) {
              state.frameFloat = state.frameFloat % totalFrames;
              resetLotFaultOverlays();
              state.lastLoggedKey = '';
              sceneCtrl.clearTrail();
              appendEventLog('Bắt đầu chu kỳ lô mới (8 phôi PVC).');
            }
            const nextF = Math.floor(state.frameFloat);
            if (nextF !== prevF) {
              applyAutoFrame(nextF, prevF);
            }
          }
        }
      } else {
        stepManualAnimations(dtSec);
      }
    }

    // Giữ hiệu ứng tia quét Vision chạy mượt nếu kích hoạt khi đang tạm dừng
    if (now <= state.scanPulseEndMs && state.activeRightTab === 'vision' && state.rightOpen) {
      const cIdx = state.mode === 'AUTO' ? frameCycleIdx[state.frame] : -1;
      const activePartIdx = state.ngDiversion ? state.ngDiversion.partIdx : (cIdx >= 0 ? cycles[cIdx].partIdx : -1);
      updateVisionPanel(state.frame, activePartIdx, true);
    }

    sceneCtrl.controls.update();
    sceneCtrl.tickVisuals(dtSec);
    sceneCtrl.renderer.render(sceneCtrl.scene, sceneCtrl.camera);
  }

  requestAnimationFrame(tick);
}

bootDigitalTwin();
