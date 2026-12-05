/**
 * Mô-đun Động học, Động học vi phân & URScript cho UR5e + Robotiq EPick
 * Mô-đun ES thuần túy (không phụ thuộc DOM hoặc Three.js; tương thích Browser & Node.js).
 *
 * Quy ước hệ tọa độ:
 * - Hệ quy chiếu thế giới trục Z hướng lên khớp 1:1 với MATLAB Robotics System Toolbox.
 * - Mọi ma trận biến đổi đồng nhất 4x4 đều ở dạng column-major Float64Array(16) (chuẩn Three.js / Fortran).
 * - Quy ước góc Euler ZYX: R = Rz(rz) * Ry(ry) * Rx(rx), lưu dưới dạng [rxDeg, ryDeg, rzDeg].
 */

const PI = Math.PI;
const HPI = Math.PI / 2;
const RAD2DEG = 180 / Math.PI;
const DEG2RAD = Math.PI / 180;
const UR5E_D4 = 0.1333;

/** Cấu hình góc khớp Home [rad]: [-15, -126, 113, -80, -91, 76] độ */
export const HOME_Q = Object.freeze([
  -0.2618,
  -2.19911,
  1.97222,
  -1.39626,
  -1.58825,
  1.32645
]);

/** Giới hạn vận tốc khớp TOPP-RA [rad/s] */
export const VEL_LIMIT_RAD_S = Math.PI / 1.3;

/** Giới hạn gia tốc khớp TOPP-RA [rad/s^2] */
export const ACC_LIMIT_RAD_S2 = Math.PI;

/** Bảng tham số Denavit-Hartenberg chuẩn của UR5e */
export const DH_TABLE = Object.freeze([
  Object.freeze({ joint: 'J1', name: 'Đế xoay (Base)',     a:  0.0000, d: 0.1625, alphaDeg:  90, limitDeg: Object.freeze([-180, 180]) }),
  Object.freeze({ joint: 'J2', name: 'Vai (Shoulder)',     a: -0.4250, d: 0.0000, alphaDeg:   0, limitDeg: Object.freeze([-180, 180]) }),
  Object.freeze({ joint: 'J3', name: 'Khuỷu (Elbow)',      a: -0.3922, d: 0.0000, alphaDeg:   0, limitDeg: Object.freeze([-180, 180]) }),
  Object.freeze({ joint: 'J4', name: 'Cổ tay 1 (Wrist 1)', a:  0.0000, d: 0.1333, alphaDeg:  90, limitDeg: Object.freeze([-180, 180]) }),
  Object.freeze({ joint: 'J5', name: 'Cổ tay 2 (Wrist 2)', a:  0.0000, d: 0.0997, alphaDeg: -90, limitDeg: Object.freeze([-180, 180]) }),
  Object.freeze({ joint: 'J6', name: 'Cổ tay 3 (Wrist 3)', a:  0.0000, d: 0.0996, alphaDeg:   0, limitDeg: Object.freeze([-180, 180]) })
]);

// --- Các phép toán ma trận 4x4 theo cột (column-major) ---

function matEye() {
  const m = new Float64Array(16);
  m[0] = 1; m[5] = 1; m[10] = 1; m[15] = 1;
  return m;
}

function matMul(a, b) {
  const out = new Float64Array(16);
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

function matTr(x, y, z) {
  const m = matEye();
  m[12] = x; m[13] = y; m[14] = z;
  return m;
}

function matRx(a) {
  const m = matEye();
  const c = Math.cos(a), s = Math.sin(a);
  m[5] = c; m[6] = s; m[9] = -s; m[10] = c;
  return m;
}

function matRy(a) {
  const m = matEye();
  const c = Math.cos(a), s = Math.sin(a);
  m[0] = c; m[2] = -s; m[8] = s; m[10] = c;
  return m;
}

function matRz(a) {
  const m = matEye();
  const c = Math.cos(a), s = Math.sin(a);
  m[0] = c; m[1] = s; m[4] = -s; m[5] = c;
  return m;
}

/** Biến đổi URDF rpy2t: T = Tr(pos) * Rz(yaw) * Ry(pitch) * Rx(roll) */
function rpy2t(pos, rpy) {
  const R = matMul(matRz(rpy[2]), matMul(matRy(rpy[1]), matRx(rpy[0])));
  R[12] = pos[0];
  R[13] = pos[1];
  R[14] = pos[2];
  return R;
}

function rpyDegToMat(rpyDeg) {
  const rx = (rpyDeg[0] || 0) * DEG2RAD;
  const ry = (rpyDeg[1] || 0) * DEG2RAD;
  const rz = (rpyDeg[2] || 0) * DEG2RAD;
  return matMul(matRz(rz), matMul(matRy(ry), matRx(rx)));
}

function matToRpyZyxDeg(m) {
  const sy = Math.max(-1, Math.min(1, -m[2]));
  const ry = Math.asin(sy);
  let rx, rz;
  if (Math.abs(Math.cos(ry)) > 1e-6) {
    rx = Math.atan2(m[6], m[10]);
    rz = Math.atan2(m[1], m[0]);
  } else {
    rx = 0;
    rz = Math.atan2(-m[4], m[5]);
  }
  return [rx * RAD2DEG, ry * RAD2DEG, rz * RAD2DEG];
}

function wrapToPi(angle) {
  let a = (angle + PI) % (2 * PI);
  if (a < 0) a += 2 * PI;
  return a - PI;
}

function wrapNear(angle, ref) {
  return ref + wrapToPi(angle - ref);
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

// Chuỗi động học UR5e + Robotiq EPick đã kiểm chứng (sai số với MATLAB 0.08 mm)
const T_FIXED = [
  matRz(PI),                                  // 0: base_link_inertia (đế cố định)
  matTr(0, 0, 0.1625),                        // 1: shoulder_link (khớp q1)
  matRx(HPI),                                 // 2: upper_arm_link (khớp q2)
  matTr(-0.425, 0, 0),                        // 3: forearm_link (khớp q3)
  matTr(-0.3922, 0, 0.1333),                  // 4: wrist_1_link (khớp q4)
  matMul(matTr(0, -0.0997, 0), matRx(HPI)),   // 5: wrist_2_link (khớp q5)
  matMul(matTr(0, 0.0996, 0), matRx(-HPI)),   // 6: wrist_3_link (khớp q6)
  matEye(),                                   // 7: IO_Coupling (cố định)
  matTr(0, 0, 0.0139),                        // 8: EPick (cố định)
  matTr(0, 0, 0.1010),                        // 9: Ống nối mở rộng (cố định)
  matTr(0, 0, 0.2100)                         // 10: tcp (điểm tác động đầu cuối)
];

// Độ lệch lưới hiển thị STL cục bộ V[b], với VisualMat[b] = T_body[b] * V[b]
const V_OFFSET = [
  rpy2t([0, 0, 0], [0, 0, PI]),
  rpy2t([0, 0, 0], [0, 0, PI]),
  rpy2t([0, 0, 0.138], [HPI, 0, -HPI]),
  rpy2t([0, 0, 0.007], [HPI, 0, -HPI]),
  rpy2t([0, 0, -0.127], [HPI, 0, 0]),
  rpy2t([0, 0, -0.0997], [0, 0, 0]),
  rpy2t([0, 0, -0.0989], [HPI, 0, 0]),
  matRz(PI),
  matMul(matTr(0, 0, 0.101 - 0.0139), matRx(HPI)),
  matTr(0, 0, -0.007),
  matMul(matTr(-0.030, 0, -0.02), matRx(-HPI))
];

function sanitizeQ(qRad) {
  const q = new Array(6);
  for (let i = 0; i < 6; i++) {
    const val = qRad ? Number(qRad[i]) : HOME_Q[i];
    q[i] = Number.isFinite(val) ? val : HOME_Q[i];
  }
  return q;
}

/**
 * Tính động học thuận (FK) cho toàn bộ 11 khâu UR5e + Robotiq EPick.
 * @param {ArrayLike<number>} qRad - 6 góc khớp tính theo radian.
 */
export function computeFK(qRad) {
  const q = sanitizeQ(qRad);
  const bodyMats = new Array(11);
  const visualMats = new Array(11);
  const jointOrigins = new Array(6);
  const jointAxes = new Array(6);

  bodyMats[0] = new Float64Array(T_FIXED[0]);
  visualMats[0] = matMul(bodyMats[0], V_OFFSET[0]);

  for (let b = 1; b <= 10; b++) {
    let T = matMul(bodyMats[b - 1], T_FIXED[b]);
    if (b <= 6) {
      T = matMul(T, matRz(q[b - 1]));
      jointOrigins[b - 1] = [T[12], T[13], T[14]];
      jointAxes[b - 1] = [T[8], T[9], T[10]];
    }
    bodyMats[b] = T;
    visualMats[b] = matMul(T, V_OFFSET[b]);
  }

  const tcpMat = bodyMats[10];
  const tcpPos = [tcpMat[12], tcpMat[13], tcpMat[14]];
  const tcpRpyDeg = matToRpyZyxDeg(tcpMat);

  return {
    bodyMats,
    visualMats,
    tcpMat,
    tcpPos,
    tcpRpyDeg,
    jointOrigins,
    jointAxes
  };
}

/** Bộ giải trị riêng Jacobi tuần hoàn cho ma trận đối xứng thực 6x6. */
function jacobiEigenvalues6x6(symMat) {
  const A = new Array(6);
  for (let i = 0; i < 6; i++) A[i] = Float64Array.from(symMat[i]);

  for (let sweep = 0; sweep < 50; sweep++) {
    let offDiagSumSq = 0;
    for (let p = 0; p < 5; p++) {
      for (let q = p + 1; q < 6; q++) {
        offDiagSumSq += A[p][q] * A[p][q];
      }
    }
    if (offDiagSumSq < 1e-28) break;

    for (let p = 0; p < 5; p++) {
      for (let q = p + 1; q < 6; q++) {
        const apq = A[p][q];
        if (Math.abs(apq) <= 1e-16) continue;

        const tau = (A[q][q] - A[p][p]) / (2 * apq);
        const t = (tau >= 0 ? 1 : -1) / (Math.abs(tau) + Math.sqrt(1 + tau * tau));
        const c = 1 / Math.sqrt(1 + t * t);
        const s = t * c;

        A[p][p] -= t * apq;
        A[q][q] += t * apq;
        A[p][q] = 0;
        A[q][p] = 0;

        for (let r = 0; r < 6; r++) {
          if (r === p || r === q) continue;
          const arp = A[r][p];
          const arq = A[r][q];
          const nrp = c * arp - s * arq;
          const nrq = s * arp + c * arq;
          A[r][p] = nrp; A[p][r] = nrp;
          A[r][q] = nrq; A[q][r] = nrq;
        }
      }
    }
  }

  const eigvals = [0, 1, 2, 3, 4, 5].map((i) => Math.max(0, A[i][i]));
  eigvals.sort((a, b) => b - a);
  return eigvals;
}

/**
 * Tính ma trận Jacobian hình học 6x6, chỉ số thao tác Yoshikawa, các giá trị kỳ dị,
 * hệ số điều kiện và chẩn đoán điểm kỳ dị của UR5e.
 * @param {ArrayLike<number>} qRad - 6 góc khớp tính theo radian.
 */
export function computeJacobianAndSingularity(qRad) {
  const q = sanitizeQ(qRad);
  const fk = computeFK(q);
  const pt = fk.tcpPos;

  const J = [
    new Array(6), new Array(6), new Array(6),
    new Array(6), new Array(6), new Array(6)
  ];

  for (let i = 0; i < 6; i++) {
    const z = fk.jointAxes[i];
    const p = fk.jointOrigins[i];
    const rx = pt[0] - p[0];
    const ry = pt[1] - p[1];
    const rz = pt[2] - p[2];

    J[0][i] = z[1] * rz - z[2] * ry;
    J[1][i] = z[2] * rx - z[0] * rz;
    J[2][i] = z[0] * ry - z[1] * rx;
    J[3][i] = z[0];
    J[4][i] = z[1];
    J[5][i] = z[2];
  }

  // Ma trận thao tác đối xứng 6x6 M = J * J^T
  const M = Array.from({ length: 6 }, () => new Float64Array(6));
  for (let r = 0; r < 6; r++) {
    for (let c = r; c < 6; c++) {
      let sum = 0;
      for (let k = 0; k < 6; k++) sum += J[r][k] * J[c][k];
      M[r][c] = sum;
      M[c][r] = sum;
    }
  }

  const eigvals = jacobiEigenvalues6x6(M);
  const singularValues = eigvals.map((e) => Math.sqrt(e));
  let detJJT = 1;
  for (let i = 0; i < 6; i++) detJJT *= eigvals[i];

  const manipulability = Math.sqrt(Math.max(0, detJJT));
  const maxSingularValue = singularValues[0];
  const minSingularValue = singularValues[5];
  const conditionNumber = maxSingularValue / Math.max(minSingularValue, 1e-9);

  const absSin3 = Math.abs(Math.sin(q[2]));
  const absSin5 = Math.abs(Math.sin(q[4]));
  const pWc = fk.jointOrigins[4];
  // Trừ độ lệch vai UR5e d4=0.1333 m để khoảng cách hướng tâm cánh tay triệt tiêu trên trục J1.
  const shoulderRadialDist = Math.sqrt(
    Math.max(0, pWc[0] * pWc[0] + pWc[1] * pWc[1] - UR5E_D4 * UR5E_D4)
  );

  const wristSingular = absSin5 < 0.12;
  const elbowSingular = absSin3 < 0.12;
  const shoulderSingular = shoulderRadialDist < 0.08;

  const isCritical =
    minSingularValue < 0.015 ||
    conditionNumber > 150 ||
    absSin5 < 0.04 ||
    absSin3 < 0.04 ||
    shoulderRadialDist < 0.035;

  const isWarning =
    !isCritical &&
    (wristSingular || elbowSingular || shoulderSingular || conditionNumber > 75 || manipulability < 0.005);

  const level = isCritical ? 'CRITICAL' : isWarning ? 'WARNING' : 'OK';

  let summary = 'An toàn — Không có điểm kỳ dị';
  if (level !== 'OK') {
    const reasons = [];
    if (wristSingular) reasons.push('kỳ dị cổ tay (J5 ≈ 0°)');
    if (elbowSingular) reasons.push('kỳ dị khuỷu tay (J3 ≈ 0°)');
    if (shoulderSingular) reasons.push('kỳ dị vai (tâm cổ tay gần trục Z)');
    if (reasons.length === 0) {
      reasons.push(`giảm khả năng thao tác (κ = ${conditionNumber.toFixed(1)})`);
    }
    const prefix = level === 'CRITICAL' ? 'Nguy hiểm: ' : 'Cảnh báo ';
    summary = prefix + reasons.join(', ');
  }

  return {
    J,
    detJJT,
    manipulability,
    w: manipulability,
    minSingularValue,
    maxSingularValue,
    conditionNumber,
    singularValues,
    wristSingular,
    elbowSingular,
    shoulderSingular,
    level,
    summary
  };
}

// --- Các hàm hỗ trợ Động học ngược (IK) ---

/** Sai số góc log-map chính xác trên SO(3): exp([omega]_x) * R_cur = R_tgt */
function rotationErrorVector(R_tgt, R_cur) {
  const E = new Float64Array(9);
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      E[c * 3 + r] =
        R_tgt[r]     * R_cur[c] +
        R_tgt[4 + r] * R_cur[4 + c] +
        R_tgt[8 + r] * R_cur[8 + c];
    }
  }

  const trace = E[0] + E[4] + E[8];
  const cosTheta = clamp(0.5 * (trace - 1), -1, 1);
  const theta = Math.acos(cosTheta);

  if (theta < 1e-8) {
    return [
      0.5 * (E[1 * 3 + 2] - E[2 * 3 + 1]),
      0.5 * (E[2 * 3 + 0] - E[0 * 3 + 2]),
      0.5 * (E[0 * 3 + 1] - E[1 * 3 + 0])
    ];
  }

  if (PI - theta < 1e-4) {
    const ax = Math.sqrt(Math.max(0, 0.5 * (E[0] + 1)));
    const ay = Math.sqrt(Math.max(0, 0.5 * (E[4] + 1)));
    const az = Math.sqrt(Math.max(0, 0.5 * (E[8] + 1)));
    let sx = ax, sy = ay, sz = az;
    if (ax >= ay && ax >= az) {
      sy = (E[1] + E[3] >= 0 ? 1 : -1) * ay;
      sz = (E[2] + E[6] >= 0 ? 1 : -1) * az;
    } else if (ay >= ax && ay >= az) {
      sx = (E[1] + E[3] >= 0 ? 1 : -1) * ax;
      sz = (E[5] + E[7] >= 0 ? 1 : -1) * az;
    } else {
      sx = (E[2] + E[6] >= 0 ? 1 : -1) * ax;
      sy = (E[5] + E[7] >= 0 ? 1 : -1) * ay;
    }
    const norm = Math.hypot(sx, sy, sz) || 1;
    return [(theta * sx) / norm, (theta * sy) / norm, (theta * sz) / norm];
  }

  const k = theta / (2 * Math.sin(theta));
  return [
    k * (E[1 * 3 + 2] - E[2 * 3 + 1]),
    k * (E[2 * 3 + 0] - E[0 * 3 + 2]),
    k * (E[0 * 3 + 1] - E[1 * 3 + 0])
  ];
}

/** Khử Gauss 6x6 có chọn phần tử trục từng phần */
function solveLinear6x6(AIn, bIn) {
  const n = 6;
  const A = new Array(n);
  for (let i = 0; i < n; i++) A[i] = Float64Array.from(AIn[i]);
  const b = Float64Array.from(bIn);

  for (let i = 0; i < n; i++) {
    let pivot = i;
    let maxVal = Math.abs(A[i][i]);
    for (let r = i + 1; r < n; r++) {
      const v = Math.abs(A[r][i]);
      if (v > maxVal) {
        maxVal = v;
        pivot = r;
      }
    }
    if (pivot !== i) {
      const tmpRow = A[i]; A[i] = A[pivot]; A[pivot] = tmpRow;
      const tmpB = b[i]; b[i] = b[pivot]; b[pivot] = tmpB;
    }

    const diag = A[i][i];
    if (Math.abs(diag) < 1e-14) continue;

    for (let r = i + 1; r < n; r++) {
      const factor = A[r][i] / diag;
      for (let c = i; c < n; c++) A[r][c] -= factor * A[i][c];
      b[r] -= factor * b[i];
    }
  }

  const x = new Float64Array(n);
  for (let i = n - 1; i >= 0; i--) {
    let sum = b[i];
    for (let c = i + 1; c < n; c++) sum -= A[i][c] * x[c];
    x[i] = Math.abs(A[i][i]) > 1e-14 ? sum / A[i][i] : 0;
  }
  return x;
}

/**
 * Bộ giải động học ngược 6-DoF theo bình phương tối thiểu tắt dần (Levenberg-Marquardt).
 * @param {ArrayLike<number>} targetPos - [x, y, z] tính theo mét.
 * @param {ArrayLike<number>} [targetRpyDeg=[0,180,0]] - [rx, ry, rz] góc Euler ZYX theo độ.
 * @param {ArrayLike<number>} [qSeed=HOME_Q] - 6 góc khớp khởi tạo theo radian.
 * @param {Object} [options] - { maxIter, posTol, rotTol, damping, positionOnly }.
 */
export function solveIK(targetPos, targetRpyDeg = [0, 180, 0], qSeed = HOME_Q, options = {}) {
  const maxIter = options.maxIter ?? 80;
  const posTol = options.posTol ?? 1e-3;
  const rotTol = options.rotTol ?? 1e-2;
  const baseDamping = options.damping ?? 0.05;
  const positionOnly = Boolean(options.positionOnly);

  const seed = sanitizeQ(qSeed);
  const tgtPos = [
    Number(targetPos?.[0] ?? 0.48),
    Number(targetPos?.[1] ?? 0),
    Number(targetPos?.[2] ?? 0.05)
  ];
  const R_tgt = rpyDegToMat(targetRpyDeg || [0, 180, 0]);
  const rows = positionOnly ? 3 : 6;

  function runDls(startQ) {
    let q = startQ.slice();
    let lambda = baseDamping;
    let iter = 0;

    for (; iter < maxIter; iter++) {
      const fk = computeFK(q);
      const ep = [
        tgtPos[0] - fk.tcpPos[0],
        tgtPos[1] - fk.tcpPos[1],
        tgtPos[2] - fk.tcpPos[2]
      ];
      const er = positionOnly ? [0, 0, 0] : rotationErrorVector(R_tgt, fk.tcpMat);
      const posErr = Math.hypot(ep[0], ep[1], ep[2]);
      const rotErr = Math.hypot(er[0], er[1], er[2]);

      if (posErr <= posTol && (positionOnly || rotErr <= rotTol)) {
        return {
          q: q.map((v) => wrapToPi(v)),
          converged: true,
          posErrMm: posErr * 1000,
          rotErrDeg: rotErr * RAD2DEG,
          iterations: iter
        };
      }

      const { J } = computeJacobianAndSingularity(q);
      const e = [ep[0], ep[1], ep[2], er[0], er[1], er[2]];

      const H = Array.from({ length: 6 }, () => new Float64Array(6));
      const g = new Float64Array(6);

      for (let i = 0; i < 6; i++) {
        let gs = 0;
        for (let r = 0; r < rows; r++) gs += J[r][i] * e[r];
        g[i] = gs;
        for (let j = i; j < 6; j++) {
          let hs = 0;
          for (let r = 0; r < rows; r++) hs += J[r][i] * J[r][j];
          H[i][j] = hs;
          H[j][i] = hs;
        }
        H[i][i] += lambda * lambda;
      }

      const dq = solveLinear6x6(H, g);
      let maxDq = 0;
      for (let i = 0; i < 6; i++) maxDq = Math.max(maxDq, Math.abs(dq[i]));
      const stepScale = maxDq > 0.35 ? 0.35 / maxDq : 1;

      const qCand = new Array(6);
      for (let i = 0; i < 6; i++) {
        qCand[i] = clamp(q[i] + stepScale * dq[i], -2 * PI, 2 * PI);
      }

      const fkCand = computeFK(qCand);
      const epc = [
        tgtPos[0] - fkCand.tcpPos[0],
        tgtPos[1] - fkCand.tcpPos[1],
        tgtPos[2] - fkCand.tcpPos[2]
      ];
      const erc = positionOnly ? [0, 0, 0] : rotationErrorVector(R_tgt, fkCand.tcpMat);
      const curCost = posErr * posErr + (positionOnly ? 0 : 0.25 * rotErr * rotErr);
      const candCost =
        (epc[0] * epc[0] + epc[1] * epc[1] + epc[2] * epc[2]) +
        (positionOnly ? 0 : 0.25 * (erc[0] * erc[0] + erc[1] * erc[1] + erc[2] * erc[2]));

      if (candCost < curCost) {
        q = qCand;
        lambda = Math.max(1e-4, lambda * 0.6);
      } else {
        lambda = Math.min(2.0, lambda * 2.5);
        if (candCost < curCost * 1.05) q = qCand;
      }
    }

    const fkFinal = computeFK(q);
    const posErr = Math.hypot(
      tgtPos[0] - fkFinal.tcpPos[0],
      tgtPos[1] - fkFinal.tcpPos[1],
      tgtPos[2] - fkFinal.tcpPos[2]
    );
    const rotErr = positionOnly ? 0 : Math.hypot(...rotationErrorVector(R_tgt, fkFinal.tcpMat));

    return {
      q: q.map((v) => wrapToPi(v)),
      converged: posErr <= posTol && (positionOnly || rotErr <= rotTol),
      posErrMm: posErr * 1000,
      rotErrDeg: rotErr * RAD2DEG,
      iterations: iter
    };
  }

  let best = runDls(seed);
  if (!best.converged) {
    const phi = Math.atan2(tgtPos[1], tgtPos[0]);
    const fallbackSeeds = [
      [phi, -1.6, 1.8, -1.8, -HPI, phi],
      [phi, -1.1, 1.3, -1.8, -HPI, phi + PI],
      [phi - 0.35, -1.4, 1.6, -1.8, -HPI, 1.5],
      [phi + 0.35, -1.4, 1.6, -1.8, -HPI, -1.5]
    ];
    for (const s of fallbackSeeds) {
      const res = runDls(s.map((v, i) => wrapNear(v, seed[i])));
      if (res.converged) return res;
      if (res.posErrMm + res.rotErrDeg < best.posErrMm + best.rotErrDeg) best = res;
    }
  }

  return best;
}

/**
 * Nội suy không gian khớp bậc 5 (minimum-jerk) mượt giữa cấu hình qA và qB.
 * @param {ArrayLike<number>} qA - Cấu hình khớp đầu [rad].
 * @param {ArrayLike<number>} qB - Cấu hình khớp cuối [rad].
 * @param {number} steps - Số mẫu quỹ đạo.
 */
export function interpolateJoints(qA, qB, steps) {
  const n = Math.max(0, Math.floor(steps || 0));
  if (n === 0) return [];
  const a = sanitizeQ(qA);
  const b = sanitizeQ(qB);
  if (n === 1) return [b.map((v) => wrapToPi(v))];

  const dq = new Array(6);
  for (let j = 0; j < 6; j++) dq[j] = wrapToPi(b[j] - a[j]);

  const traj = new Array(n);
  for (let i = 0; i < n; i++) {
    const u = i / (n - 1);
    const s = u * u * u * (10 + u * (-15 + 6 * u));
    const q = new Array(6);
    for (let j = 0; j < 6; j++) {
      q[j] = wrapToPi(a[j] + s * dq[j]);
    }
    traj[i] = q;
  }
  return traj;
}

/**
 * Sinh mã lệnh Universal Robots URScript từ danh sách các điểm dạy (teach waypoints).
 * @param {Array<Object|ArrayLike<number>>} waypoints
 * @param {string} [programName='bin_picking_auto']
 */
export function generateURScript(waypoints, programName = 'bin_picking_auto') {
  const safeName = String(programName || 'bin_picking_auto').replace(/[^a-zA-Z0-9_]/g, '_') || 'bin_picking_auto';
  const list = Array.isArray(waypoints) ? waypoints : [];
  const lines = [
    `def ${safeName}():`,
    '  # Chuong trinh gap chan khong UR5e + Robotiq EPick',
    '  set_tcp(p[0.0, 0.0, 0.3249, 0.0, 0.0, 0.0])',
    '  set_standard_digital_out(0, False)'
  ];

  let prevVac = false;
  const aStr = ACC_LIMIT_RAD_S2.toFixed(4);
  const vStr = VEL_LIMIT_RAD_S.toFixed(4);

  for (let i = 0; i < list.length; i++) {
    const wp = list[i];
    const qRaw = Array.isArray(wp) ? wp : (wp?.q || wp?.joints || wp?.qRad || HOME_Q);
    const q = sanitizeQ(qRaw);
    const moveType = (!Array.isArray(wp) && (wp?.moveType || wp?.type)) === 'movel' ? 'movel' : 'movej';

    if (moveType === 'movel') {
      const fk = computeFK(q);
      const p = fk.tcpPos;
      const r = fk.tcpRpyDeg.map((d) => d * DEG2RAD);
      lines.push(
        `  movel(p[${p[0].toFixed(5)}, ${p[1].toFixed(5)}, ${p[2].toFixed(5)}, ${r[0].toFixed(5)}, ${r[1].toFixed(5)}, ${r[2].toFixed(5)}], a=1.2000, v=0.2500)`
      );
    } else {
      const qFmt = q.map((v) => v.toFixed(6)).join(', ');
      lines.push(`  movej([${qFmt}], a=${aStr}, v=${vStr})`);
    }

    const vacRaw = !Array.isArray(wp) ? (wp?.vac ?? wp?.vacuum ?? wp?.vacOn) : undefined;
    if (vacRaw !== undefined) {
      const vac = Boolean(vacRaw);
      if (vac !== prevVac) {
        lines.push(`  set_standard_digital_out(0, ${vac ? 'True' : 'False'})`);
        lines.push('  sleep(0.15)');
        prevVac = vac;
      }
    }
  }

  lines.push('end');
  return lines.join('\n');
}

/**
 * Trả về các dòng URScript đánh số kèm pha Stateflow AUTO để tô sáng trực tiếp.
 * Các pha bao gồm: home, detect, approach, vacOn, transport, vacOff, retHome, ngReject, complete.
 */
export function getAutoURScriptLines() {
  const entries = [
    { phase: 'home',      code: 'def ur5e_bin_picking():' },
    { phase: 'home',      code: '  # UR5e + EPick | Mask R-CNN 6-DoF' },
    { phase: 'home',      code: '  set_tcp(p[0,0,0.3249,0,0,0])' },
    { phase: 'home',      code: '  set_standard_digital_out(0, False)' },
    { phase: 'home',      code: '  movej(q_home, a=3.14, v=2.42)' },
    { phase: 'home',      code: '  picked = 0' },
    { phase: 'detect',    code: '  while (picked < 8):' },
    { phase: 'detect',    code: '    pose, ng = vision_6dof_detect()' },
    { phase: 'approach',  code: '    q_pick = ur5e_ik_chomp(pose)' },
    { phase: 'approach',  code: '    movej(q_pick, a=3.14, v=2.42)' },
    { phase: 'vacOn',     code: '    set_standard_digital_out(0, True)' },
    { phase: 'vacOn',     code: '    sleep(0.15)' },
    { phase: 'ngReject',  code: '    if (ng == True):' },
    { phase: 'ngReject',  code: '      movej(q_ng, a=3.14, v=2.42)' },
    { phase: 'transport', code: '    else:' },
    { phase: 'transport', code: '      movej(q_tbl1, a=3.14, v=2.42)' },
    { phase: 'transport', code: '    end' },
    { phase: 'vacOff',    code: '    set_standard_digital_out(0, False)' },
    { phase: 'vacOff',    code: '    sleep(0.15)' },
    { phase: 'retHome',   code: '    picked = picked + 1' },
    { phase: 'retHome',   code: '    movej(q_home, a=3.14, v=2.42)' },
    { phase: 'retHome',   code: '  end' },
    { phase: 'complete',  code: '  popup("Hoan thanh: 8/8 phoi PVC")' },
    { phase: 'complete',  code: 'end' }
  ];

  return entries.map((entry, idx) => ({
    line: idx + 1,
    code: entry.code,
    phase: entry.phase
  }));
}

/**
 * Phân tích các lệnh movej([...]), movel(p[...]) và set_standard_digital_out(0, True/False)
 * từ văn bản URScript do người dùng chỉnh sửa thành danh sách điểm dạy.
 * @param {string} text
 */
export function parseURScriptToWaypoints(text) {
  if (typeof text !== 'string' || !text.trim()) return [];

  const lines = text.split(/\r?\n/);
  const waypoints = [];
  let currentVac = false;
  let lastSeed = HOME_Q.slice();

  const movejRe = /\bmovej\s*\(\s*\[([^\]]+)\]/i;
  const movelRe = /\bmovel\s*\(\s*p\s*\[([^\]]+)\]/i;
  const doutRe = /\bset_standard_digital_out\s*\(\s*0\s*,\s*(true|false|1|0)\s*\)/i;

  for (const rawLine of lines) {
    const line = rawLine.split('#')[0].trim();
    if (!line) continue;

    const doutMatch = line.match(doutRe);
    if (doutMatch) {
      const token = doutMatch[1].toLowerCase();
      currentVac = token === 'true' || token === '1';
      if (waypoints.length > 0) {
        const lastWp = waypoints[waypoints.length - 1];
        lastWp.vac = currentVac;
        lastWp.vacuum = currentVac;
      }
      continue;
    }

    const movejMatch = line.match(movejRe);
    if (movejMatch) {
      const nums = movejMatch[1].split(',').map((s) => Number.parseFloat(s.trim()));
      if (nums.length >= 6 && nums.slice(0, 6).every((n) => Number.isFinite(n))) {
        const q = nums.slice(0, 6);
        lastSeed = q;
        waypoints.push({ q, vac: currentVac, vacuum: currentVac });
      }
      continue;
    }

    const movelMatch = line.match(movelRe);
    if (movelMatch) {
      const nums = movelMatch[1].split(',').map((s) => Number.parseFloat(s.trim()));
      if (nums.length >= 6 && nums.slice(0, 6).every((n) => Number.isFinite(n))) {
        const pos = nums.slice(0, 3);
        const rpyDeg = nums.slice(3, 6).map((r) => r * RAD2DEG);
        const sol = solveIK(pos, rpyDeg, lastSeed);
        lastSeed = sol.q;
        waypoints.push({ q: sol.q, vac: currentVac, vacuum: currentVac });
      }
    }
  }

  return waypoints;
}
