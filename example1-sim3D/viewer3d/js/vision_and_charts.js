/**
 * Mô-đun C: Màn hình Vision 6-DoF từ trên cao & Đồ thị dữ liệu trực tiếp
 * Mô-đun ES HTML5 Canvas 2D thuần túy (không phụ thuộc thư viện ngoài).
 *
 * Xuất (Exports):
 *   - VisionMonitor
 *   - TelemetryCharts
 */

// ---------------------------------------------------------------------------
// Hằng số & Hàm hỗ trợ dùng chung
// ---------------------------------------------------------------------------

const BIN_X_MIN = 0.27;
const BIN_X_MAX = 0.69;
const BIN_Y_MIN = -0.30;
const BIN_Y_MAX = 0.30;
const BIN_X_MID = (BIN_X_MIN + BIN_X_MAX) * 0.5; // 0.48 m
const BIN_Y_MID = (BIN_Y_MIN + BIN_Y_MAX) * 0.5; // 0.00 m
const BIN_SPAN_X = BIN_X_MAX - BIN_X_MIN;        // 0.42 m
const BIN_SPAN_Y = BIN_Y_MAX - BIN_Y_MIN;        // 0.60 m

const CLASS_COLORS = {
  Ishape: '#38bdf8',
  Lshape: '#fb923c',
  Tshape: '#34d399',
  Xshape: '#f43f5e',
};

const NG_COLOR = '#ef4444';
const TARGET_ACCENT = '#facc15';
const JOINT_COLORS = ['#38bdf8', '#fb923c', '#34d399', '#a78bfa', '#facc15', '#f43f5e'];
const VALID_VISION_MODES = new Set(['rgb', 'mask', 'pose']);
const SCAN_PULSE_DURATION_MS = 600;

const _baseLogicalSize = new WeakMap();

function nowMs() {
  if (typeof performance !== 'undefined' && typeof performance.now === 'function') {
    return performance.now();
  }
  return Date.now();
}

function clamp(val, min, max) {
  return val < min ? min : val > max ? max : val;
}

function hexToRgba(hex, alpha) {
  const clean = hex.replace('#', '');
  const num = parseInt(clean, 16);
  const r = (num >> 16) & 255;
  const g = (num >> 8) & 255;
  const b = num & 255;
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

function lerpColorHex(hexA, hexB, t) {
  const u = clamp(t, 0, 1);
  const a = parseInt(hexA.replace('#', ''), 16);
  const b = parseInt(hexB.replace('#', ''), 16);
  const r = Math.round(((a >> 16) & 255) + (((b >> 16) & 255) - ((a >> 16) & 255)) * u);
  const g = Math.round(((a >> 8) & 255) + (((b >> 8) & 255) - ((a >> 8) & 255)) * u);
  const bl = Math.round((a & 255) + ((b & 255) - (a & 255)) * u);
  return `rgb(${r}, ${g}, ${bl})`;
}

/**
 * Cấu hình bộ đệm Canvas 2D cho màn hình HiDPI không bị lệch kích thước
 * qua các khung hình vẽ lại hoặc khi tab bị ẩn (clientWidth === 0).
 */
function prepareCanvas(canvas, fallbackW, fallbackH) {
  if (!canvas || typeof canvas.getContext !== 'function') return null;

  if (!_baseLogicalSize.has(canvas)) {
    const initW = (canvas.width > 0 ? canvas.width : fallbackW) || fallbackW;
    const initH = (canvas.height > 0 ? canvas.height : fallbackH) || fallbackH;
    _baseLogicalSize.set(canvas, { w: initW, h: initH, lastDpr: 0 });
  }
  const base = _baseLogicalSize.get(canvas);

  const rawDpr = (typeof window !== 'undefined' && window.devicePixelRatio) || 1;
  const dpr = clamp(rawDpr, 1, 3);

  const hasLiveBox = canvas.clientWidth > 10 && canvas.clientHeight > 10;
  const cssW = hasLiveBox ? canvas.clientWidth : base.w;
  const cssH = hasLiveBox ? canvas.clientHeight : base.h;

  const targetW = Math.max(1, Math.round(cssW * dpr));
  const targetH = Math.max(1, Math.round(cssH * dpr));

  // Độ trễ (>= 2 px) giúp tránh vòng lặp phản hồi làm tròn subpixel height:auto.
  if (
    base.lastDpr !== dpr ||
    Math.abs(canvas.width - targetW) >= 2 ||
    Math.abs(canvas.height - targetH) >= 2
  ) {
    canvas.width = targetW;
    canvas.height = targetH;
    base.lastDpr = dpr;
  }

  const ctx = canvas.getContext('2d');
  if (!ctx) return null;

  ctx.setTransform(canvas.width / cssW, 0, 0, canvas.height / cssH, 0, 0);
  return { ctx, width: cssW, height: cssH, dpr };
}

function roundedRectPath(ctx, x, y, w, h, r) {
  const rad = Math.min(r, w * 0.5, h * 0.5);
  ctx.beginPath();
  ctx.moveTo(x + rad, y);
  ctx.lineTo(x + w - rad, y);
  ctx.quadraticCurveTo(x + w, y, x + w, y + rad);
  ctx.lineTo(x + w, y + h - rad);
  ctx.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
  ctx.lineTo(x + rad, y + h);
  ctx.quadraticCurveTo(x, y + h, x, y + h - rad);
  ctx.lineTo(x, y + rad);
  ctx.quadraticCurveTo(x, y, x + rad, y);
  ctx.closePath();
}

// ---------------------------------------------------------------------------
// Đa giác hình học chi tiết ống nối PVC 2D (tọa độ mét cục bộ quanh tâm gắp)
// ---------------------------------------------------------------------------

const PART_POLYGONS = {
  // Ống nối thẳng có gờ bích hai đầu
  Ishape: [
    [-0.052, -0.018], [-0.050, -0.020], [-0.034, -0.020], [-0.034, -0.015],
    [0.034, -0.015], [0.034, -0.020], [0.050, -0.020], [0.052, -0.018],
    [0.052, 0.018], [0.050, 0.020], [0.034, 0.020], [0.034, 0.015],
    [-0.034, 0.015], [-0.034, 0.020], [-0.050, 0.020], [-0.052, 0.018],
  ],
  // Cút góc 90 độ (hai nhánh theo +X và -Y, khớp với Lshape.stl)
  Lshape: [
    [0.028, 0.030], [0.042, 0.030], [0.044, 0.028], [0.044, -0.008],
    [0.042, -0.010], [0.028, -0.010], [0.028, -0.005], [0.011, -0.005],
    [0.005, -0.011], [0.005, -0.028], [0.010, -0.028], [0.010, -0.042],
    [0.008, -0.044], [-0.028, -0.044], [-0.030, -0.042], [-0.030, -0.028],
    [-0.025, -0.028], [-0.025, 0.011], [-0.020, 0.020], [-0.011, 0.025],
    [0.028, 0.025],
  ],
  // Khớp nối chữ T (thân chính dọc theo Y, nhánh phụ dọc theo +X, khớp với Tshape.stl)
  Tshape: [
    [-0.026, 0.052], [-0.028, 0.050], [-0.028, 0.035], [-0.023, 0.035],
    [-0.023, -0.035], [-0.028, -0.035], [-0.028, -0.050], [-0.026, -0.052],
    [0.010, -0.052], [0.012, -0.050], [0.012, -0.035], [0.007, -0.035],
    [0.007, -0.020], [0.012, -0.015], [0.029, -0.015], [0.029, -0.020],
    [0.044, -0.020], [0.046, -0.018], [0.046, 0.018], [0.044, 0.020],
    [0.029, 0.020], [0.029, 0.015], [0.012, 0.015], [0.007, 0.020],
    [0.007, 0.035], [0.012, 0.035], [0.012, 0.050], [0.010, 0.052],
  ],
  // Khớp chữ thập 4 nhánh có tâm tại (0, 0)
  Xshape: [
    [-0.017, 0.050], [-0.019, 0.048], [-0.019, 0.033], [-0.014, 0.033],
    [-0.014, 0.018], [-0.018, 0.014], [-0.033, 0.014], [-0.033, 0.019],
    [-0.048, 0.019], [-0.050, 0.017], [-0.050, -0.017], [-0.048, -0.019],
    [-0.033, -0.019], [-0.033, -0.014], [-0.018, -0.014], [-0.014, -0.018],
    [-0.014, -0.033], [-0.019, -0.033], [-0.019, -0.048], [-0.017, -0.050],
    [0.017, -0.050], [0.019, -0.048], [0.019, -0.033], [0.014, -0.033],
    [0.014, -0.018], [0.018, -0.014], [0.033, -0.014], [0.033, -0.019],
    [0.048, -0.019], [0.050, -0.017], [0.050, 0.017], [0.048, 0.019],
    [0.033, 0.019], [0.033, 0.014], [0.018, 0.014], [0.014, 0.018],
    [0.014, 0.033], [0.019, 0.033], [0.019, 0.048], [0.017, 0.050],
  ],
};

// Đường nối cổ bích & vệt phản chiếu trụ cho từng loại phôi PVC
const PART_DETAILS = {
  Ishape: {
    seams: [
      [[-0.034, -0.018], [-0.034, 0.018]],
      [[0.034, -0.018], [0.034, 0.018]],
    ],
    highlights: [[[-0.046, -0.004], [0.046, -0.004]]],
  },
  Lshape: {
    seams: [
      [[0.028, 0.028], [0.028, -0.008]],
      [[-0.028, -0.028], [0.008, -0.028]],
    ],
    highlights: [
      [[0.038, 0.014], [-0.014, 0.014]],
      [[-0.014, 0.014], [-0.014, -0.038]],
    ],
  },
  Tshape: {
    seams: [
      [[-0.026, 0.035], [0.010, 0.035]],
      [[-0.026, -0.035], [0.010, -0.035]],
      [[0.029, -0.018], [0.029, 0.018]],
    ],
    highlights: [
      [[-0.011, 0.046], [-0.011, -0.046]],
      [[-0.008, 0.003], [0.040, 0.003]],
    ],
  },
  Xshape: {
    seams: [
      [[-0.033, -0.017], [-0.033, 0.017]],
      [[0.033, -0.017], [0.033, 0.017]],
      [[-0.017, -0.033], [0.017, -0.033]],
      [[-0.017, 0.033], [0.017, 0.033]],
    ],
    highlights: [
      [[-0.044, -0.003], [0.044, -0.003]],
      [[-0.003, -0.044], [-0.003, 0.044]],
    ],
  },
};

const SHORT_CLASS_CODES = {
  Ishape: 'I',
  Lshape: 'L',
  Tshape: 'T',
  Xshape: 'X',
};

function rectsOverlap(a, b, gap = 2) {
  return !(
    a.x + a.w + gap <= b.x ||
    b.x + b.w + gap <= a.x ||
    a.y + a.h + gap <= b.y ||
    b.y + b.h + gap <= a.y
  );
}

function rectOverlapArea(a, b) {
  const ox = Math.max(0, Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x));
  const oy = Math.max(0, Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y));
  return ox * oy;
}

function placeLabelRect(
  bx,
  by,
  bw,
  bh,
  pillW,
  pillH,
  placedRects,
  bounds,
  avoidBoxes = [],
  preferBelow = false
) {
  const minX = bounds.left;
  const maxX = Math.max(minX, bounds.right - pillW);
  const minY = bounds.top;
  const maxY = Math.max(minY, bounds.bottom - pillH);

  const xLeft = clamp(bx, minX, maxX);
  const xCenter = clamp(bx + (bw - pillW) * 0.5, minX, maxX);
  const xRight = clamp(bx + bw - pillW, minX, maxX);

  const step = pillH + 2;
  const candidates = [];
  const push = (x, y) => candidates.push({ x, y, w: pillW, h: pillH });

  const aboveY = by - pillH - 2;
  const belowY = by + bh + 2;

  if (!preferBelow) {
    push(xLeft, aboveY);
    push(xCenter, aboveY);
    push(xLeft, belowY);
    push(xCenter, belowY);
  } else {
    push(xCenter, belowY);
    push(xLeft, belowY);
    push(xCenter, aboveY);
    push(xLeft, aboveY);
  }

  // Đặt nhãn ở hai bên trái/phải của khung bao
  const midY = clamp(by + (bh - pillH) * 0.5, minY, maxY);
  const topSideY = clamp(by, minY, maxY);
  push(bx + bw + 3, midY);
  push(bx + bw + 3, topSideY);
  push(bx - pillW - 3, midY);
  push(bx - pillW - 3, topSideY);

  // Dịch dần theo phương dọc từng bước pillH + 2px
  for (let k = 1; k <= 6; k++) {
    const upY = aboveY - k * step;
    const dnY = belowY + k * step;
    if (!preferBelow) {
      push(xLeft, upY);
      push(xCenter, upY);
      push(xLeft, dnY);
      push(xCenter, dnY);
      push(xRight, upY);
      push(xRight, dnY);
    } else {
      push(xCenter, dnY);
      push(xLeft, dnY);
      push(xCenter, upY);
      push(xLeft, upY);
      push(xRight, dnY);
      push(xRight, upY);
    }
  }

  const inBounds = (r) =>
    r.x >= bounds.left &&
    r.x + r.w <= bounds.right &&
    r.y >= bounds.top &&
    r.y + r.h <= bounds.bottom;

  const valid = candidates.filter(inBounds);

  // Lượt 1: Tránh trùng cả nhãn đã đặt LẪN khung bao các phôi lân cận
  for (const cand of valid) {
    if (
      !placedRects.some((p) => rectsOverlap(cand, p, 2)) &&
      !avoidBoxes.some((b) => rectsOverlap(cand, b, 1))
    ) {
      placedRects.push(cand);
      return cand;
    }
  }

  // Lượt 2: Tránh trùng nhãn đã đặt (cho phép nằm sát mép khung bao phôi khác)
  for (const cand of valid) {
    if (!placedRects.some((p) => rectsOverlap(cand, p, 2))) {
      placedRects.push(cand);
      return cand;
    }
  }

  // Lượt 3: Dự phòng giới hạn trong khung nhìn và tối thiểu hóa diện tích chồng lấn
  const pool =
    valid.length > 0
      ? valid
      : [
          {
            x: xCenter,
            y: clamp(preferBelow ? belowY : aboveY, minY, maxY),
            w: pillW,
            h: pillH,
          },
        ];

  let best = pool[0];
  let bestScore = Infinity;
  for (const cand of pool) {
    let score = 0;
    for (const p of placedRects) score += rectOverlapArea(cand, p);
    for (const b of avoidBoxes) score += rectOverlapArea(cand, b) * 0.1;
    if (score < bestScore) {
      bestScore = score;
      best = cand;
    }
  }

  placedRects.push(best);
  return best;
}

function drawArrow2D(ctx, x0, y0, x1, y1, color, lineWidth = 2) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 2) return;

  const ux = dx / len;
  const uy = dy / len;
  const headLen = Math.min(7, len * 0.38);
  const headHalfW = 3.2;

  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = lineWidth;
  ctx.lineCap = 'round';

  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1 - ux * (headLen * 0.5), y1 - uy * (headLen * 0.5));
  ctx.stroke();

  const bx = x1 - ux * headLen;
  const by = y1 - uy * headLen;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(bx - uy * headHalfW, by + ux * headHalfW);
  ctx.lineTo(bx + uy * headHalfW, by - ux * headHalfW);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

// ---------------------------------------------------------------------------
// Lớp 1: VisionMonitor (Màn hình giám sát Camera 6-DoF)
// ---------------------------------------------------------------------------

export class VisionMonitor {
  /**
   * @param {HTMLCanvasElement} canvasEl - Thẻ #vision-canvas đích
   */
  constructor(canvasEl) {
    this.canvas = canvasEl;
    this.mode = 'pose';
    this._scanPulseStartMs = -1;
    this._lastState = null;
  }

  /**
   * Đặt chế độ hiển thị: 'rgb' | 'mask' | 'pose'.
   * @param {'rgb'|'mask'|'pose'} mode
   */
  setMode(mode) {
    this.mode = VALID_VISION_MODES.has(mode) ? mode : 'pose';
    if (this._lastState) {
      this.render(this._lastState);
    }
  }

  /**
   * Kích hoạt xung tia quét laser màu xanh lơ ngang thùng phôi trong 600ms.
   */
  triggerScanPulse() {
    this._scanPulseStartMs = nowMs();
    if (this._lastState) {
      this.render(this._lastState);
    }
  }

  _getTopBadgeText() {
    const modeLabel =
      this.mode === 'rgb' ? 'ẢNH GỐC' : this.mode === 'mask' ? 'MẶT NẠ' : '6-DoF POSE';
    return `CAM-TRÊN · ${modeLabel}`;
  }

  /**
   * Vẽ luồng camera từ trên cao, mặt nạ phân đoạn, hệ trục 6-DoF & thanh HUD.
   * @param {Object} state
   */
  render(state) {
    this._lastState = state || null;
    const setup = prepareCanvas(this.canvas, 320, 210);
    if (!setup) return;

    const { ctx, width, height } = setup;
    const now = nowMs();

    const hudHeight = 22;
    const padX = 12;
    const padTop = 10;
    const padBottom = hudHeight + 8;
    const availW = Math.max(40, width - padX * 2);
    const availH = Math.max(40, height - padTop - padBottom);

    // Tỉ lệ đẳng hướng ánh xạ thùng [0.27..0.69] x [-0.30..0.30] chính xác không bị méo hình
    const scale = Math.min(availW / BIN_SPAN_Y, availH / BIN_SPAN_X);
    const binW = BIN_SPAN_Y * scale;
    const binH = BIN_SPAN_X * scale;
    const binLeft = (width - binW) * 0.5;
    const binTop = padTop + (availH - binH) * 0.5;
    const binCenterX = binLeft + binW * 0.5;
    const binCenterY = binTop + binH * 0.5;

    const worldToCanvas = (wx, wy) => [
      binCenterX + (wy - BIN_Y_MID) * scale,
      binCenterY + (wx - BIN_X_MID) * scale,
    ];

    this._drawBackdropAndBin(ctx, width, height, binLeft, binTop, binW, binH, worldToCanvas, hudHeight);

    const parts = Array.isArray(state?.parts) ? state.parts : [];
    const totalCount = parts.length > 0 ? parts.length : 8;
    const inBinParts = parts.filter((p) => p && p.inBin === true);

    // Vẽ các phôi nền trước để phôi mục tiêu đang gắp luôn hiển thị đè rõ nét bên trên
    const orderedParts = [...inBinParts].sort((a, b) => {
      const aT = a.isTarget ? 1 : 0;
      const bT = b.isTarget ? 1 : 0;
      return aT - bT;
    });

    const overlayItems = [];
    for (const part of orderedParts) {
      const item = this._drawPart(ctx, part, scale, worldToCanvas, now);
      if (item) overlayItems.push(item);
    }

    if (overlayItems.length > 0) {
      const labelBounds = {
        left: Math.max(4, binLeft - 4),
        right: Math.min(width - 4, binLeft + binW + 4),
        top: Math.max(4, binTop - 4),
        bottom: Math.min(height - hudHeight - 4, binTop + binH + 4),
      };
      this._drawPartLabels(ctx, overlayItems, inBinParts.length, labelBounds);
    }

    this._drawScanPulse(ctx, binLeft, binTop, binW, binH, now);
    this._drawHudOverlays(ctx, width, height, hudHeight, inBinParts.length, totalCount, state?.scanTimeMs);
  }

  _drawBackdropAndBin(ctx, width, height, binLeft, binTop, binW, binH, worldToCanvas, hudHeight) {
    // Khung nền tối của cảm biến
    ctx.fillStyle = '#060b16';
    ctx.fillRect(0, 0, width, height);

    // Viền nhựa ngoài của thùng chứa phôi
    const rimPad = 6;
    roundedRectPath(ctx, binLeft - rimPad, binTop - rimPad, binW + rimPad * 2, binH + rimPad * 2, 7);
    ctx.fillStyle = '#0f1b2e';
    ctx.fill();
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.30)';
    ctx.lineWidth = 1.2;
    ctx.stroke();

    // Đáy thùng bên trong với hiệu ứng dải sáng công nghiệp từ trên cao
    roundedRectPath(ctx, binLeft, binTop, binW, binH, 4);
    const floorGrad = ctx.createRadialGradient(
      binLeft + binW * 0.5,
      binTop + binH * 0.48,
      10,
      binLeft + binW * 0.5,
      binTop + binH * 0.5,
      Math.max(binW, binH) * 0.72
    );
    floorGrad.addColorStop(0, '#0d203a');
    floorGrad.addColorStop(1, '#071120');
    ctx.fillStyle = floorGrad;
    ctx.fill();

    // Viền xanh dương mảnh của thành trong thùng
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.48)';
    ctx.lineWidth = 1.25;
    ctx.stroke();

    // Lưới hiệu chuẩn được cắt gọn trong lòng thùng
    ctx.save();
    roundedRectPath(ctx, binLeft, binTop, binW, binH, 4);
    ctx.clip();

    ctx.strokeStyle = 'rgba(56, 189, 248, 0.08)';
    ctx.lineWidth = 1;
    for (let wy = -0.24; wy <= 0.241; wy += 0.06) {
      const [gx] = worldToCanvas(BIN_X_MID, wy);
      ctx.beginPath();
      ctx.moveTo(gx, binTop);
      ctx.lineTo(gx, binTop + binH);
      ctx.stroke();
    }
    for (let wx = 0.30; wx <= 0.661; wx += 0.06) {
      const [, gy] = worldToCanvas(wx, BIN_Y_MID);
      ctx.beginPath();
      ctx.moveTo(binLeft, gy);
      ctx.lineTo(binLeft + binW, gy);
      ctx.stroke();
    }

    // Tâm chữ thập căn chỉnh tại (0.48, 0.0)
    const [cx, cy] = worldToCanvas(BIN_X_MID, BIN_Y_MID);
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.28)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - 12, cy);
    ctx.lineTo(cx - 4, cy);
    ctx.moveTo(cx + 4, cy);
    ctx.lineTo(cx + 12, cy);
    ctx.moveTo(cx, cy - 12);
    ctx.lineTo(cx, cy - 4);
    ctx.moveTo(cx, cy + 4);
    ctx.lineTo(cx, cy + 12);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(cx, cy, 4, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();

    // Góc định khung thị giác của camera
    const bLen = 10;
    const bx0 = binLeft - rimPad - 2;
    const by0 = binTop - rimPad - 2;
    const bx1 = binLeft + binW + rimPad + 2;
    const by1 = Math.min(height - hudHeight - 2, binTop + binH + rimPad + 2);

    ctx.strokeStyle = 'rgba(56, 189, 248, 0.62)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    // Góc trên-trái
    ctx.moveTo(bx0, by0 + bLen); ctx.lineTo(bx0, by0); ctx.lineTo(bx0 + bLen, by0);
    // Góc trên-phải
    ctx.moveTo(bx1 - bLen, by0); ctx.lineTo(bx1, by0); ctx.lineTo(bx1, by0 + bLen);
    // Góc dưới-trái
    ctx.moveTo(bx0, by1 - bLen); ctx.lineTo(bx0, by1); ctx.lineTo(bx0 + bLen, by1);
    // Góc dưới-phải
    ctx.moveTo(bx1 - bLen, by1); ctx.lineTo(bx1, by1); ctx.lineTo(bx1, by1 - bLen);
    ctx.stroke();
  }

  _drawPart(ctx, part, scale, worldToCanvas, now) {
    const px = Number.isFinite(part.pos?.[0]) ? part.pos[0] : BIN_X_MID;
    const py = Number.isFinite(part.pos?.[1]) ? part.pos[1] : BIN_Y_MID;
    const yaw = Number.isFinite(part.yawRad) ? part.yawRad : 0;

    const cosY = Math.cos(yaw);
    const sinY = Math.sin(yaw);
    const localToCanvas = (lx, ly) => {
      const wx = px + lx * cosY - ly * sinY;
      const wy = py + lx * sinY + ly * cosY;
      return worldToCanvas(wx, wy);
    };

    const shapeKey = PART_POLYGONS[part.name] ? part.name : 'Ishape';
    const poly = PART_POLYGONS[shapeKey];
    const details = PART_DETAILS[shapeKey];

    // Biến đổi các đỉnh biên dạng và tính khung bao sát nhất
    let minX = Infinity;
    let minY = Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;
    const pts = poly.map(([lx, ly]) => {
      const [sx, sy] = localToCanvas(lx, ly);
      if (sx < minX) minX = sx;
      if (sy < minY) minY = sy;
      if (sx > maxX) maxX = sx;
      if (sy > maxY) maxY = sy;
      return [sx, sy];
    });

    const traceSilhouette = (offsetX = 0, offsetY = 0) => {
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const x = pts[i][0] + offsetX;
        const y = pts[i][1] + offsetY;
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.closePath();
    };

    const [centerX, centerY] = worldToCanvas(px, py);

    // 1. Hình ảnh ống nối PVC đổ bóng chân thực (nền ảnh camera gốc ở mọi chế độ)
    traceSilhouette(1.5, 2.5);
    ctx.fillStyle = 'rgba(0, 0, 0, 0.55)';
    ctx.fill();

    const pvcGrad = ctx.createLinearGradient(minX, minY, maxX, maxY);
    pvcGrad.addColorStop(0, '#eef2f6');
    pvcGrad.addColorStop(0.5, '#cbd5e1');
    pvcGrad.addColorStop(1, '#8c9bae');
    traceSilhouette();
    ctx.fillStyle = pvcGrad;
    ctx.fill();
    ctx.strokeStyle = '#475569';
    ctx.lineWidth = 1;
    ctx.stroke();

    // Đường nối cổ bích và vệt phản chiếu trụ
    if (details) {
      ctx.save();
      ctx.strokeStyle = 'rgba(71, 85, 105, 0.65)';
      ctx.lineWidth = 1;
      for (const [a, b] of details.seams) {
        const [x0, y0] = localToCanvas(a[0], a[1]);
        const [x1, y1] = localToCanvas(b[0], b[1]);
        ctx.beginPath();
        ctx.moveTo(x0, y0);
        ctx.lineTo(x1, y1);
        ctx.stroke();
      }
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.5)';
      ctx.lineWidth = 1.6;
      ctx.lineCap = 'round';
      for (const [a, b] of details.highlights) {
        const [x0, y0] = localToCanvas(a[0], a[1]);
        const [x1, y1] = localToCanvas(b[0], b[1]);
        ctx.beginPath();
        ctx.moveTo(x0, y0);
        ctx.lineTo(x1, y1);
        ctx.stroke();
      }
      ctx.restore();
    }

    if (this.mode === 'rgb') {
      return null;
    }

    // 2. Lớp phủ phân đoạn Mask R-CNN & khung bao ('mask' và 'pose')
    const baseColor = part.isNg ? NG_COLOR : (CLASS_COLORS[shapeKey] || '#38bdf8');
    const maskAlpha = this.mode === 'mask' ? 0.40 : 0.32;

    traceSilhouette();
    ctx.fillStyle = hexToRgba(baseColor, maskAlpha);
    ctx.fill();
    ctx.strokeStyle = baseColor;
    ctx.lineWidth = part.isTarget ? 1.8 : 1.3;
    ctx.stroke();

    const pad = 4;
    const bx = minX - pad;
    const by = minY - pad;
    const bw = maxX - minX + pad * 2;
    const bh = maxY - minY + pad * 2;

    ctx.save();
    if (part.isTarget) {
      const pulse = 0.55 + 0.45 * Math.sin(now * 0.0085);
      ctx.strokeStyle = part.isNg ? NG_COLOR : TARGET_ACCENT;
      ctx.lineWidth = 2.0;
      ctx.shadowColor = part.isNg ? NG_COLOR : TARGET_ACCENT;
      ctx.shadowBlur = 8 * pulse;
      ctx.strokeRect(bx, by, bw, bh);

      // Các vạch đánh dấu góc quanh phôi mục tiêu đang được chọn gắp
      ctx.shadowBlur = 0;
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1.5;
      const t = 5;
      ctx.beginPath();
      ctx.moveTo(bx, by + t); ctx.lineTo(bx, by); ctx.lineTo(bx + t, by);
      ctx.moveTo(bx + bw - t, by); ctx.lineTo(bx + bw, by); ctx.lineTo(bx + bw, by + t);
      ctx.moveTo(bx, by + bh - t); ctx.lineTo(bx, by + bh); ctx.lineTo(bx + t, by + bh);
      ctx.moveTo(bx + bw - t, by + bh); ctx.lineTo(bx + bw, by + bh); ctx.lineTo(bx + bw, by + bh - t);
      ctx.stroke();
    } else {
      ctx.strokeStyle = hexToRgba(baseColor, 0.85);
      ctx.lineWidth = 1.1;
      if (!part.isNg) ctx.setLineDash([4, 3]);
      ctx.strokeRect(bx, by, bw, bh);
    }
    ctx.restore();

    // 3. Hệ trục tọa độ cục bộ 6-DoF (chỉ hiện ở chế độ 'pose')
    if (this.mode === 'pose') {
      const axisLenM = Math.max(0.032, 16 / Math.max(scale, 1));
      const [xEndX, xEndY] = localToCanvas(axisLenM, 0);
      const [yEndX, yEndY] = localToCanvas(0, axisLenM);

      // Trục X (Đỏ), Trục Y (Xanh lá), Tâm trục Z (Xanh dương)
      drawArrow2D(ctx, centerX, centerY, xEndX, xEndY, '#ef4444', 2);
      drawArrow2D(ctx, centerX, centerY, yEndX, yEndY, '#22c55e', 2);

      ctx.save();
      ctx.beginPath();
      ctx.arc(centerX, centerY, 3.1, 0, Math.PI * 2);
      ctx.fillStyle = '#3b82f6';
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.restore();
    }

    return { part, shapeKey, baseColor, bx, by, bw, bh, centerX, centerY, yaw };
  }

  _drawPartLabels(ctx, items, inBinCount, labelBounds) {
    // Khởi tạo vùng giữ chỗ cho nhãn CAM-TRÊN ở góc trên-trái để không bị nhãn phôi đè lên
    const badgeText = this._getTopBadgeText();
    ctx.save();
    ctx.font = '600 8.5px "JetBrains Mono", Consolas, monospace';
    const topBadgeW = ctx.measureText(badgeText).width + 18;
    ctx.restore();

    const placedRects = [{ x: 8, y: 6, w: topBadgeW, h: 14 }];

    // Đặt nhãn cho phôi mục tiêu trước, sau đó sắp xếp các phôi còn lại từ trên xuống dưới
    const sorted = [...items].sort((a, b) => {
      const aT = a.part.isTarget ? 0 : 1;
      const bT = b.part.isTarget ? 0 : 1;
      if (aT !== bT) return aT - bT;
      return a.by - b.by || a.bx - b.bx;
    });

    const bboxRects = items.map((it) => ({
      item: it,
      x: it.bx,
      y: it.by,
      w: it.bw,
      h: it.bh,
    }));

    const yawToPlace = [];

    for (const item of sorted) {
      const { part, shapeKey, baseColor, bx, by, bw, bh } = item;
      const rawConf = Number.isFinite(part.conf) ? part.conf : 0.984;
      const pct = rawConf <= 1.0 ? rawConf * 100 : rawConf;
      const useCompact = inBinCount >= 4 && !part.isTarget;
      const shortCode =
        SHORT_CLASS_CODES[shapeKey] || (part.label || part.name || 'P').charAt(0).toUpperCase();

      const labelStr = part.isNg
        ? (useCompact ? 'NG!' : 'LỖI NG')
        : useCompact
          ? `${shortCode} ${Math.round(pct)}%`
          : `${part.label || part.name} ${pct.toFixed(1)}%`;

      ctx.save();
      ctx.font = '600 9px "JetBrains Mono", Consolas, monospace';
      const textW = ctx.measureText(labelStr).width;
      const pillW = textW + 8;
      const pillH = 13;

      const avoidBoxes = bboxRects.filter((r) => r.item !== item);
      const rect = placeLabelRect(
        bx,
        by,
        bw,
        bh,
        pillW,
        pillH,
        placedRects,
        labelBounds,
        avoidBoxes,
        false
      );

      // Vẽ đường dẫn mảnh nếu nhãn bị đẩy ra xa khung bao của nó
      const anchorX = clamp(rect.x + rect.w * 0.5, bx, bx + bw);
      const anchorY = clamp(rect.y + rect.h * 0.5, by, by + bh);
      const pillCx = rect.x + rect.w * 0.5;
      const pillCy = rect.y + rect.h * 0.5;
      if (Math.hypot(pillCx - anchorX, pillCy - anchorY) > pillH + 10) {
        ctx.strokeStyle = hexToRgba(part.isTarget && !part.isNg ? TARGET_ACCENT : baseColor, 0.55);
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(pillCx, pillCy);
        ctx.lineTo(anchorX, anchorY);
        ctx.stroke();
      }

      roundedRectPath(ctx, rect.x, rect.y, rect.w, rect.h, 3);
      ctx.fillStyle = part.isNg ? 'rgba(127, 29, 29, 0.92)' : 'rgba(15, 23, 42, 0.90)';
      ctx.fill();
      ctx.strokeStyle = part.isTarget && !part.isNg ? TARGET_ACCENT : baseColor;
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.fillStyle = part.isNg ? '#fecaca' : '#f8fafc';
      ctx.textBaseline = 'middle';
      ctx.fillText(labelStr, rect.x + 4, rect.y + rect.h * 0.5 + 0.5);
      ctx.restore();

      if (this.mode === 'pose') {
        yawToPlace.push(item);
      }
    }

    // Đặt nhãn góc xoay yaw gọn nhẹ sau nhãn lớp chính để tránh va chạm nhau
    for (const item of yawToPlace) {
      const { bx, by, bw, bh, yaw } = item;
      const yawDeg = Math.round((yaw * 180) / Math.PI);
      const yawText = `${yawDeg >= 0 ? '+' : ''}${yawDeg}°`;

      ctx.save();
      ctx.font = '600 8.5px "JetBrains Mono", Consolas, monospace';
      const yw = ctx.measureText(yawText).width + 6;
      const yh = 11;
      const avoidBoxes = bboxRects.filter((r) => r.item !== item);
      const yRect = placeLabelRect(
        bx,
        by,
        bw,
        bh,
        yw,
        yh,
        placedRects,
        labelBounds,
        avoidBoxes,
        true
      );

      roundedRectPath(ctx, yRect.x, yRect.y, yRect.w, yRect.h, 2.5);
      ctx.fillStyle = 'rgba(2, 6, 23, 0.85)';
      ctx.fill();
      ctx.fillStyle = '#cbd5e1';
      ctx.textBaseline = 'middle';
      ctx.fillText(yawText, yRect.x + 3, yRect.y + yRect.h * 0.5 + 0.5);
      ctx.restore();
    }
  }

  _drawScanPulse(ctx, binLeft, binTop, binW, binH, now) {
    if (this._scanPulseStartMs < 0) return;

    const elapsed = now - this._scanPulseStartMs;
    if (elapsed < 0 || elapsed > SCAN_PULSE_DURATION_MS) {
      this._scanPulseStartMs = -1;
      return;
    }

    const t = elapsed / SCAN_PULSE_DURATION_MS;
    const beamY = binTop + t * binH;
    const trailH = 26;

    ctx.save();
    roundedRectPath(ctx, binLeft, binTop, binW, binH, 4);
    ctx.clip();

    const grad = ctx.createLinearGradient(0, beamY - trailH, 0, beamY + 4);
    grad.addColorStop(0, 'rgba(34, 211, 238, 0)');
    grad.addColorStop(0.75, 'rgba(34, 211, 238, 0.28)');
    grad.addColorStop(0.95, 'rgba(52, 211, 153, 0.45)');
    grad.addColorStop(1, 'rgba(34, 211, 238, 0)');
    ctx.fillStyle = grad;
    ctx.fillRect(binLeft, beamY - trailH, binW, trailH + 4);

    ctx.strokeStyle = '#67e8f9';
    ctx.lineWidth = 2;
    ctx.shadowColor = '#22d3ee';
    ctx.shadowBlur = 8;
    ctx.beginPath();
    ctx.moveTo(binLeft, beamY);
    ctx.lineTo(binLeft + binW, beamY);
    ctx.stroke();
    ctx.restore();
  }

  _drawHudOverlays(ctx, width, height, hudHeight, inBinCount, totalCount, scanTimeMs) {
    // Nhãn trạng thái cảm biến trực tiếp ở góc trên-trái
    const badgeText = this._getTopBadgeText();

    ctx.save();
    ctx.font = '600 8.5px "JetBrains Mono", Consolas, monospace';
    const bw = ctx.measureText(badgeText).width + 18;
    roundedRectPath(ctx, 8, 6, bw, 14, 3);
    ctx.fillStyle = 'rgba(6, 11, 22, 0.78)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.35)';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(15, 13, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = '#10b981';
    ctx.fill();

    ctx.fillStyle = '#e2e8f0';
    ctx.textBaseline = 'middle';
    ctx.fillText(badgeText, 21, 13.5);

    // Dải thanh thông số HUD bán trong suốt ở cạnh dưới
    const hudY = height - hudHeight;
    ctx.fillStyle = 'rgba(6, 11, 22, 0.86)';
    ctx.fillRect(0, hudY, width, hudHeight);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.25)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, hudY);
    ctx.lineTo(width, hudY);
    ctx.stroke();

    const inferMs = Number.isFinite(scanTimeMs) ? Math.max(0, Math.round(scanTimeMs)) : 14;
    const hudText = `Pose Mask R-CNN 6-DoF · 640×480 · Trong thùng: ${inBinCount}/${totalCount} · ${inferMs}ms`;

    ctx.font = '500 9px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(hudText, width * 0.5, hudY + hudHeight * 0.5 + 0.5, width - 10);
    ctx.restore();
  }
}

// ---------------------------------------------------------------------------
// Lớp 2: TelemetryCharts (Đồ thị góc khớp & vận tốc TOPP-RA)
// ---------------------------------------------------------------------------

export class TelemetryCharts {
  /**
   * @param {HTMLCanvasElement} jointCanvasEl - Thẻ #chart-joints đích
   * @param {HTMLCanvasElement} velCanvasEl   - Thẻ #chart-velocity đích
   */
  constructor(jointCanvasEl, velCanvasEl) {
    this.jointCanvas = jointCanvasEl;
    this.velCanvas = velCanvasEl;
  }

  /**
   * Vẽ lịch sử góc khớp cuộn theo thời gian (J1..J6 theo độ).
   * @param {Array<Array<number>>} qHistoryDeg
   * @param {number} [maxPoints=180]
   */
  renderJointHistory(qHistoryDeg, maxPoints = 180) {
    const setup = prepareCanvas(this.jointCanvas, 310, 150);
    if (!setup) return;

    const { ctx, width, height } = setup;
    const limit = Math.max(2, Number.isFinite(maxPoints) ? Math.floor(maxPoints) : 180);
    const history = Array.isArray(qHistoryDeg)
      ? qHistoryDeg.slice(-limit)
      : [];

    // Nền đồ thị
    ctx.fillStyle = '#0b1120';
    ctx.fillRect(0, 0, width, height);

    const plotLeft = 34;
    const plotRight = width - 10;
    const plotTop = 22;
    const plotBottom = height - 10;
    const plotW = Math.max(20, plotRight - plotLeft);
    const plotH = Math.max(20, plotBottom - plotTop);

    const degToY = (deg) => plotTop + ((180 - clamp(deg, -180, 180)) / 360) * plotH;

    // Đường lưới chia độ theo phương ngang
    const ticks = [180, 90, 0, -90, -180];
    ctx.save();
    ctx.font = '500 8.5px "JetBrains Mono", Consolas, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';

    for (const deg of ticks) {
      const y = degToY(deg);
      ctx.beginPath();
      ctx.moveTo(plotLeft, y);
      ctx.lineTo(plotRight, y);
      if (deg === 0) {
        ctx.setLineDash([]);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.32)';
      } else {
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.12)';
      }
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.fillStyle = deg === 0 ? '#94a3b8' : '#64748b';
      const label = deg > 0 ? `+${deg}°` : `${deg}°`;
      ctx.fillText(label, plotLeft - 4, y);
    }

    // Đường con trỏ thời gian thực mảnh ở mép phải
    ctx.setLineDash([]);
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.25)';
    ctx.beginPath();
    ctx.moveTo(plotRight, plotTop);
    ctx.lineTo(plotRight, plotBottom);
    ctx.stroke();
    ctx.restore();

    // Hàng chú thích gọn phía trên (J1..J6)
    ctx.save();
    ctx.font = '600 9px "JetBrains Mono", Consolas, monospace';
    ctx.textBaseline = 'middle';
    const legendSlotW = (width - 16) / 6;
    for (let j = 0; j < 6; j++) {
      const lx = 10 + j * legendSlotW;
      const ly = 11;
      ctx.strokeStyle = JOINT_COLORS[j];
      ctx.lineWidth = 2.4;
      ctx.lineCap = 'round';
      ctx.beginPath();
      ctx.moveTo(lx, ly);
      ctx.lineTo(lx + 10, ly);
      ctx.stroke();

      ctx.fillStyle = '#cbd5e1';
      ctx.fillText(`J${j + 1}`, lx + 14, ly + 0.5);
    }
    ctx.restore();

    const n = history.length;
    if (n === 0) {
      ctx.save();
      ctx.font = '500 10px "JetBrains Mono", Consolas, monospace';
      ctx.fillStyle = '#475569';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('Đang chờ dữ liệu góc khớp...', plotLeft + plotW * 0.5, plotTop + plotH * 0.5);
      ctx.restore();
      return;
    }

    // Tọa độ X neo theo mép phải (an toàn khi n === 1, không phát sinh NaN)
    const stepX = plotW / Math.max(1, limit - 1);
    const xAt = (idx) => plotRight - (n - 1 - idx) * stepX;

    // Vẽ đường cong mượt cho các khớp J1..J6 và chấm đánh dấu tại mép phải
    for (let j = 0; j < 6; j++) {
      const color = JOINT_COLORS[j];
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.55;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';

      let started = false;
      let lastX = plotRight;
      let lastY = null;

      ctx.beginPath();
      for (let i = 0; i < n; i++) {
        const sample = history[i];
        const deg = sample && sample[j];
        if (!Number.isFinite(deg)) {
          started = false;
          continue;
        }
        const x = xAt(i);
        const y = degToY(deg);
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
        lastX = x;
        lastY = y;
      }
      if (n >= 2) {
        ctx.stroke();
      }

      if (lastY !== null) {
        ctx.beginPath();
        ctx.arc(lastX, lastY, 2.7, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = '#0b1120';
        ctx.lineWidth = 1;
        ctx.stroke();
      }
      ctx.restore();
    }
  }

  /**
   * Vẽ 6 cột vận tốc khớp dọc |q̇1|..|q̇6| so với ngưỡng TOPP-RA + nhãn tốc độ TCP.
   * @param {Array<number>} qdRadS
   * @param {number} tcpSpeedMS
   * @param {number} [velLimit=2.4166]
   */
  renderVelocityBars(qdRadS, tcpSpeedMS, velLimit = 2.4166) {
    const setup = prepareCanvas(this.velCanvas, 310, 135);
    if (!setup) return;

    const { ctx, width, height } = setup;
    const limit = Number.isFinite(velLimit) && velLimit > 0 ? velLimit : 2.4166;
    const speeds = new Array(6);
    let maxBar = 0;
    for (let j = 0; j < 6; j++) {
      const raw = qdRadS && qdRadS[j];
      const mag = Number.isFinite(raw) ? Math.abs(raw) : 0;
      speeds[j] = mag;
      if (mag > maxBar) maxBar = mag;
    }

    const tcpSpeed = Number.isFinite(tcpSpeedMS) ? Math.max(0, tcpSpeedMS) : 0;

    // Nền đồ thị
    ctx.fillStyle = '#0b1120';
    ctx.fillRect(0, 0, width, height);

    const plotLeft = 26;
    const plotRight = width - 10;
    const plotTop = 26;
    const plotBottom = height - 18;
    const plotW = Math.max(40, plotRight - plotLeft);
    const plotH = Math.max(20, plotBottom - plotTop);

    const yMax = Math.max(limit * 1.18, maxBar * 1.12, 2.85);
    const velToY = (v) => plotBottom - (clamp(v, 0, yMax) / yMax) * plotH;

    // Tiêu đề đồ thị
    ctx.save();
    ctx.font = '600 9px "JetBrains Mono", Consolas, monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.textBaseline = 'middle';
    ctx.fillText('VẬN TỐC KHỚP |q̇| (rad/s)', 8, 12);

    // Nhãn hiển thị tốc độ TCP ở góc trên-phải
    const tcpText = `TCP: ${tcpSpeed.toFixed(2)} m/s`;
    const badgeW = ctx.measureText(tcpText).width + 12;
    const badgeX = width - badgeW - 8;
    roundedRectPath(ctx, badgeX, 4, badgeW, 16, 4);
    ctx.fillStyle = 'rgba(15, 23, 42, 0.95)';
    ctx.fill();
    ctx.strokeStyle = tcpSpeed > 1.1 ? 'rgba(251, 191, 36, 0.65)' : 'rgba(56, 189, 248, 0.5)';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.fillStyle = tcpSpeed > 1.1 ? '#fbbf24' : '#38bdf8';
    ctx.textAlign = 'center';
    ctx.fillText(tcpText, badgeX + badgeW * 0.5, 12.5);
    ctx.restore();

    // Đường lưới chia trục Y theo phương ngang
    ctx.save();
    ctx.font = '500 8.5px "JetBrains Mono", Consolas, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of [0, 1, 2]) {
      const y = velToY(v);
      ctx.beginPath();
      ctx.moveTo(plotLeft, y);
      ctx.lineTo(plotRight, y);
      ctx.strokeStyle = v === 0 ? 'rgba(148, 163, 184, 0.30)' : 'rgba(148, 163, 184, 0.12)';
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.fillStyle = '#64748b';
      ctx.fillText(String(v), plotLeft - 4, y);
    }
    ctx.restore();

    // Các cột vận tốc cho J1..J6
    const slotW = plotW / 6;
    const barW = Math.min(26, slotW * 0.56);

    for (let j = 0; j < 6; j++) {
      const mag = speeds[j];
      const cx = plotLeft + (j + 0.5) * slotW;
      const bx = cx - barW * 0.5;
      const barTop = velToY(mag);
      const barH = Math.max(0, plotBottom - barTop);

      // Rãnh nền mờ của cột
      roundedRectPath(ctx, bx, plotTop, barW, plotH, 3);
      ctx.fillStyle = 'rgba(30, 41, 59, 0.38)';
      ctx.fill();

      // Đổi màu động xanh lá -> vàng cam -> đỏ khi vận tốc tiệm cận giới hạn velLimit
      const ratio = clamp(mag / limit, 0, 1);
      const barColor =
        ratio < 0.55
          ? lerpColorHex('#10b981', '#f59e0b', ratio / 0.55)
          : lerpColorHex('#f59e0b', '#ef4444', (ratio - 0.55) / 0.45);

      if (barH > 0.5) {
        roundedRectPath(ctx, bx, barTop, barW, barH, Math.min(3, barH * 0.5));
        ctx.fillStyle = barColor;
        ctx.fill();
      }

      // Giá trị số vận tốc phía trên cột
      ctx.save();
      ctx.font = '500 8.5px "JetBrains Mono", Consolas, monospace';
      ctx.fillStyle = ratio >= 0.85 ? '#fca5a5' : '#cbd5e1';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'bottom';
      const valY = Math.max(plotTop + 9, barTop - 2);
      ctx.fillText(mag.toFixed(2), cx, valY);

      // Nhãn khớp trên trục X
      ctx.fillStyle = '#94a3b8';
      ctx.textBaseline = 'top';
      ctx.fillText(`J${j + 1}`, cx, plotBottom + 4);
      ctx.restore();
    }

    // Đường gạch đứt màu đỏ biểu diễn ngưỡng vận tốc TOPP-RA
    const limitY = velToY(limit);
    ctx.save();
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.4;
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    ctx.moveTo(plotLeft, limitY);
    ctx.lineTo(plotRight, limitY);
    ctx.stroke();
    ctx.setLineDash([]);

    const limitLabel = `Ngưỡng TOPP-RA ${limit.toFixed(2)} rad/s`;
    ctx.font = '600 8.5px "JetBrains Mono", Consolas, monospace';
    const lw = ctx.measureText(limitLabel).width + 8;
    const lx = plotRight - lw - 2;
    const ly = Math.max(plotTop, limitY - 13);
    roundedRectPath(ctx, lx, ly, lw, 11, 2.5);
    ctx.fillStyle = 'rgba(11, 17, 32, 0.88)';
    ctx.fill();
    ctx.fillStyle = '#f87171';
    ctx.textBaseline = 'middle';
    ctx.fillText(limitLabel, lx + 4, ly + 5.5);
    ctx.restore();
  }
}
