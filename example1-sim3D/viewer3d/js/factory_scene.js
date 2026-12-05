import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

export const PART_COLORS = {
  Ishape: 0x38bdf8,
  Lshape: 0xfb923c,
  Tshape: 0x34d399,
  Xshape: 0xf43f5e
};

export const CAM_PRESETS = {
  overview: { pos: [2.08, -1.78, 1.38], target: [0.20, 0.02, -0.02] },
  bin:      { pos: [1.05, -0.58, 0.56], target: [0.48, 0.00, -0.04] },
  table:    { pos: [0.98,  0.45, 0.58], target: [0.18, 0.68, -0.05] },
  top:      { pos: [0.35,  0.10, 2.05], target: [0.35, 0.10, -0.05] },
  plc:      { pos: [-1.08, -1.90, 0.78], target: [-0.76, -0.58, 0.12] },
  ng:       { pos: [0.78, -1.18, 0.48], target: [0.22, -0.58, -0.05] }
};

const LINK_SPECS = [
  { file: 'base.stl',            color: 0xb8c4d4, metal: 0.50, rough: 0.35 },
  { file: 'shoulder.stl',        color: 0xd4dde8, metal: 0.45, rough: 0.32 },
  { file: 'upperarm.stl',        color: 0xdbe3ee, metal: 0.45, rough: 0.30 },
  { file: 'forearm.stl',         color: 0xdbe3ee, metal: 0.45, rough: 0.30 },
  { file: 'wrist1.stl',          color: 0xc2cedd, metal: 0.50, rough: 0.32 },
  { file: 'wrist2.stl',          color: 0xc2cedd, metal: 0.50, rough: 0.32 },
  { file: 'wrist3.stl',          color: 0x94a3b8, metal: 0.60, rough: 0.28 },
  { file: 'IO_coupling_MW.STL',  color: 0x334155, metal: 0.55, rough: 0.40 },
  { file: 'Epick_MW_2.STL',      color: 0x475569, metal: 0.50, rough: 0.38 },
  { file: 'extention_tube.stl',  color: 0xe2e8f0, metal: 0.70, rough: 0.22 },
  { file: 'bellow_small.stl',    color: 0x0ea5e9, metal: 0.15, rough: 0.55 }
];

const DEFAULT_PART_NAMES = [
  'Ishape', 'Ishape', 'Xshape', 'Xshape',
  'Lshape', 'Lshape', 'Tshape', 'Tshape'
];

const MAX_TRAIL_POINTS = 140;

const NG_TRAY_SLOTS = [
  [0.16, -0.63, -0.058],
  [0.22, -0.63, -0.058],
  [0.28, -0.63, -0.058],
  [0.16, -0.53, -0.058],
  [0.22, -0.53, -0.058],
  [0.28, -0.53, -0.058]
];

function makeCanvasTexture(width, height, drawFn, { repeatX = 1, repeatY = 1 } = {}) {
  if (typeof document === 'undefined') return null;
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext('2d');
  drawFn(ctx, width, height);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  if (repeatX !== 1 || repeatY !== 1) {
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(repeatX, repeatY);
  }
  tex.needsUpdate = true;
  return tex;
}

function createFloorTileTexture() {
  return makeCanvasTexture(256, 256, (ctx, w, h) => {
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 2;
    ctx.strokeRect(1, 1, w - 2, h - 2);
    ctx.strokeStyle = 'rgba(51, 65, 85, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(w / 2, 0);
    ctx.lineTo(w / 2, h);
    ctx.moveTo(0, h / 2);
    ctx.lineTo(w, h / 2);
    ctx.stroke();
  }, { repeatX: 14, repeatY: 14 });
}

function createHazardStripeTexture(repeatCount = 18) {
  return makeCanvasTexture(128, 64, (ctx, w, h) => {
    ctx.fillStyle = '#111827';
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = '#facc15';
    for (let x = -h; x < w + h; x += 48) {
      ctx.beginPath();
      ctx.moveTo(x, h);
      ctx.lineTo(x + 24, h);
      ctx.lineTo(x + 24 + h, 0);
      ctx.lineTo(x + h, 0);
      ctx.closePath();
      ctx.fill();
    }
  }, { repeatX: repeatCount, repeatY: 1 });
}

function createZonePlaqueTexture(title, subtitle, accentHex) {
  return makeCanvasTexture(512, 128, (ctx, w, h) => {
    ctx.fillStyle = 'rgba(15, 23, 42, 0.92)';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = accentHex;
    ctx.lineWidth = 5;
    ctx.strokeRect(4, 4, w - 8, h - 8);

    ctx.fillStyle = accentHex;
    ctx.fillRect(14, 18, 10, h - 36);

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 28px Consolas, "Segoe UI", sans-serif';
    ctx.textBaseline = 'middle';
    ctx.fillText(title, 38, 48, w - 54);

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 18px Consolas, "Segoe UI", sans-serif';
    ctx.fillText(subtitle, 38, 90, w - 54);
  });
}

function createCabinetDoorTexture() {
  return makeCanvasTexture(256, 512, (ctx, w, h) => {
    ctx.fillStyle = '#293548';
    ctx.fillRect(0, 0, w, h);

    // Viền chìm tinh tế quanh cửa tủ
    ctx.strokeStyle = '#475569';
    ctx.lineWidth = 4;
    ctx.strokeRect(10, 10, w - 20, h - 20);

    // Bảng tên phía trên cửa tủ điều khiển
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(28, 30, w - 56, 52);
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.strokeRect(28, 30, w - 56, 52);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#e2e8f0';
    ctx.font = 'bold 16px Consolas, "Segoe UI", sans-serif';
    ctx.fillText('TỦ ĐIỀU KHIỂN UR5e', w / 2, 48, w - 68);
    ctx.fillStyle = '#38bdf8';
    ctx.font = 'bold 12px Consolas, "Segoe UI", sans-serif';
    ctx.fillText('PLC · SERVO · NGUỒN 24V', w / 2, 69, w - 68);
    ctx.textAlign = 'left';
    ctx.textBaseline = 'alphabetic';

    // Biểu tượng tam giác cảnh báo điện áp cao
    ctx.fillStyle = '#facc15';
    ctx.beginPath();
    ctx.moveTo(w / 2, 125);
    ctx.lineTo(w / 2 + 44, 200);
    ctx.lineTo(w / 2 - 44, 200);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = '#111827';
    ctx.lineWidth = 4;
    ctx.stroke();

    // Tia sét bên trong tam giác cảnh báo
    ctx.fillStyle = '#111827';
    ctx.beginPath();
    ctx.moveTo(w / 2 + 4, 144);
    ctx.lineTo(w / 2 - 11, 170);
    ctx.lineTo(w / 2 + 1, 170);
    ctx.lineTo(w / 2 - 6, 192);
    ctx.lineTo(w / 2 + 13, 164);
    ctx.lineTo(w / 2 + 1, 164);
    ctx.closePath();
    ctx.fill();

    ctx.fillStyle = '#facc15';
    ctx.font = 'bold 14px Consolas, monospace';
    ctx.textAlign = 'center';
    ctx.fillText('400V / 24VDC', w / 2, 224);
    ctx.textAlign = 'left';

    // Khe tản nhiệt dạng nan cửa tủ
    ctx.fillStyle = '#0f172a';
    for (let y = 340; y <= 452; y += 16) {
      ctx.fillRect(36, y, w - 72, 8);
    }
  });
}

function createNgPadTexture() {
  return makeCanvasTexture(256, 256, (ctx, w, h) => {
    ctx.fillStyle = '#1f1215';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 10;
    ctx.strokeRect(8, 8, w - 16, h - 16);

    ctx.strokeStyle = 'rgba(239, 68, 68, 0.35)';
    ctx.lineWidth = 2;
    ctx.setLineDash([10, 8]);
    ctx.strokeRect(24, 24, w - 48, h - 48);
    ctx.setLineDash([]);

    ctx.fillStyle = '#fca5a5';
    ctx.font = 'bold 22px Consolas, "Segoe UI", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('KHAY LOẠI PHÔI NG', w / 2, h / 2 - 14, w - 52);
    ctx.fillStyle = '#ef4444';
    ctx.font = 'bold 16px Consolas, "Segoe UI", sans-serif';
    ctx.fillText('KHU CÁCH LY', w / 2, h / 2 + 24, w - 52);
  });
}

function buildFloorEnvironment(robotZ) {
  const floorZ = -robotZ;
  const envGroup = new THREE.Group();

  // Sàn công nghiệp lát gạch tối màu
  const tileTex = createFloorTileTexture();
  const floorGeo = new THREE.PlaneGeometry(7.2, 7.2);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0xffffff,
    map: tileTex,
    roughness: 0.88,
    metalness: 0.08
  });
  const floorMesh = new THREE.Mesh(floorGeo, floorMat);
  floorMesh.position.set(0.15, 0.0, floorZ - 0.004);
  envGroup.add(floorMesh);

  // Lưới kỹ thuật mảnh trên sàn
  const grid = new THREE.GridHelper(3.4, 34, 0x334155, 0x1e293b);
  grid.rotation.x = Math.PI / 2;
  grid.position.set(0.15, 0.0, floorZ - 0.001);
  envGroup.add(grid);

  // Đường viền cảnh báo vàng-đen bao quanh vùng x trong [-1.15, 1.25], y trong [-1.25, 1.25]
  const xMin = -1.15;
  const xMax = 1.25;
  const yMin = -1.25;
  const yMax = 1.25;
  const xSpan = xMax - xMin; // 2.40
  const ySpan = yMax - yMin; // 2.50
  const xCenter = (xMin + xMax) * 0.5; // 0.05
  const yCenter = (yMin + yMax) * 0.5; // 0.00
  const stripeW = 0.075;
  const hazardTexX = createHazardStripeTexture(16);
  const hazardTexY = createHazardStripeTexture(16);
  const hazardMatX = new THREE.MeshStandardMaterial({
    map: hazardTexX,
    roughness: 0.65,
    metalness: 0.05,
    polygonOffset: true,
    polygonOffsetFactor: -1
  });
  const hazardMatY = new THREE.MeshStandardMaterial({
    map: hazardTexY,
    roughness: 0.65,
    metalness: 0.05,
    polygonOffset: true,
    polygonOffsetFactor: -1
  });

  const stripFront = new THREE.Mesh(new THREE.PlaneGeometry(ySpan + stripeW, stripeW), hazardMatY);
  stripFront.rotation.z = Math.PI / 2;
  stripFront.position.set(xMax, yCenter, floorZ + 0.0015);
  envGroup.add(stripFront);

  const stripBack = new THREE.Mesh(new THREE.PlaneGeometry(ySpan + stripeW, stripeW), hazardMatY);
  stripBack.rotation.z = Math.PI / 2;
  stripBack.position.set(xMin, yCenter, floorZ + 0.0015);
  envGroup.add(stripBack);

  const stripLeft = new THREE.Mesh(new THREE.PlaneGeometry(xSpan + stripeW, stripeW), hazardMatX);
  stripLeft.position.set(xCenter, yMax, floorZ + 0.0018);
  envGroup.add(stripLeft);

  const stripRight = new THREE.Mesh(new THREE.PlaneGeometry(xSpan + stripeW, stripeW), hazardMatX);
  stripRight.position.set(xCenter, yMin, floorZ + 0.0018);
  envGroup.add(stripRight);

  // Vòng tầm với UR5e màu xanh lơ mờ (R = 0.85 m)
  const reachRing = new THREE.Mesh(
    new THREE.RingGeometry(0.842, 0.854, 72),
    new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.42,
      side: THREE.DoubleSide,
      depthWrite: false
    })
  );
  reachRing.position.set(0, 0, floorZ + 0.0022);
  envGroup.add(reachRing);

  const reachDisc = new THREE.Mesh(
    new THREE.CircleGeometry(0.842, 72),
    new THREE.MeshBasicMaterial({
      color: 0x0ea5e9,
      transparent: true,
      opacity: 0.035,
      side: THREE.DoubleSide,
      depthWrite: false
    })
  );
  reachDisc.position.set(0, 0, floorZ + 0.0012);
  envGroup.add(reachDisc);

  // Đế neo bệ robot xuống sàn
  const anchorRing = new THREE.Mesh(
    new THREE.CylinderGeometry(0.17, 0.18, 0.012, 24),
    new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.45 })
  );
  anchorRing.rotation.x = Math.PI / 2;
  anchorRing.position.set(0, 0, floorZ + 0.006);
  envGroup.add(anchorRing);

  // Biển phân vùng trên sàn (xoay hướng tối ưu cho camera Toàn cảnh & Từ trên)
  const plaqueDefs = [
    { title: 'THÙNG PHÔI PVC',           sub: 'PHÂN BỐ BÁN NGẪU NHIÊN', color: '#38bdf8', pos: [0.88, 0.0, floorZ + 0.003], w: 0.42, h: 0.105 },
    { title: 'BÀN PHÂN LOẠI · ĐẠT (OK)', sub: 'ĐẦU RA PHÔI ĐẠT CHUẨN',  color: '#10b981', pos: [0.54, 0.68, floorZ + 0.003], w: 0.40, h: 0.10 },
    { title: 'KHU VỰC PHÔI LỖI (NG)',    sub: 'LỖI / KHU CÁCH LY',      color: '#ef4444', pos: [0.58, -0.68, floorZ + 0.003], w: 0.40, h: 0.10 }
  ];
  for (const p of plaqueDefs) {
    const tex = createZonePlaqueTexture(p.title, p.sub, p.color);
    const mat = new THREE.MeshBasicMaterial({
      map: tex,
      transparent: true,
      depthWrite: false
    });
    const plaque = new THREE.Mesh(new THREE.PlaneGeometry(p.w, p.h), mat);
    plaque.rotation.z = Math.PI / 4;
    plaque.position.set(...p.pos);
    envGroup.add(plaque);
  }

  return envGroup;
}

function buildSafetyPerimeter(robotZ) {
  const floorZ = -robotZ;
  const fenceGroup = new THREE.Group();

  const yellowPostMat = new THREE.MeshStandardMaterial({ color: 0xeab308, metalness: 0.35, roughness: 0.42 });
  const darkBaseMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.55, roughness: 0.45 });
  const railMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.65, roughness: 0.35 });
  const glassMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    transparent: true,
    opacity: 0.11,
    roughness: 0.15,
    metalness: 0.1,
    depthWrite: false,
    side: THREE.DoubleSide
  });

  const fenceH = 1.08;
  const postPositions = [
    [-1.15, -1.25],
    [-1.15,  0.00],
    [-1.15,  1.25],
    [ 0.05,  1.25],
    [ 1.25,  1.25]
  ];

  for (const [px, py] of postPositions) {
    const post = new THREE.Mesh(new THREE.BoxGeometry(0.048, 0.048, fenceH), yellowPostMat);
    post.position.set(px, py, floorZ + fenceH * 0.5);
    fenceGroup.add(post);

    const foot = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.11, 0.014), darkBaseMat);
    foot.position.set(px, py, floorZ + 0.007);
    fenceGroup.add(foot);
  }

  // Kính an toàn bán trong suốt & thanh chắn phía sau/trái (không che khuất các góc nhìn camera)
  const panelSpans = [
    { x1: -1.15, y1: -1.25, x2: -1.15, y2:  0.00 },
    { x1: -1.15, y1:  0.00, x2: -1.15, y2:  1.25 },
    { x1: -1.15, y1:  1.25, x2:  0.05, y2:  1.25 },
    { x1:  0.05, y1:  1.25, x2:  1.25, y2:  1.25 }
  ];

  for (const s of panelSpans) {
    const dx = s.x2 - s.x1;
    const dy = s.y2 - s.y1;
    const len = Math.hypot(dx, dy);
    const angle = Math.atan2(dy, dx);
    const mx = (s.x1 + s.x2) * 0.5;
    const my = (s.y1 + s.y2) * 0.5;

    const glass = new THREE.Mesh(new THREE.PlaneGeometry(len - 0.06, fenceH - 0.14), glassMat);
    glass.rotation.order = 'ZYX';
    glass.rotation.z = angle;
    glass.rotation.x = Math.PI / 2;
    glass.position.set(mx, my, floorZ + fenceH * 0.52);
    fenceGroup.add(glass);

    for (const rz of [0.10, fenceH - 0.04]) {
      const rail = new THREE.Mesh(new THREE.BoxGeometry(len - 0.05, 0.024, 0.024), railMat);
      rail.rotation.z = angle;
      rail.position.set(mx, my, floorZ + rz);
      fenceGroup.add(rail);
    }
  }

  // Gờ chắn thấp ở mặt trước/phải giúp tầm nhìn camera luôn thông thoáng 100%
  const lowCurbGeoX = new THREE.BoxGeometry(2.40, 0.028, 0.048);
  const lowCurbRight = new THREE.Mesh(lowCurbGeoX, yellowPostMat);
  lowCurbRight.position.set(0.05, -1.25, floorZ + 0.024);
  fenceGroup.add(lowCurbRight);

  // Cặp trụ màn chắn quang an toàn (light-curtain) tại lối vào +X (không chắn các góc camera)
  const lcPositions = [
    [1.25,  0.48],
    [1.25, -0.34]
  ];
  const lcHeight = 0.92;
  const lcLensMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    emissive: 0x0284c7,
    emissiveIntensity: 0.35,
    roughness: 0.25,
    metalness: 0.4
  });
  const lcLedMat = new THREE.MeshBasicMaterial({ color: 0x34d399 });

  for (const [lx, ly] of lcPositions) {
    const pillar = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.052, lcHeight), yellowPostMat);
    pillar.position.set(lx, ly, floorZ + lcHeight * 0.5);
    fenceGroup.add(pillar);

    const foot = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.11, 0.016), darkBaseMat);
    foot.position.set(lx, ly, floorZ + 0.008);
    fenceGroup.add(foot);

    const strip = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.026, lcHeight - 0.14), lcLensMat);
    strip.position.set(lx - 0.025, ly, floorZ + lcHeight * 0.5);
    fenceGroup.add(strip);

    const topLed = new THREE.Mesh(new THREE.SphereGeometry(0.011, 10, 10), lcLedMat);
    topLed.position.set(lx, ly, floorZ + lcHeight + 0.01);
    fenceGroup.add(topLed);
  }

  // Các tia quang an toàn màu xanh lơ mảnh nối giữa hai trụ cảm biến
  const beamPts = [];
  for (let i = 0; i < 6; i++) {
    const bz = floorZ + 0.16 + i * 0.13;
    beamPts.push(1.25, -0.34, bz, 1.25, 0.48, bz);
  }
  const beamGeo = new THREE.BufferGeometry();
  beamGeo.setAttribute('position', new THREE.Float32BufferAttribute(beamPts, 3));
  const beamLines = new THREE.LineSegments(
    beamGeo,
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.28 })
  );
  fenceGroup.add(beamLines);

  return fenceGroup;
}

function buildPlcCabinet(robotZ) {
  const floorZ = -robotZ;
  const cabX = -0.78;
  const cabY = -0.62;
  const cabW = 0.48;
  const cabD = 0.36;
  const cabH = 0.88;
  const wallT = 0.016;

  const cabGroup = new THREE.Group();
  cabGroup.position.set(cabX, cabY, floorZ);

  const shellMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.45, roughness: 0.48 });
  const trimMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.40 });
  const backplateMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.55, roughness: 0.45 });
  const chromeMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.80, roughness: 0.25 });

  // 4 chân đế cao su cân chỉnh thăng bằng
  for (const fx of [-cabW * 0.40, cabW * 0.40]) {
    for (const fy of [-cabD * 0.38, cabD * 0.38]) {
      const foot = new THREE.Mesh(
        new THREE.CylinderGeometry(0.022, 0.026, 0.03, 12),
        new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.8 })
      );
      foot.rotation.x = Math.PI / 2;
      foot.position.set(fx, fy, 0.015);
      cabGroup.add(foot);
    }
  }

  const bodyZ0 = 0.03;
  const bodyH = cabH - bodyZ0;

  // Vách sau (+Y)
  const backWall = new THREE.Mesh(new THREE.BoxGeometry(cabW, wallT, bodyH), shellMat);
  backWall.position.set(0, cabD * 0.5 - wallT * 0.5, bodyZ0 + bodyH * 0.5);
  cabGroup.add(backWall);

  // Vách trái (-X) & Vách phải (+X)
  const leftWall = new THREE.Mesh(new THREE.BoxGeometry(wallT, cabD, bodyH), shellMat);
  leftWall.position.set(-cabW * 0.5 + wallT * 0.5, 0, bodyZ0 + bodyH * 0.5);
  cabGroup.add(leftWall);

  const rightWall = new THREE.Mesh(new THREE.BoxGeometry(wallT, cabD, bodyH), shellMat);
  rightWall.position.set(cabW * 0.5 - wallT * 0.5, 0, bodyZ0 + bodyH * 0.5);
  cabGroup.add(rightWall);

  // Nóc & Đáy tủ
  const topWall = new THREE.Mesh(new THREE.BoxGeometry(cabW, cabD, wallT), shellMat);
  topWall.position.set(0, 0, cabH - wallT * 0.5);
  cabGroup.add(topWall);

  const botWall = new THREE.Mesh(new THREE.BoxGeometry(cabW, cabD, wallT), shellMat);
  botWall.position.set(0, 0, bodyZ0 + wallT * 0.5);
  cabGroup.add(botWall);

  // Tấm lắp thiết bị mạ kẽm bên trong tủ
  const innerPlate = new THREE.Mesh(new THREE.BoxGeometry(cabW - 0.06, 0.01, bodyH - 0.08), backplateMat);
  innerPlate.position.set(0, cabD * 0.5 - 0.035, bodyZ0 + bodyH * 0.5);
  cabGroup.add(innerPlate);

  // Hai thanh ray DIN nằm ngang
  for (const rz of [0.64, 0.34]) {
    const dinRail = new THREE.Mesh(new THREE.BoxGeometry(cabW - 0.08, 0.012, 0.022), chromeMat);
    dinRail.position.set(0, cabD * 0.5 - 0.044, rz);
    cabGroup.add(dinRail);
  }

  // PLC CPU + mô-đun I/O trên thanh DIN phía trên
  const plcBodyMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.35, roughness: 0.5 });
  const plcAccentMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, metalness: 0.25, roughness: 0.45 });
  const greenLedMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
  const amberLedMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b });

  const plcCpu = new THREE.Mesh(new THREE.BoxGeometry(0.085, 0.08, 0.13), plcBodyMat);
  plcCpu.position.set(-0.12, cabD * 0.5 - 0.085, 0.64);
  cabGroup.add(plcCpu);

  const plcBand = new THREE.Mesh(new THREE.BoxGeometry(0.087, 0.01, 0.024), plcAccentMat);
  plcBand.position.set(-0.12, cabD * 0.5 - 0.122, 0.69);
  cabGroup.add(plcBand);

  for (let i = 0; i < 4; i++) {
    const led = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.006, 0.008), i === 2 ? amberLedMat : greenLedMat);
    led.position.set(-0.145 + i * 0.016, cabD * 0.5 - 0.126, 0.66);
    cabGroup.add(led);
  }

  // Các mô-đun mở rộng Digital I/O
  for (let m = 0; m < 2; m++) {
    const mod = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.075, 0.13), trimMat);
    mod.position.set(-0.045 + m * 0.046, cabD * 0.5 - 0.082, 0.64);
    cabGroup.add(mod);
    const modLed = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.006, 0.008), greenLedMat);
    modLed.position.set(-0.045 + m * 0.046, cabD * 0.5 - 0.121, 0.67);
    cabGroup.add(modLed);
  }

  // Bộ nguồn 24VDC ở góc trên bên phải
  const psu = new THREE.Mesh(new THREE.BoxGeometry(0.085, 0.09, 0.135), chromeMat);
  psu.position.set(0.11, cabD * 0.5 - 0.09, 0.64);
  cabGroup.add(psu);
  const psuLed = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.006, 0.012), greenLedMat);
  psuLed.position.set(0.11, cabD * 0.5 - 0.136, 0.68);
  cabGroup.add(psuLed);

  // Bộ điều khiển Servo Drive UR5e trên thanh DIN phía dưới
  const drive = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.11, 0.18), trimMat);
  drive.position.set(-0.08, cabD * 0.5 - 0.098, 0.34);
  cabGroup.add(drive);
  const driveFace = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.01, 0.11), new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.4 }));
  driveFace.position.set(-0.08, cabD * 0.5 - 0.154, 0.35);
  cabGroup.add(driveFace);
  const driveLed = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.008, 0.010), greenLedMat);
  driveLed.position.set(-0.08, cabD * 0.5 - 0.158, 0.39);
  cabGroup.add(driveLed);

  // Máng đi dây điện có rãnh màu xanh dương
  const ductMat = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.55 });
  const ductMid = new THREE.Mesh(new THREE.BoxGeometry(cabW - 0.08, 0.032, 0.034), ductMat);
  ductMid.position.set(0, cabD * 0.5 - 0.058, 0.49);
  cabGroup.add(ductMid);

  const ductLow = new THREE.Mesh(new THREE.BoxGeometry(cabW - 0.08, 0.032, 0.034), ductMat);
  ductLow.position.set(0, cabD * 0.5 - 0.058, 0.16);
  cabGroup.add(ductLow);

  // Cầu đấu dây ở góc dưới bên phải
  const termMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.5 });
  const terminals = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.05, 0.07), termMat);
  terminals.position.set(0.11, cabD * 0.5 - 0.068, 0.34);
  cabGroup.add(terminals);

  // Bản lề cửa trước bên cạnh -X (hướng mặt ra -Y)
  const doorPivot = new THREE.Group();
  doorPivot.position.set(-cabW * 0.5 + 0.008, -cabD * 0.5, bodyZ0 + bodyH * 0.5);
  cabGroup.add(doorPivot);

  const doorW = cabW - 0.016;
  const doorH = bodyH - 0.016;
  const doorTex = createCabinetDoorTexture();
  const doorBodyMat = new THREE.MeshStandardMaterial({ color: 0x293548, metalness: 0.4, roughness: 0.5 });
  const doorPanel = new THREE.Mesh(new THREE.BoxGeometry(doorW, 0.014, doorH), doorBodyMat);
  doorPanel.position.set(doorW * 0.5, -0.007, 0);
  doorPivot.add(doorPanel);

  // Mặt decal cửa tủ dựng thẳng hướng ra -Y (+X sang phải, +Z lên trên)
  const doorDecal = new THREE.Mesh(
    new THREE.PlaneGeometry(doorW - 0.008, doorH - 0.008),
    new THREE.MeshStandardMaterial({ map: doorTex, metalness: 0.25, roughness: 0.50 })
  );
  doorDecal.rotation.x = Math.PI / 2;
  doorDecal.position.set(doorW * 0.5, -0.0145, 0);
  doorPivot.add(doorDecal);

  // Tay nắm cửa & nút nấm E-STOP vật lý ở mặt trước tủ
  const handle = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.018, 0.095), chromeMat);
  handle.position.set(doorW - 0.036, -0.022, 0.02);
  doorPivot.add(handle);

  const estopCollar = new THREE.Mesh(
    new THREE.CylinderGeometry(0.022, 0.022, 0.012, 16),
    new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.4 })
  );
  estopCollar.rotation.x = Math.PI / 2;
  estopCollar.position.set(doorW - 0.055, -0.018, 0.25);
  doorPivot.add(estopCollar);

  const estopCap = new THREE.Mesh(
    new THREE.CylinderGeometry(0.016, 0.014, 0.018, 16),
    new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.3 })
  );
  estopCap.rotation.x = Math.PI / 2;
  estopCap.position.set(doorW - 0.055, -0.030, 0.25);
  doorPivot.add(estopCap);

  // Đèn tháp tín hiệu 3 màu gắn trên nóc tủ điều khiển
  const towerGroup = new THREE.Group();
  towerGroup.position.set(0.14, 0.08, cabH);
  cabGroup.add(towerGroup);

  const towerFoot = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.032, 0.016, 16), trimMat);
  towerFoot.rotation.x = Math.PI / 2;
  towerFoot.position.set(0, 0, 0.008);
  towerGroup.add(towerFoot);

  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.011, 0.16, 12), chromeMat);
  pole.rotation.x = Math.PI / 2;
  pole.position.set(0, 0, 0.096);
  towerGroup.add(pole);

  const makeLampMat = (colorHex) => new THREE.MeshStandardMaterial({
    color: colorHex,
    emissive: colorHex,
    emissiveIntensity: 0.05,
    roughness: 0.22,
    metalness: 0.1,
    transparent: true,
    opacity: 0.92
  });

  const greenMat = makeLampMat(0x22c55e);
  const amberMat = makeLampMat(0xf59e0b);
  const redMat   = makeLampMat(0xef4444);
  const spacerMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.5 });

  const lampGeo = new THREE.CylinderGeometry(0.026, 0.026, 0.052, 20);
  const ringGeo = new THREE.CylinderGeometry(0.027, 0.027, 0.008, 20);

  const greenLamp = new THREE.Mesh(lampGeo, greenMat);
  greenLamp.rotation.x = Math.PI / 2;
  greenLamp.position.set(0, 0, 0.205);
  towerGroup.add(greenLamp);

  const ring1 = new THREE.Mesh(ringGeo, spacerMat);
  ring1.rotation.x = Math.PI / 2;
  ring1.position.set(0, 0, 0.235);
  towerGroup.add(ring1);

  const amberLamp = new THREE.Mesh(lampGeo, amberMat);
  amberLamp.rotation.x = Math.PI / 2;
  amberLamp.position.set(0, 0, 0.265);
  towerGroup.add(amberLamp);

  const ring2 = new THREE.Mesh(ringGeo, spacerMat);
  ring2.rotation.x = Math.PI / 2;
  ring2.position.set(0, 0, 0.295);
  towerGroup.add(ring2);

  const redLamp = new THREE.Mesh(lampGeo, redMat);
  redLamp.rotation.x = Math.PI / 2;
  redLamp.position.set(0, 0, 0.325);
  towerGroup.add(redLamp);

  const towerCap = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.027, 0.014, 20), spacerMat);
  towerCap.rotation.x = Math.PI / 2;
  towerCap.position.set(0, 0, 0.358);
  towerGroup.add(towerCap);

  return {
    cabGroup,
    doorPivot,
    lampMats: { green: greenMat, amber: amberMat, red: redMat }
  };
}

function buildVisionGantry(robotZ) {
  const floorZ = -robotZ;
  const gantryGroup = new THREE.Group();

  const gantryX = 0.48;
  const legY = 0.40;
  const beamZ = 0.575;
  const postH = beamZ - floorZ;

  const aluMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.72, roughness: 0.28 });
  const bracketMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.42 });
  const camBodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.45, roughness: 0.35 });
  const lensMat = new THREE.MeshStandardMaterial({ color: 0x020617, metalness: 0.85, roughness: 0.12 });

  // Chân trụ nhôm định hình đứng đặt ngoài thùng phôi (y = +/- 0.40)
  for (const side of [-1, 1]) {
    const py = side * legY;
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.042, postH), aluMat);
    leg.position.set(gantryX, py, floorZ + postH * 0.5);
    gantryGroup.add(leg);

    const basePlate = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.11, 0.014), bracketMat);
    basePlate.position.set(gantryX, py, floorZ + 0.007);
    gantryGroup.add(basePlate);

    const topBracket = new THREE.Mesh(new THREE.BoxGeometry(0.056, 0.068, 0.056), bracketMat);
    topBracket.position.set(gantryX, py, beamZ - 0.015);
    gantryGroup.add(topBracket);
  }

  // Thanh dầm ngang bằng nhôm bắc qua Y = -0.42..+0.42
  const crossBeam = new THREE.Mesh(new THREE.BoxGeometry(0.044, legY * 2 + 0.048, 0.044), aluMat);
  crossBeam.position.set(gantryX, 0, beamZ);
  gantryGroup.add(crossBeam);

  // Giá đỡ camera & cụm Camera 3D RGB-D Vision
  const camMount = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.06, 0.045), bracketMat);
  camMount.position.set(gantryX, 0, beamZ - 0.032);
  gantryGroup.add(camMount);

  const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.072, 0.155, 0.046), camBodyMat);
  camBody.position.set(gantryX, 0, beamZ - 0.062);
  gantryGroup.add(camBody);

  const lensBar = new THREE.Mesh(
    new THREE.BoxGeometry(0.054, 0.135, 0.008),
    new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.2, metalness: 0.6 })
  );
  lensBar.position.set(gantryX, 0, beamZ - 0.088);
  gantryGroup.add(lensBar);

  // Cặp ống kính chiều sâu stereo + ống kính RGB trung tâm
  for (const ly of [-0.042, 0, 0.042]) {
    const r = ly === 0 ? 0.013 : 0.011;
    const lens = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 0.010, 16), lensMat);
    lens.rotation.x = Math.PI / 2;
    lens.position.set(gantryX, ly, beamZ - 0.092);
    gantryGroup.add(lens);
  }

  const camLed = new THREE.Mesh(
    new THREE.SphereGeometry(0.006, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0x34d399 })
  );
  camLed.position.set(gantryX - 0.037, 0.056, beamZ - 0.062);
  gantryGroup.add(camLed);

  // Chóp vùng quét Camera FOV bật/tắt + mặt phẳng tia laser quét ngang
  const cameraFovGroup = new THREE.Group();
  const zTop = beamZ - 0.092;
  const zBot = -0.050; // mặt phẳng phôi trong thùng
  const topHalfX = 0.030;
  const topHalfY = 0.055;
  const botHalfX = 0.192; // nửa khẩu độ X của thùng (0.384 / 2)
  const botHalfY = 0.284; // nửa khẩu độ Y của thùng (0.568 / 2)

  const t0 = [gantryX - topHalfX, -topHalfY, zTop];
  const t1 = [gantryX + topHalfX, -topHalfY, zTop];
  const t2 = [gantryX + topHalfX,  topHalfY, zTop];
  const t3 = [gantryX - topHalfX,  topHalfY, zTop];
  const b0 = [gantryX - botHalfX, -botHalfY, zBot];
  const b1 = [gantryX + botHalfX, -botHalfY, zBot];
  const b2 = [gantryX + botHalfX,  botHalfY, zBot];
  const b3 = [gantryX - botHalfX,  botHalfY, zBot];

  const frustumVerts = new Float32Array([
    ...t0, ...b0, ...b1,  ...t0, ...b1, ...t1,
    ...t1, ...b1, ...b2,  ...t1, ...b2, ...t2,
    ...t2, ...b2, ...b3,  ...t2, ...b3, ...t3,
    ...t3, ...b3, ...b0,  ...t3, ...b0, ...t0
  ]);
  const frustumGeo = new THREE.BufferGeometry();
  frustumGeo.setAttribute('position', new THREE.BufferAttribute(frustumVerts, 3));
  const frustumMesh = new THREE.Mesh(
    frustumGeo,
    new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.065,
      side: THREE.DoubleSide,
      depthWrite: false
    })
  );
  cameraFovGroup.add(frustumMesh);

  const edgeVerts = new Float32Array([
    ...t0, ...b0, ...t1, ...b1, ...t2, ...b2, ...t3, ...b3,
    ...b0, ...b1, ...b1, ...b2, ...b2, ...b3, ...b3, ...b0
  ]);
  const edgeGeo = new THREE.BufferGeometry();
  edgeGeo.setAttribute('position', new THREE.BufferAttribute(edgeVerts, 3));
  const edgeLines = new THREE.LineSegments(
    edgeGeo,
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.42 })
  );
  cameraFovGroup.add(edgeLines);

  // Mặt phẳng tia laser quét chuyển động qua lại dọc theo trục Y của thùng
  const scanPlane = new THREE.Group();
  scanPlane.position.set(gantryX, 0, zBot + 0.012);

  const scanBeam = new THREE.Mesh(
    new THREE.PlaneGeometry(0.376, 0.022),
    new THREE.MeshBasicMaterial({
      color: 0x34d399,
      transparent: true,
      opacity: 0.48,
      side: THREE.DoubleSide,
      depthWrite: false
    })
  );
  scanPlane.add(scanBeam);

  const scanCurtain = new THREE.Mesh(
    new THREE.PlaneGeometry(0.376, 0.14),
    new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.16,
      side: THREE.DoubleSide,
      depthWrite: false
    })
  );
  scanCurtain.rotation.x = Math.PI / 2;
  scanCurtain.position.z = 0.07;
  scanPlane.add(scanCurtain);

  cameraFovGroup.add(scanPlane);
  gantryGroup.add(cameraFovGroup);

  return { gantryGroup, cameraFovGroup, scanPlane };
}

function buildNgRejectTray() {
  const trayGroup = new THREE.Group();
  trayGroup.position.set(0.22, -0.58, -0.077);

  const sizeX = 0.26;
  const sizeY = 0.22;
  const height = 0.035;
  const wallT = 0.008;
  const baseT = 0.005;

  const wallMat = new THREE.MeshStandardMaterial({ color: 0xdc2626, metalness: 0.25, roughness: 0.40 });
  const padMat = new THREE.MeshStandardMaterial({
    map: createNgPadTexture(),
    roughness: 0.65,
    metalness: 0.1
  });

  // Tấm đáy khay
  const basePlate = new THREE.Mesh(new THREE.BoxGeometry(sizeX, sizeY, baseT), wallMat);
  basePlate.position.set(0, 0, baseT * 0.5);
  trayGroup.add(basePlate);

  // Tấm nhãn lót bên trong khay
  const pad = new THREE.Mesh(new THREE.PlaneGeometry(sizeX - wallT * 2.2, sizeY - wallT * 2.2), padMat);
  pad.position.set(0, 0, baseT + 0.001);
  trayGroup.add(pad);

  // 4 thành khay màu đỏ nâng cao
  const wallX = new THREE.BoxGeometry(sizeX, wallT, height);
  const wNorth = new THREE.Mesh(wallX, wallMat);
  wNorth.position.set(0, sizeY * 0.5 - wallT * 0.5, height * 0.5);
  trayGroup.add(wNorth);

  const wSouth = new THREE.Mesh(wallX, wallMat);
  wSouth.position.set(0, -sizeY * 0.5 + wallT * 0.5, height * 0.5);
  trayGroup.add(wSouth);

  const wallY = new THREE.BoxGeometry(wallT, sizeY - wallT * 2, height);
  const wEast = new THREE.Mesh(wallY, wallMat);
  wEast.position.set(sizeX * 0.5 - wallT * 0.5, 0, height * 0.5);
  trayGroup.add(wEast);

  const wWest = new THREE.Mesh(wallY, wallMat);
  wWest.position.set(-sizeX * 0.5 + wallT * 0.5, 0, height * 0.5);
  trayGroup.add(wWest);

  return trayGroup;
}

export async function createFactoryScene(containerEl, simData, onProgress) {
  const report = (pct, msg) => {
    if (typeof onProgress === 'function') onProgress(pct, msg);
  };

  const robotZ = (simData && simData.robotZ) ? simData.robotZ : 0.625001;
  const partNames = (simData && Array.isArray(simData.partNames) && simData.partNames.length > 0)
    ? simData.partNames
    : DEFAULT_PART_NAMES;

  const w = containerEl.clientWidth || (typeof window !== 'undefined' ? window.innerWidth : 1280) || 1280;
  const h = containerEl.clientHeight || (typeof window !== 'undefined' ? window.innerHeight : 720) || 720;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b1120);
  scene.fog = new THREE.Fog(0x0b1120, 5.5, 14.0);

  // Trục Z hướng lên khớp 1:1 với MATLAB Robotics System Toolbox
  const camera = new THREE.PerspectiveCamera(45, w / h, 0.02, 35);
  camera.up.set(0, 0, 1);
  camera.position.set(...CAM_PRESETS.overview.pos);

  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.shadowMap.enabled = false;
  renderer.setSize(w, h);
  renderer.setPixelRatio(Math.min(typeof window !== 'undefined' ? (window.devicePixelRatio || 1) : 1, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.18;
  renderer.domElement.style.display = 'block';
  containerEl.appendChild(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(...CAM_PRESETS.overview.target);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.maxPolarAngle = Math.PI * 0.58;
  controls.minDistance = 0.25;
  controls.maxDistance = 6.5;
  controls.update();

  let camAnim = null;
  controls.addEventListener('start', () => {
    camAnim = null;
  });

  // Hệ thống chiếu sáng công nghiệp 3 điểm + bán cầu sắc nét (không dùng shadow map -> giữ vững 60 FPS)
  scene.add(new THREE.HemisphereLight(0xe0f2fe, 0x1e293b, 0.78));
  scene.add(new THREE.AmbientLight(0xdbeafe, 0.35));

  const keyLight = new THREE.DirectionalLight(0xffffff, 1.40);
  keyLight.position.set(2.4, -1.8, 3.4);
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0x93c5fd, 0.70);
  fillLight.position.set(-2.2, 2.2, 2.0);
  scene.add(fillLight);

  const rimLight = new THREE.DirectionalLight(0xfef3c7, 0.48);
  rimLight.position.set(0.2, 2.6, 0.8);
  scene.add(rimLight);

  report(0.08, 'Đang dựng phân xưởng, tủ PLC & hệ thống an toàn...');

  // Nhóm chứa toàn bộ phân xưởng công nghiệp
  const factoryGroup = new THREE.Group();
  scene.add(factoryGroup);

  factoryGroup.add(buildFloorEnvironment(robotZ));
  factoryGroup.add(buildSafetyPerimeter(robotZ));

  const { cabGroup, doorPivot, lampMats } = buildPlcCabinet(robotZ);
  factoryGroup.add(cabGroup);

  const { gantryGroup, cameraFovGroup, scanPlane } = buildVisionGantry(robotZ);
  factoryGroup.add(gantryGroup);

  const ngTray = buildNgRejectTray();
  factoryGroup.add(ngTray);

  // Tải song song lưới STL tĩnh + các khâu robot + chi tiết PVC
  const loader = new STLLoader();
  const staticFiles = [
    'meshes/binPickingStand_scaled.stl',
    'meshes/Bin_STL_Scaled.stl',
    'meshes/table_solid_scaled.stl'
  ];
  const linkFiles = LINK_SPECS.map((s) => 'meshes/' + s.file);
  const pvcKeys = ['Ishape', 'Lshape', 'Tshape', 'Xshape'];
  const pvcFiles = pvcKeys.map((k) => 'meshes/' + k + '.stl');

  const totalLoads = staticFiles.length + linkFiles.length + pvcFiles.length;
  let loadedCount = 0;

  const loadSTL = (url) => new Promise((resolve, reject) => {
    loader.load(
      url,
      (geo) => {
        loadedCount++;
        report(0.10 + 0.85 * (loadedCount / totalLoads), `Đang nạp lưới 3D (${loadedCount}/${totalLoads}): ${url.split('/').pop()}`);
        resolve(geo);
      },
      undefined,
      reject
    );
  });

  const [staticGeos, linkGeos, pvcLoaded] = await Promise.all([
    Promise.all(staticFiles.map(loadSTL)),
    Promise.all(linkFiles.map(loadSTL)),
    Promise.all(pvcFiles.map(loadSTL))
  ]);

  const [standGeo, binGeo, tableGeo] = staticGeos;

  // Thiết bị trạm tĩnh (vị trí & tỉ lệ khớp chính xác với MATLAB Sim3D)
  const standMesh = new THREE.Mesh(
    standGeo,
    new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.35, roughness: 0.55 })
  );
  standMesh.position.set(0, 0, 0.001 - robotZ);
  scene.add(standMesh);

  const binMesh = new THREE.Mesh(
    binGeo,
    new THREE.MeshStandardMaterial({ color: 0x2b3e8c, metalness: 0.30, roughness: 0.45 })
  );
  binMesh.scale.set(1, 1, 0.35);
  binMesh.rotation.z = Math.PI / 2;
  binMesh.position.set(0.48, 0, 0.55 - robotZ);
  scene.add(binMesh);

  const table1 = new THREE.Mesh(
    tableGeo,
    new THREE.MeshStandardMaterial({ color: 0x7c5a56, metalness: 0.15, roughness: 0.65 })
  );
  table1.position.set(0.15, 0.68, 0.40 - robotZ);
  scene.add(table1);

  const table2 = new THREE.Mesh(
    tableGeo,
    new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.20, roughness: 0.68 })
  );
  table2.position.set(0.15, -0.68, 0.40 - robotZ);
  scene.add(table2);

  // 11 khâu cánh tay UR5e + giác hút Robotiq EPick
  const linkMeshes = [];
  for (let i = 0; i < LINK_SPECS.length; i++) {
    const spec = LINK_SPECS[i];
    const mat = new THREE.MeshStandardMaterial({
      color: spec.color,
      metalness: spec.metal,
      roughness: spec.rough
    });
    const mesh = new THREE.Mesh(linkGeos[i], mat);
    mesh.matrixAutoUpdate = false;
    scene.add(mesh);
    linkMeshes.push(mesh);
  }

  // Hình học phôi ống nối PVC (tỉ lệ 1.1x khớp với Sim3D)
  const pvcGeos = {};
  pvcKeys.forEach((k, idx) => {
    pvcLoaded[idx].scale(1.1, 1.1, 1.1);
    pvcGeos[k] = pvcLoaded[idx];
  });

  const partMeshes = [];
  for (let i = 0; i < partNames.length; i++) {
    const name = partNames[i];
    const baseColor = PART_COLORS[name] ?? 0xcccccc;
    const mat = new THREE.MeshStandardMaterial({
      color: baseColor,
      metalness: 0.20,
      roughness: 0.35
    });
    const mesh = new THREE.Mesh(pvcGeos[name] || pvcGeos.Ishape, mat);
    mesh.matrixAutoUpdate = false;
    mesh.userData.baseColor = baseColor;
    mesh.userData.partName = name;
    scene.add(mesh);
    partMeshes.push(mesh);
  }

  // Hệ trục tọa độ gốc Base + TCP trực tiếp
  const axesGroup = new THREE.Group();
  const baseAxes = new THREE.AxesHelper(0.18);
  baseAxes.position.set(0, 0, 0.002);
  axesGroup.add(baseAxes);

  const tcpAxes = new THREE.AxesHelper(0.075);
  tcpAxes.matrixAutoUpdate = false;
  axesGroup.add(tcpAxes);
  scene.add(axesGroup);

  // Vòng sáng báo trạng thái hút chân không tại đầu TCP
  const vacGroup = new THREE.Group();
  vacGroup.visible = false;
  const vacTorusMat = new THREE.MeshBasicMaterial({
    color: 0x10b981,
    transparent: true,
    opacity: 0.92
  });
  const vacCoreMat = new THREE.MeshBasicMaterial({
    color: 0x34d399,
    transparent: true,
    opacity: 0.65
  });
  const vacTorus = new THREE.Mesh(new THREE.TorusGeometry(0.017, 0.0032, 10, 24), vacTorusMat);
  const vacCore = new THREE.Mesh(new THREE.SphereGeometry(0.009, 12, 12), vacCoreMat);
  vacGroup.add(vacTorus);
  vacGroup.add(vacCore);
  scene.add(vacGroup);

  // Vệt quỹ đạo TCP trực tiếp (đường màu xanh lơ tối đa 140 điểm)
  const trailBuffer = new Float32Array(MAX_TRAIL_POINTS * 3);
  const trailGeo = new THREE.BufferGeometry();
  const trailAttr = new THREE.BufferAttribute(trailBuffer, 3);
  trailGeo.setAttribute('position', trailAttr);
  trailGeo.setDrawRange(0, 0);
  const trailLine = new THREE.Line(
    trailGeo,
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 })
  );
  trailLine.frustumCulled = false;
  scene.add(trailLine);

  const trailPoints = [];
  const _tmpMat4 = new THREE.Matrix4();
  const _tmpPos = new THREE.Vector3();
  const _tmpQuat = new THREE.Quaternion();
  const _tmpScale = new THREE.Vector3();

  let doorTargetAngle = 0;
  let doorCurrentAngle = 0;
  let towerState = 'idle';
  let vacFaultActive = false;
  let animTime = 0;

  function applyMatrixArray(meshes, mats) {
    if (!mats || mats.length === 0) return;
    const isFlat = typeof mats[0] === 'number';
    for (let i = 0; i < meshes.length; i++) {
      if (isFlat) {
        if (i * 16 + 15 >= mats.length) break;
        _tmpMat4.fromArray(mats, i * 16);
      } else {
        const m = mats[i];
        if (!m || m.length < 16) continue;
        _tmpMat4.fromArray(m, 0);
      }
      meshes[i].matrix.copy(_tmpMat4);
      meshes[i].matrixWorldNeedsUpdate = true;
    }
  }

  function applyLinkMatrices(matArray11) {
    applyMatrixArray(linkMeshes, matArray11);
  }

  function applyPartMatrices(flat128OrArray8) {
    applyMatrixArray(partMeshes, flat128OrArray8);
  }

  function setTcpState(tcpPos, tcpMat, vacOn, faultActive) {
    vacFaultActive = !!faultActive;

    if (tcpMat && tcpMat.length >= 16) {
      _tmpMat4.fromArray(tcpMat, 0);
      tcpAxes.matrix.copy(_tmpMat4);
      tcpAxes.matrixWorldNeedsUpdate = true;
      _tmpMat4.decompose(_tmpPos, _tmpQuat, _tmpScale);
      vacGroup.position.copy(_tmpPos);
      vacGroup.quaternion.copy(_tmpQuat);
    } else if (tcpPos && tcpPos.length >= 3) {
      _tmpMat4.makeTranslation(tcpPos[0], tcpPos[1], tcpPos[2]);
      tcpAxes.matrix.copy(_tmpMat4);
      tcpAxes.matrixWorldNeedsUpdate = true;
      vacGroup.position.set(tcpPos[0], tcpPos[1], tcpPos[2]);
      vacGroup.quaternion.identity();
    }

    if (vacFaultActive) {
      vacGroup.visible = true;
      vacTorusMat.color.setHex(0xef4444);
      vacCoreMat.color.setHex(0xfca5a5);
    } else if (vacOn) {
      vacGroup.visible = true;
      vacGroup.scale.setScalar(1.0);
      vacTorusMat.color.setHex(0x10b981);
      vacCoreMat.color.setHex(0x34d399);
      vacTorusMat.opacity = 0.92;
      vacCoreMat.opacity = 0.65;
    } else {
      vacGroup.visible = false;
      vacGroup.scale.setScalar(1.0);
    }
  }

  function syncTrailBuffer() {
    const count = trailPoints.length;
    for (let i = 0; i < count; i++) {
      const p = trailPoints[i];
      trailBuffer[i * 3]     = p[0];
      trailBuffer[i * 3 + 1] = p[1];
      trailBuffer[i * 3 + 2] = p[2];
    }
    trailAttr.needsUpdate = true;
    trailGeo.setDrawRange(0, count);
  }

  function pushTrailPoint(tcpPos) {
    if (!tcpPos || tcpPos.length < 3) return;
    if (trailPoints.length > 0) {
      const last = trailPoints[trailPoints.length - 1];
      const dx = tcpPos[0] - last[0];
      const dy = tcpPos[1] - last[1];
      const dz = tcpPos[2] - last[2];
      if (dx * dx + dy * dy + dz * dz < 1e-10) return;
    }
    trailPoints.push([tcpPos[0], tcpPos[1], tcpPos[2]]);
    if (trailPoints.length > MAX_TRAIL_POINTS) {
      trailPoints.shift();
    }
    syncTrailBuffer();
  }

  function clearTrail() {
    trailPoints.length = 0;
    trailGeo.setDrawRange(0, 0);
  }

  function setTrailFromHistory(tcpPosArray, endFrame, maxLen = MAX_TRAIL_POINTS) {
    if (!Array.isArray(tcpPosArray) || tcpPosArray.length === 0) {
      clearTrail();
      return;
    }
    const end = Math.max(0, Math.min(tcpPosArray.length - 1, Math.floor(endFrame || 0)));
    const len = Math.max(1, Math.min(MAX_TRAIL_POINTS, Math.floor(maxLen || MAX_TRAIL_POINTS)));
    const start = Math.max(0, end - len + 1);
    trailPoints.length = 0;
    for (let i = start; i <= end; i++) {
      const p = tcpPosArray[i];
      if (p && p.length >= 3) {
        trailPoints.push([p[0], p[1], p[2]]);
      }
    }
    syncTrailBuffer();
  }

  function setCameraPreset(name) {
    const preset = CAM_PRESETS[name];
    if (!preset) return;
    camAnim = {
      startPos: camera.position.clone(),
      endPos: new THREE.Vector3(...preset.pos),
      startTarget: controls.target.clone(),
      endTarget: new THREE.Vector3(...preset.target),
      elapsed: 0,
      duration: 0.45
    };
  }

  function setFactoryVisible(visible) {
    factoryGroup.visible = !!visible;
  }

  function setCameraFovVisible(visible) {
    cameraFovGroup.visible = !!visible;
  }

  function setAxesVisible(visible) {
    axesGroup.visible = !!visible;
  }

  function setTrailVisible(visible) {
    trailLine.visible = !!visible;
  }

  function setCabinetDoorOpen(open) {
    doorTargetAngle = open ? -1.8326 : 0; // góc mở cửa hướng ra ngoài ~105 độ
  }

  function updateTowerLamps(t) {
    if (towerState === 'run') {
      lampMats.green.emissiveIntensity = 1.65;
      lampMats.amber.emissiveIntensity = 0.05;
      lampMats.red.emissiveIntensity = 0.05;
    } else if (towerState === 'idle') {
      lampMats.green.emissiveIntensity = 0.05;
      lampMats.amber.emissiveIntensity = 1.35;
      lampMats.red.emissiveIntensity = 0.05;
    } else if (towerState === 'manual') {
      lampMats.green.emissiveIntensity = 0.05;
      lampMats.amber.emissiveIntensity = 1.05 + 0.35 * Math.sin(t * 3.0);
      lampMats.red.emissiveIntensity = 0.05;
    } else if (towerState === 'fault') {
      const on = Math.sin(t * Math.PI * 4.5) > 0;
      lampMats.green.emissiveIntensity = 0.05;
      lampMats.amber.emissiveIntensity = 0.05;
      lampMats.red.emissiveIntensity = on ? 2.1 : 0.12;
    } else if (towerState === 'estop') {
      const on = Math.sin(t * Math.PI * 7.0) > 0;
      lampMats.green.emissiveIntensity = 0.05;
      lampMats.amber.emissiveIntensity = 0.05;
      lampMats.red.emissiveIntensity = on ? 2.4 : 0.08;
    }
  }

  function setTowerLamp(state) {
    towerState = state || 'idle';
    updateTowerLamps(animTime);
  }

  function setPartHighlight(partIdx, isNg) {
    if (partIdx < 0 || partIdx >= partMeshes.length) return;
    const mesh = partMeshes[partIdx];
    if (isNg) {
      mesh.material.color.setHex(0xef4444);
      mesh.material.emissive.setHex(0xb91c1c);
      mesh.material.emissiveIntensity = 0.55;
    } else {
      mesh.material.color.setHex(mesh.userData.baseColor);
      mesh.material.emissive.setHex(0x000000);
      mesh.material.emissiveIntensity = 0;
    }
  }

  function getNgTrayDropPos(ngCount = 0) {
    const idx = Math.max(0, Math.floor(ngCount || 0));
    const slot = NG_TRAY_SLOTS[idx % NG_TRAY_SLOTS.length];
    const layer = Math.floor(idx / NG_TRAY_SLOTS.length);
    return [slot[0], slot[1], slot[2] + layer * 0.022];
  }

  function tickVisuals(dtSec = 0) {
    const dt = Math.min(0.1, Math.max(0, Number(dtSec) || 0));
    animTime += dt;

    // 1. Nội suy mượt chuyển động góc nhìn Camera
    if (camAnim) {
      camAnim.elapsed += dt;
      const t = Math.min(1, camAnim.elapsed / camAnim.duration);
      const ease = 1 - Math.pow(1 - t, 3);
      camera.position.lerpVectors(camAnim.startPos, camAnim.endPos, ease);
      controls.target.lerpVectors(camAnim.startTarget, camAnim.endTarget, ease);
      controls.update();
      if (t >= 1) {
        camAnim = null;
      }
    }

    // 2. Đóng/mở mượt bản lề cửa tủ PLC
    if (Math.abs(doorTargetAngle - doorCurrentAngle) > 1e-4) {
      const alpha = 1 - Math.exp(-9.0 * dt);
      doorCurrentAngle += (doorTargetAngle - doorCurrentAngle) * alpha;
      doorPivot.rotation.z = doorCurrentAngle;
    } else if (doorCurrentAngle !== doorTargetAngle) {
      doorCurrentAngle = doorTargetAngle;
      doorPivot.rotation.z = doorCurrentAngle;
    }

    // 3. Nhấp nháy / phát sáng đèn tháp tín hiệu
    updateTowerLamps(animTime);

    // 4. Tia laser quét vùng camera FOV qua lại trên thùng phôi
    if (cameraFovGroup.visible) {
      scanPlane.position.y = Math.sin(animTime * 2.1) * 0.25;
    }

    // 5. Vòng sáng nhấp nháy khi cảnh báo tụt áp suất hút
    if (vacFaultActive && vacGroup.visible) {
      const pulse = 0.5 + 0.5 * Math.sin(animTime * 14.0);
      vacGroup.scale.setScalar(0.95 + 0.30 * pulse);
      vacTorusMat.opacity = 0.55 + 0.45 * pulse;
      vacCoreMat.opacity = 0.35 + 0.55 * pulse;
    }
  }

  function resize() {
    const cw = containerEl.clientWidth || (typeof window !== 'undefined' ? window.innerWidth : 1280) || 1280;
    const ch = containerEl.clientHeight || (typeof window !== 'undefined' ? window.innerHeight : 720) || 720;
    camera.aspect = cw / ch;
    camera.updateProjectionMatrix();
    renderer.setSize(cw, ch);
  }

  // Khởi tạo tư thế khung hình 0 nếu simData có sẵn dữ liệu
  if (simData && Array.isArray(simData.linkMats) && simData.linkMats.length > 0) {
    applyLinkMatrices(simData.linkMats[0]);
  }
  if (simData && Array.isArray(simData.partMats) && simData.partMats.length > 0) {
    applyPartMatrices(simData.partMats[0]);
  }
  if (simData && Array.isArray(simData.tcpPos) && simData.tcpPos.length > 0) {
    const vac0 = Array.isArray(simData.vacuum) ? Boolean(simData.vacuum[0]) : false;
    setTcpState(simData.tcpPos[0], null, vac0, false);
  }
  setTowerLamp('idle');

  report(1.0, 'Sẵn sàng hiển thị UR5e Digital Twin');

  return {
    scene,
    camera,
    renderer,
    controls,
    linkMeshes,
    partMeshes,
    applyLinkMatrices,
    applyPartMatrices,
    setTcpState,
    pushTrailPoint,
    clearTrail,
    setTrailFromHistory,
    setCameraPreset,
    setFactoryVisible,
    setCameraFovVisible,
    setAxesVisible,
    setTrailVisible,
    setCabinetDoorOpen,
    setTowerLamp,
    setPartHighlight,
    getNgTrayDropPos,
    tickVisuals,
    resize
  };
}
