function runBinPickingLight3D(exportMP4)
%runBinPickingLight3D Trình trực quan hóa 3D Gắp vật thể nhẹ 30-60 FPS (KHÔNG cần Unreal Engine)
%   Sử dụng đúng robot UR5e + Tay hút chân không Robotiq EPick, các lưới STL của cảnh,
%   Động học ngược (IK), bộ hoạch định tránh va chạm CHOMP và bộ tạo quỹ đạo TOPP-RA
%   từ example1-sim3D, hiển thị mượt mà trực tiếp trên đồ họa 3D của MATLAB.
%
%   Cách sử dụng:
%       runBinPickingLight3D        % Phát lại 3D tương tác (Tạm dừng/Phát lại/Tốc độ/Xuất MP4)
%       runBinPickingLight3D(true)  % Tự động xuất thêm video BinPicking_UR5e_Demo.mp4

if nargin < 1
    exportMP4 = false;
end

rootDir = fileparts(mfilename('fullpath'));
cd(rootDir);

% Thêm các thư mục dự án cần thiết (nhanh, không khởi động Simulink/Unreal nặng nề)
addpath(fullfile(rootDir, 'Initialize'));
addpath(fullfile(rootDir, 'Initialize', 'Buses'));
addpath(fullfile(rootDir, 'Initialize', 'Enums'));
addpath(fullfile(rootDir, 'MotionPlanning'));
addpath(fullfile(rootDir, 'Perception'));
addpath(fullfile(rootDir, 'Perception', 'meshes'));
addpath(fullfile(rootDir, 'Perception', 'models'));

fprintf('\n==============================================================\n');
fprintf(' Gắp vật thể thông minh UR5e - MATLAB 3D Nhẹ (Không cần UE)\n');
fprintf('==============================================================\n');

%% 1. Nạp mô hình Robot (UR5e + Tay hút chân không Robotiq EPick)
fprintf('[1/4] Đang nạp robot UR5e + Tay hút chân không...\n');
rbt = loadrobot('universalUR5e', 'DataFormat', 'row');
ur5e = exampleHelperAddGripper(rbt, GripperTypeEnum.Vacuum);

robotZ = 0.625001; % Độ cao chân đế robot so với mặt sàn thế giới
homePos = deg2rad([-15 -126 113 -80 -91 76]);

% Giới hạn vận tốc & gia tốc khớp (giống initRobotModelParam.m)
maxqd = pi / 1.3;
maxqdd = deg2rad(180);
vellimits = repmat([-maxqd; maxqd], 1, 6);
accellimits = repmat([-maxqdd; maxqdd], 1, 6);

% Thông số thùng chứa (giống initRobotModelParam.m)
binLength = 1.6 * 0.24;
binWidth  = 1.42 * 0.4;
binHeight = 0.03;
binCenterPosition = [0.48 0 0.55];
binRotation = 0;

%% 2. Khởi tạo 8 chi tiết PVC bán ngẫu nhiên (Phân bố giống hệt Sim3D)
fprintf('[2/4] Đang khởi tạo 8 chi tiết PVC (dạng I, X, L, T)...\n');
rng('default');
modelKeys = ["Ishape", "Xshape", "Lshape", "Tshape"];
numInstEachObj = 2;
baseLocations = [ ...
    0.38 -0.19 0.57;
    0.38  0.06 0.57;
    0.34  0.14 0.57;
    0.47  0.20 0.57;
    0.48  0.00 0.57;
    0.47 -0.15 0.57;
    0.55  0.10 0.57;
    0.57 -0.10 0.57];

numParts = numInstEachObj * numel(modelKeys);
accessIdx = randperm(numParts);

% Nạp trước & giản lược lưới STL PVC để đạt tốc độ dựng hình 60 FPS
meshCache = struct();
for k = 1:numel(modelKeys)
    key = char(modelKeys(k));
    stlPath = fullfile(rootDir, 'Perception', 'models', [key '.stl']);
    tr = stlread(stlPath);
    F = double(tr.ConnectivityList);
    V = double(tr.Points) * 1.1; % tỷ lệ 1.1x giống hệt trong Sim3D
    if size(F, 1) > 2500
        [F, V] = reducepatch(F, V, min(1.0, 2200 / size(F, 1)));
    end
    meshCache.(key) = struct('Faces', F, 'Vertices', V);
end

colorMap = struct( ...
    'Ishape', [0.22 0.56 0.90], ... % Xanh dương
    'Lshape', [0.95 0.55 0.18], ... % Cam ấm
    'Tshape', [0.20 0.72 0.46], ... % Xanh ngọc lục bảo
    'Xshape', [0.85 0.30 0.38]);    % Đỏ san hô

parts = repmat(struct('name', '', 'shortLabel', '', 'pos', [0 0 0], ...
    'yawDeg', 0, 'T_init', eye(4), 'color', [0.8 0.8 0.8]), 1, numParts);

count = 1;
for mIdx = 1:numel(modelKeys)
    key = char(modelKeys(mIdx));
    shortLbl = erase(key, 'shape');
    for j = 1:numInstEachObj
        loc = baseLocations(accessIdx(count), :);
        if mod(count, 2) ~= 0
            rotZ = (1/12) * 2 * pi;
        else
            rotZ = (1/6) * 2 * pi;
        end
        % Quy đổi trục Y từ Sim3D Unreal -> hệ tọa độ MATLAB/Robot (đảo dấu Y, trừ robotZ)
        posRobot = [loc(1), -loc(2), loc(3) - robotZ];
        yawRad = -rotZ;
        T0 = trvec2tform(posRobot) * eul2tform([yawRad, 0, 0], 'ZYX');

        parts(count).name = key;
        parts(count).shortLabel = [shortLbl '-shape'];
        parts(count).pos = posRobot;
        parts(count).yawDeg = rad2deg(yawRad);
        parts(count).T_init = T0;
        parts(count).color = colorMap.(key);
        count = count + 1;
    end
end

% Vị trí thả trên bàn phân loại (bố trí giống hệt Stateflow TaskPlanner)
dropPoses = zeros(numParts, 3);
for i = 1:numParts
    if i > numParts - 1
        dropPoses(i, :) = [0.01, 0.59, -0.018];
    else
        dropPoses(i, :) = [0.01 + (i - 1) * 0.07, 0.75, -0.018];
    end
end
zTablePart = -0.0773 + 0.0178; % Mặt bàn (-0.0773) + nửa chiều cao chi tiết PVC tỷ lệ 1.1x

%% 3. Hoạch định trước toàn bộ 8 quỹ đạo gắp - thả (IK + CHOMP + TOPP-RA, có cache để chạy lại tức thì)
cacheFile = fullfile(rootDir, 'BinPicking_Light3D_TrajCache.mat');
fps = 30;
dt = 1 / fps;

if exist(cacheFile, 'file')
    fprintf('[3/4] Đang nạp quỹ đạo IK + CHOMP + TOPP-RA từ bộ nhớ đệm (tức thì)...\n');
    cData = load(cacheFile);
    framesQ = cData.framesQ;
    framesPartIdx = cData.framesPartIdx;
    framesVacuum = cData.framesVacuum;
    framesStatus = cData.framesStatus;
    framesPickedCnt = cData.framesPickedCnt;
    framesSettle = cData.framesSettle;
    tcpToPartTforms = cData.tcpToPartTforms;
    totalFrames = size(framesQ, 1);
    fprintf('  Đã nạp %d khung hình mượt (%.1fs @ %d FPS) từ bộ nhớ đệm.\n', totalFrames, totalFrames / fps, fps);
else
fprintf('[3/4] Đang hoạch định quỹ đạo tránh va chạm (IK + CHOMP + TOPP-RA)...\n');
tPlanStart = tic;

ik = inverseKinematics('RigidBodyTree', ur5e, 'SolverAlgorithm', 'BFGSGradientProjection');
ik.SolverParameters.MaxIterations = 800;
ik.SolverParameters.SolutionTolerance = 1e-4;
ikWeights = [1 1 1 1 1 1];

clear exampleHelperCHOMPMotionPlanner;

% Cấp phát trước các mảng khung hình theo dòng thời gian
framesQ = [];
framesPartIdx = [];   % 0 = không mang vật, 1..8 = chỉ số chi tiết đang mang
framesVacuum = [];    % logic (bật/tắt chân không)
framesStatus = {};    % chuỗi trạng thái cho từng khung hình
framesPickedCnt = []; % số lượng chi tiết đã hoàn thành
framesSettle = struct('frameIdx', {}, 'partIdx', {}, 'T_final', {});

pickedMask = false(1, numParts);
qCurr = homePos;

% Dừng nhẹ ban đầu tại vị trí Home (0.4s)
nHold = round(0.4 * fps);
framesQ = [framesQ; repmat(qCurr, nHold, 1)];
framesPartIdx = [framesPartIdx; zeros(nHold, 1)];
framesVacuum = [framesVacuum; false(nHold, 1)];
framesStatus = [framesStatus; repmat({'Home position - Detecting 8 PVC parts'}, nHold, 1)];
framesPickedCnt = [framesPickedCnt; zeros(nHold, 1)];

% Lưu ma trận biến đổi tương đối T_tcp_to_part cho từng chi tiết đã gắp
tcpToPartTforms = repmat({eye(4)}, 1, numParts);

for stepNum = 1:numParts
    remIdx = find(~pickedMask);
    remGT = zeros(numel(remIdx), 6);
    for r = 1:numel(remIdx)
        p = parts(remIdx(r));
        remGT(r, 1:3) = p.pos;
        remGT(r, 4) = p.yawDeg;
    end

    [refPose, selLocal] = exampleHelperSelectPartForMEXPlanner(remGT, binCenterPosition);
    partIdx = remIdx(selLocal);
    pickedMask(partIdx) = true;
    pObj = parts(partIdx);

    fprintf('  [%d/%d] Đang hoạch định %s tại [%.2f, %.2f, %.3f]...\n', ...
        stepNum, numParts, pObj.shortLabel, refPose(1), refPose(2), refPose(3));

    % Vật cản = tất cả các chi tiết CHƯA gắp còn lại
    obsIdx = find(~pickedMask);
    numObs = numel(obsIdx);
    obstaclePose = zeros(max(1, numObs), 4);
    for o = 1:numObs
        obstaclePose(o, 1:3) = parts(obsIdx(o)).pos;
        obstaclePose(o, 4) = parts(obsIdx(o)).yawDeg;
    end

    % --- A) Giải IK cho tư thế GẮP (cao hơn tâm chi tiết 1 cm, TCP hướng thẳng xuống) ---
    pickPos = refPose + [0, 0, 0.01];
    pickEul = [deg2rad(pObj.yawDeg), pi, 0];
    T_pick = trvec2tform(pickPos) * eul2tform(pickEul, 'ZYX');
    [qPick, ~] = ik('tcp', T_pick, ikWeights, qCurr);

    % Hoạch định quỹ đạo gắp qua CHOMP + TOPP-RA
    pickPath = exampleHelperCHOMPMotionPlanner(uint8(TargetEnvs.Sim3d), ...
        binLength, binWidth, binHeight, binCenterPosition, binRotation, ...
        double(numObs), obstaclePose, [qCurr; qPick], uint8(GripperTypeEnum.Vacuum), 0);
    qPickTraj = iSmoothTrajectory(pickPath, vellimits, accellimits, dt);

    nSeg = size(qPickTraj, 1);
    framesQ = [framesQ; qPickTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Approaching %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nSeg, 1)]; %#ok<AGROW>

    % Tính biến đổi tương đối giữa TCP và chi tiết PVC tại thời điểm gắp
    qAtPick = qPickTraj(end, :);
    T_tcp_pick = getTransform(ur5e, qAtPick, 'tcp');
    tcpToPartTforms{partIdx} = T_tcp_pick \ pObj.T_init;

    % Dừng ngắn bật hút chân không Vacuum ON (0.15s)
    nVac = max(3, round(0.15 * fps));
    framesQ = [framesQ; repmat(qAtPick, nVac, 1)]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; repmat(partIdx, nVac, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; true(nVac, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Vacuum ON - Grasped %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nVac, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nVac, 1)]; %#ok<AGROW>

    % --- B) Giải IK cho tư thế ĐẶT trên bàn phân loại ---
    dropPos = dropPoses(stepNum, :);
    T_place = trvec2tform(dropPos) * eul2tform([0, pi, 0], 'ZYX');
    [qPlace, ~] = ik('tcp', T_place, ikWeights, homePos);

    % Hoạch định quỹ đạo đặt (gắp -> lùi về home -> đặt) qua CHOMP + TOPP-RA
    placePath = exampleHelperCHOMPMotionPlanner(uint8(TargetEnvs.Sim3d), ...
        binLength, binWidth, binHeight, binCenterPosition, binRotation, ...
        double(numObs), obstaclePose, [qAtPick; homePos; qPlace], uint8(GripperTypeEnum.Vacuum), 0);
    qPlaceTraj = iSmoothTrajectory(placePath, vellimits, accellimits, dt);

    nSeg = size(qPlaceTraj, 1);
    framesQ = [framesQ; qPlaceTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; repmat(partIdx, nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; true(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Transporting %s to Sorting Table (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nSeg, 1)]; %#ok<AGROW>

    % Ghi nhận tư thế ổn định cuối cùng trên bàn tại thời điểm nhả vật
    qAtPlace = qPlaceTraj(end, :);
    T_tcp_place = getTransform(ur5e, qAtPlace, 'tcp');
    T_release = T_tcp_place * tcpToPartTforms{partIdx};
    % Đặt chi tiết nằm phẳng nhẹ nhàng lên bề mặt bàn phân loại
    eulRel = tform2eul(T_release, 'ZYX');
    T_settled = trvec2tform([T_release(1,4), T_release(2,4), zTablePart]) * eul2tform([eulRel(1), 0, 0], 'ZYX');
    framesSettle(end + 1) = struct('frameIdx', size(framesQ, 1) + 1, 'partIdx', partIdx, 'T_final', T_settled); %#ok<AGROW>

    % Dừng ngắn tắt hút chân không Vacuum OFF (0.15s)
    framesQ = [framesQ; repmat(qAtPlace, nVac, 1)]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nVac, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nVac, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Vacuum OFF - Placed %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nVac, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum, nVac, 1)]; %#ok<AGROW>

    % --- C) Quay về cấu hình Home ---
    homePath = [qAtPlace; homePos];
    qHomeTraj = iSmoothTrajectory(homePath, vellimits, accellimits, dt);
    nSeg = size(qHomeTraj, 1);
    framesQ = [framesQ; qHomeTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Returning to Home (%d/%d placed)', stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum, nSeg, 1)]; %#ok<AGROW>

    qCurr = qHomeTraj(end, :);
end

% Dừng giữ trạng thái hoàn tất ở cuối (0.6s)
nEnd = round(0.6 * fps);
framesQ = [framesQ; repmat(qCurr, nEnd, 1)];
framesPartIdx = [framesPartIdx; zeros(nEnd, 1)];
framesVacuum = [framesVacuum; false(nEnd, 1)];
framesStatus = [framesStatus; repmat({'Completed! All 8/8 PVC parts sorted.'}, nEnd, 1)];
framesPickedCnt = [framesPickedCnt; repmat(numParts, nEnd, 1)];

totalFrames = size(framesQ, 1);
fprintf('  Hoạch định hoàn tất sau %.1fs -> %d khung hình mượt (%.1fs @ %d FPS).\n', ...
    toc(tPlanStart), totalFrames, totalFrames / fps, fps);
try
    save(cacheFile, 'framesQ', 'framesPartIdx', 'framesVacuum', 'framesStatus', ...
        'framesPickedCnt', 'framesSettle', 'tcpToPartTforms');
catch
end
end

%% 4. Dựng cảnh 3D nhẹ trực tiếp trên MATLAB (30-60 FPS)
fprintf('[4/4] Đang khởi chạy Trình trực quan 3D Nhẹ...\n');

existingFig = findall(0, 'Type', 'figure', 'Tag', 'UR5eBinPickingLight3D');
if ~isempty(existingFig)
    close(existingFig);
end

fig = figure( ...
    'Name', 'UR5e Gắp vật thể thông minh - Chế độ 3D Nhẹ (Không cần Unreal Engine)', ...
    'Tag', 'UR5eBinPickingLight3D', ...
    'Color', [0.12 0.14 0.18], ...
    'Position', [100 70 1120 700], ...
    'Visible', 'off', ...
    'NumberTitle', 'off');

ax = axes('Parent', fig, 'Position', [0.04 0.11 0.92 0.80], ...
    'Color', [0.16 0.19 0.24], ...
    'XColor', [0.8 0.8 0.85], 'YColor', [0.8 0.8 0.85], 'ZColor', [0.8 0.8 0.85], ...
    'GridColor', [0.35 0.38 0.44], 'GridAlpha', 0.4, ...
    'XLim', [-0.45 0.95], 'YLim', [-0.95 1.00], 'ZLim', [-0.65 0.70], ...
    'DataAspectRatio', [1 1 1], 'PlotBoxAspectRatio', [1 1 1], ...
    'XGrid', 'on', 'YGrid', 'on', 'ZGrid', 'on', ...
    'NextPlot', 'add');
xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
view(ax, [132 28]);

% Thêm các lưới STL tĩnh của cảnh (Bệ đỡ, Thùng chứa, Bàn phân loại)
iAddStaticSTL(ax, fullfile(rootDir, 'Perception', 'meshes', 'binPickingStand_scaled.stl'), ...
    [1 1 1], trvec2tform([0 0 0.001 - robotZ]), [0.55 0.52 0.58], 0.95);

iAddStaticSTL(ax, fullfile(rootDir, 'Perception', 'meshes', 'Bin_STL_Scaled.stl'), ...
    [1 1 0.35], trvec2tform([0.48 0 0.55 - robotZ]) * eul2tform([pi/2 0 0], 'ZYX'), [0.24 0.30 0.68], 0.90);

iAddStaticSTL(ax, fullfile(rootDir, 'Perception', 'meshes', 'table_solid_scaled.stl'), ...
    [1 1 1], trvec2tform([0.15 0.68 0.40 - robotZ]), [0.62 0.46 0.44], 0.95);

iAddStaticSTL(ax, fullfile(rootDir, 'Perception', 'meshes', 'table_solid_scaled.stl'), ...
    [1 1 1], trvec2tform([0.15 -0.68 0.40 - robotZ]), [0.50 0.42 0.42], 0.65);

% Mặt sàn giúp tăng cảm giác chiều sâu
patch(ax, [-0.5 1.0 1.0 -0.5], [-1.0 -1.0 1.0 1.0], repmat(-robotZ, 1, 4), ...
    [0.20 0.22 0.26], 'EdgeColor', 'none', 'FaceAlpha', 0.85);

% Thêm 8 chi tiết PVC di chuyển được (mỗi chi tiết nằm trong hgtransform để cập nhật <0.1 ms/frame)
partXforms = gobjects(1, numParts);
for i = 1:numParts
    hg = hgtransform('Parent', ax, 'Matrix', parts(i).T_init);
    m = meshCache.(parts(i).name);
    patch('Parent', hg, 'Faces', m.Faces, 'Vertices', m.Vertices, ...
        'FaceColor', parts(i).color, 'EdgeColor', 'none', ...
        'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, 'DiffuseStrength', 0.75);
    partXforms(i) = hg;
end

% Vẽ robot UR5e lần đầu (các lần cập nhật sau dùng FastUpdate=true)
show(ur5e, framesQ(1, :), 'Parent', ax, 'PreservePlot', false, ...
    'FastUpdate', true, 'Visuals', 'on', 'Collisions', 'off', 'Frames', 'off');

% Chỉ báo chân không + vệt quỹ đạo TCP trực tiếp
tcp0 = getTransform(ur5e, framesQ(1, :), 'tcp');
hVacDot = plot3(ax, tcp0(1,4), tcp0(2,4), tcp0(3,4), 'o', ...
    'MarkerSize', 10, 'MarkerFaceColor', [0.1 0.95 0.5], 'MarkerEdgeColor', 'w', 'Visible', 'off');
hTrail = plot3(ax, nan, nan, nan, '-', 'Color', [0.25 0.85 1.0], 'LineWidth', 1.5);

% Chú giải màu sắc cho 4 loại chi tiết PVC
hLeg = gobjects(1, 4);
legLabels = {'Chữ I (I-shape)', 'Chữ L (L-shape)', 'Chữ T (T-shape)', 'Chữ X (X-shape)'};
legKeys = {'Ishape', 'Lshape', 'Tshape', 'Xshape'};
for k = 1:4
    hLeg(k) = plot3(ax, nan, nan, nan, 's', 'MarkerSize', 9, ...
        'MarkerFaceColor', colorMap.(legKeys{k}), 'MarkerEdgeColor', 'w');
end
lgd = legend(ax, hLeg, legLabels, 'Location', 'northeast', 'TextColor', 'w', 'Color', [0.14 0.16 0.20]);
lgd.EdgeColor = [0.4 0.45 0.5];

% Chiếu sáng
light('Parent', ax, 'Position', [1.2 -0.8 1.5], 'Style', 'infinite', 'Color', [0.95 0.95 1.0]);
light('Parent', ax, 'Position', [-1.0 1.2 1.0], 'Style', 'infinite', 'Color', [0.65 0.70 0.78]);
lighting(ax, 'gouraud');
rotate3d(ax, 'on');

hTitle = title(ax, 'UR5e Gắp vật thể (3D Nhẹ) - Sẵn sàng', ...
    'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');

% Trạng thái phát lại tương tác & các nút điều khiển
state = struct('isPaused', false, 'speed', 1, 'replayRequested', false, 'exportRequested', exportMP4);
setappdata(fig, 'pbState', state);

uicontrol('Parent', fig, 'Style', 'pushbutton', 'String', 'Tạm dừng / Tiếp tục', ...
    'Units', 'normalized', 'Position', [0.04 0.02 0.14 0.055], 'FontWeight', 'bold', ...
    'Callback', @(~,~) iTogglePause(fig));

uicontrol('Parent', fig, 'Style', 'pushbutton', 'String', 'Phát lại', ...
    'Units', 'normalized', 'Position', [0.20 0.02 0.10 0.055], 'FontWeight', 'bold', ...
    'Callback', @(~,~) iRequestReplay(fig));

hSpeedBtn = uicontrol('Parent', fig, 'Style', 'pushbutton', 'String', 'Tốc độ: 1x', ...
    'Units', 'normalized', 'Position', [0.32 0.02 0.11 0.055], 'FontWeight', 'bold', ...
    'Callback', @(src,~) iCycleSpeed(fig, src)); %#ok<NASGU>

uicontrol('Parent', fig, 'Style', 'pushbutton', 'String', 'Xuất MP4', ...
    'Units', 'normalized', 'Position', [0.45 0.02 0.12 0.055], 'FontWeight', 'bold', ...
    'Callback', @(~,~) iRequestExport(fig));

uicontrol('Parent', fig, 'Style', 'text', ...
    'String', 'Kéo chuột để xoay 3D | Cuộn để thu phóng | Chạy trực tiếp trên CPU/Iris Xe (Không cần Unreal Engine)', ...
    'Units', 'normalized', 'Position', [0.59 0.025 0.38 0.04], ...
    'BackgroundColor', [0.12 0.14 0.18], 'ForegroundColor', [0.75 0.80 0.88], 'HorizontalAlignment', 'right');

% Chỉ hiển thị cửa sổ sau khi toàn bộ lưới tĩnh, robot và nút điều khiển đã tạo xong
set(fig, 'Visible', 'on');
drawnow;

%% 5. Vòng lặp phát lại tương tác mượt (hỗ trợ ghi video MP4 tùy chọn)
settleMap = zeros(1, totalFrames);
for s = 1:numel(framesSettle)
    idxS = min(totalFrames, framesSettle(s).frameIdx);
    settleMap(idxS) = s;
end

keepRunning = true;
while keepRunning && isvalid(fig)
    st = getappdata(fig, 'pbState');
    doRecord = st.exportRequested;
    st.replayRequested = false;
    st.exportRequested = false;
    setappdata(fig, 'pbState', st);

    vidWriter = [];
    mp4Path = fullfile(rootDir, 'BinPicking_UR5e_Demo.mp4');
    if doRecord
        try
            vidWriter = VideoWriter(mp4Path, 'MPEG-4');
            vidWriter.FrameRate = fps;
            vidWriter.Quality = 90;
            open(vidWriter);
            fprintf('  Đang ghi video MP4 -> %s ...\n', mp4Path);
        catch ME
            warning('BinPickingLight3D:VideoWriterFailed', 'Không thể mở VideoWriter: %s', ME.message);
            vidWriter = [];
        end
    end

    % Đặt lại toàn bộ 8 chi tiết về vị trí ban đầu trong thùng & xóa vệt quỹ đạo
    for i = 1:numParts
        set(partXforms(i), 'Matrix', parts(i).T_init);
    end
    trailPts = nan(totalFrames, 3);
    set(hTrail, 'XData', nan, 'YData', nan, 'ZData', nan);

    fIdx = 1;
    tLast = tic;
    fpsSmooth = fps;

    while fIdx <= totalFrames && isvalid(fig)
        st = getappdata(fig, 'pbState');
        if st.replayRequested || st.exportRequested
            break;
        end
        if st.isPaused
            pause(0.05);
            tLast = tic;
            continue;
        end

        qNow = framesQ(fIdx, :);
        show(ur5e, qNow, 'Parent', ax, 'PreservePlot', false, ...
            'FastUpdate', true, 'Visuals', 'on', 'Collisions', 'off', 'Frames', 'off');

        T_tcp = getTransform(ur5e, qNow, 'tcp');
        trailPts(fIdx, :) = T_tcp(1:3, 4)';

        % Giữ lại 90 điểm quỹ đạo gần nhất để hiển thị gọn gàng
        tStart = max(1, fIdx - 90);
        set(hTrail, 'XData', trailPts(tStart:fIdx, 1), ...
                    'YData', trailPts(tStart:fIdx, 2), ...
                    'ZData', trailPts(tStart:fIdx, 3));

        % Di chuyển chi tiết PVC đang gắp theo TCP
        pCarried = framesPartIdx(fIdx);
        if pCarried > 0
            set(partXforms(pCarried), 'Matrix', T_tcp * tcpToPartTforms{pCarried});
        end

        % Kiểm tra xem có chi tiết nào vừa đặt xuống bàn giữa khung hình trước & hiện tại không
        if settleMap(fIdx) > 0
            sInfo = framesSettle(settleMap(fIdx));
            set(partXforms(sInfo.partIdx), 'Matrix', sInfo.T_final);
        end

        % Cập nhật chấm chỉ báo chân không
        if framesVacuum(fIdx)
            set(hVacDot, 'XData', T_tcp(1,4), 'YData', T_tcp(2,4), 'ZData', T_tcp(3,4), 'Visible', 'on');
            vacStr = 'BẬT';
        else
            set(hVacDot, 'Visible', 'off');
            vacStr = 'TẮT';
        end

        elapsed = toc(tLast);
        tLast = tic;
        if elapsed > 1e-4
            fpsSmooth = 0.85 * fpsSmooth + 0.15 * (1 / elapsed);
        end

        recTag = '';
        if ~isempty(vidWriter)
            recTag = ' [ĐANG GHI MP4]';
        end
        set(hTitle, 'String', sprintf('%s | Đã gắp: %d/%d | Chân không: %s | %.0f FPS%s', ...
            framesStatus{fIdx}, framesPickedCnt(fIdx), numParts, vacStr, fpsSmooth, recTag));

        drawnow limitrate;

        if ~isempty(vidWriter)
            writeVideo(vidWriter, getframe(fig));
            stepInc = 1; % ghi mượt từng khung hình
        else
            stepInc = st.speed;
            % Áp dụng các sự kiện đặt vật bị bỏ qua khi tốc độ > 1
            for skipK = (fIdx + 1):min(totalFrames, fIdx + stepInc - 1)
                if settleMap(skipK) > 0
                    sInfo = framesSettle(settleMap(skipK));
                    set(partXforms(sInfo.partIdx), 'Matrix', sInfo.T_final);
                end
            end
            % Căn nhịp nhẹ để phát 1x khớp đều với ~30 FPS
            remWait = (dt) - toc(tLast);
            if remWait > 0.002
                pause(remWait);
            end
        end

        fIdx = fIdx + stepInc;
    end

    if ~isempty(vidWriter)
        close(vidWriter);
        fprintf('  Đã lưu video MP4 thành công: %s\n', mp4Path);
    end

    % Giữ cửa sổ mở sau khi chạy xong để người dùng xoay 3D, bấm Phát lại hoặc Xuất MP4
    while isvalid(fig)
        st = getappdata(fig, 'pbState');
        if st.replayRequested || st.exportRequested
            break;
        end
        pause(0.1);
    end

    if ~isvalid(fig)
        keepRunning = false;
    end
end
end

%% ---- Các hàm hỗ trợ cục bộ ----
function qTraj = iSmoothTrajectory(path, vellimits, accellimits, dt)
% Loại bỏ các hàng liên tiếp gần trùng nhau để contopptraj không chia cho 0
cleanPath = path(1, :);
for r = 2:size(path, 1)
    if norm(path(r, :) - cleanPath(end, :)) > 1e-4
        cleanPath(end + 1, :) = path(r, :); %#ok<AGROW>
    end
end

if size(cleanPath, 1) < 2
    qTraj = cleanPath;
    return;
end

try
    numSamples = max(25, min(60, size(cleanPath, 1) * 5));
    [qT, ~, ~, tT] = contopptraj(cleanPath', vellimits', accellimits', NumSamples=numSamples);
    if tT(end) <= tT(1)
        qTraj = cleanPath;
        return;
    end
    tGrid = tT(1):dt:tT(end);
    if tGrid(end) < tT(end)
        tGrid(end + 1) = tT(end);
    end
    qTraj = interp1(tT, qT', tGrid, 'pchip');
catch
    % Phương án dự phòng nội suy bậc ba mượt nếu contopptraj gặp lỗi ở điểm biên
    nPts = size(cleanPath, 1);
    tOrig = linspace(0, max(0.8, 0.25 * nPts), nPts);
    tGrid = 0:dt:tOrig(end);
    qTraj = interp1(tOrig, cleanPath, tGrid, 'pchip');
end
end

function iAddStaticSTL(ax, stlPath, scaleVec, T, faceColor, faceAlpha)
tr = stlread(stlPath);
F = double(tr.ConnectivityList);
V = double(tr.Points) .* scaleVec;
hg = hgtransform('Parent', ax, 'Matrix', T);
patch('Parent', hg, 'Faces', F, 'Vertices', V, ...
    'FaceColor', faceColor, 'EdgeColor', 'none', 'FaceAlpha', faceAlpha, ...
    'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, 'DiffuseStrength', 0.70);
end

function iTogglePause(fig)
st = getappdata(fig, 'pbState');
st.isPaused = ~st.isPaused;
setappdata(fig, 'pbState', st);
end

function iRequestReplay(fig)
st = getappdata(fig, 'pbState');
st.isPaused = false;
st.replayRequested = true;
setappdata(fig, 'pbState', st);
end

function iCycleSpeed(fig, btn)
st = getappdata(fig, 'pbState');
if st.speed == 1
    st.speed = 2;
elseif st.speed == 2
    st.speed = 4;
else
    st.speed = 1;
end
set(btn, 'String', sprintf('Tốc độ: %dx', st.speed));
setappdata(fig, 'pbState', st);
end

function iRequestExport(fig)
st = getappdata(fig, 'pbState');
st.isPaused = false;
st.exportRequested = true;
setappdata(fig, 'pbState', st);
end
