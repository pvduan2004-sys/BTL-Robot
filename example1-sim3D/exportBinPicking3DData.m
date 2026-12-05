function exportBinPicking3DData()
%exportBinPicking3DData Trình xuất dữ liệu MATLAB không giao diện cho quỹ đạo UR5e thật (IK + CHOMP + TOPP-RA)
%   Tính toán toàn bộ 8 chu kỳ gắp - thả bằng mô hình robot UR5e thật của dự án,
%   inverseKinematics, exampleHelperCHOMPMotionPlanner và contopptraj, sau đó lưu:
%     1. BinPicking_Light3D_TrajCache.mat (nạp tức thì cho runBinPickingLight3D.m)
%     2. binpicking_sim_data.json (ma trận 4x4 từng khâu & chi tiết PVC cho Trình xem 3D WebGL 60 FPS)

rootDir = fileparts(mfilename('fullpath'));
cd(rootDir);

addpath(fullfile(rootDir, 'Initialize'));
addpath(fullfile(rootDir, 'Initialize', 'Buses'));
addpath(fullfile(rootDir, 'Initialize', 'Enums'));
addpath(fullfile(rootDir, 'MotionPlanning'));
addpath(fullfile(rootDir, 'Perception'));
addpath(fullfile(rootDir, 'Perception', 'meshes'));
addpath(fullfile(rootDir, 'Perception', 'models'));

fprintf('=== Đang xuất quỹ đạo gắp vật thể UR5e thật (Chế độ không giao diện / Headless) ===\n');
t0 = tic;

rbt = loadrobot('universalUR5e', 'DataFormat', 'row');
ur5e = exampleHelperAddGripper(rbt, GripperTypeEnum.Vacuum);

robotZ = 0.625001;
homePos = deg2rad([-15 -126 113 -80 -91 76]);

maxqd = pi / 1.3;
maxqdd = deg2rad(180);
vellimits = repmat([-maxqd; maxqd], 1, 6);
accellimits = repmat([-maxqdd; maxqdd], 1, 6);

binLength = 1.6 * 0.24;
binWidth  = 1.42 * 0.4;
binHeight = 0.03;
binCenterPosition = [0.48 0 0.55];
binRotation = 0;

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

parts = repmat(struct('name', '', 'shortLabel', '', 'pos', [0 0 0], ...
    'yawDeg', 0, 'T_init', eye(4)), 1, numParts);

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
        posRobot = [loc(1), -loc(2), loc(3) - robotZ];
        yawRad = -rotZ;
        T0 = trvec2tform(posRobot) * eul2tform([yawRad, 0, 0], 'ZYX');

        parts(count).name = key;
        parts(count).shortLabel = [shortLbl '-shape'];
        parts(count).pos = posRobot;
        parts(count).yawDeg = rad2deg(yawRad);
        parts(count).T_init = T0;
        count = count + 1;
    end
end

dropPoses = zeros(numParts, 3);
for i = 1:numParts
    if i > numParts - 1
        dropPoses(i, :) = [0.01, 0.59, -0.018];
    else
        dropPoses(i, :) = [0.01 + (i - 1) * 0.07, 0.75, -0.018];
    end
end
zTablePart = -0.0773 + 0.0178;

ik = inverseKinematics('RigidBodyTree', ur5e, 'SolverAlgorithm', 'BFGSGradientProjection');
ik.SolverParameters.MaxIterations = 800;
ik.SolverParameters.SolutionTolerance = 1e-4;
ikWeights = [1 1 1 1 1 1];

clear exampleHelperCHOMPMotionPlanner;

fps = 30;
dt = 1 / fps;

framesQ = [];
framesPartIdx = [];
framesVacuum = [];
framesStatus = {};
framesPickedCnt = [];
framesSettle = struct('frameIdx', {}, 'partIdx', {}, 'T_final', {});

pickedMask = false(1, numParts);
qCurr = homePos;

nHold = round(0.4 * fps);
framesQ = [framesQ; repmat(qCurr, nHold, 1)];
framesPartIdx = [framesPartIdx; zeros(nHold, 1)];
framesVacuum = [framesVacuum; false(nHold, 1)];
framesStatus = [framesStatus; repmat({'Home position - 8 PVC fittings detected'}, nHold, 1)];
framesPickedCnt = [framesPickedCnt; zeros(nHold, 1)];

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

    fprintf('  [%d/%d] Đang hoạch định %s...\n', stepNum, numParts, pObj.shortLabel);

    obsIdx = find(~pickedMask);
    numObs = numel(obsIdx);
    obstaclePose = zeros(max(1, numObs), 4);
    for o = 1:numObs
        obstaclePose(o, 1:3) = parts(obsIdx(o)).pos;
        obstaclePose(o, 4) = parts(obsIdx(o)).yawDeg;
    end

    % A) Gắp vật (Pick)
    pickPos = refPose + [0, 0, 0.01];
    pickEul = [deg2rad(pObj.yawDeg), pi, 0];
    T_pick = trvec2tform(pickPos) * eul2tform(pickEul, 'ZYX');
    [qPick, ~] = ik('tcp', T_pick, ikWeights, qCurr);

    pickPath = exampleHelperCHOMPMotionPlanner(uint8(TargetEnvs.Sim3d), ...
        binLength, binWidth, binHeight, binCenterPosition, binRotation, ...
        double(numObs), obstaclePose, [qCurr; qPick], uint8(GripperTypeEnum.Vacuum), 0);
    qPickTraj = iSmoothTraj(pickPath, vellimits, accellimits, dt);

    nSeg = size(qPickTraj, 1);
    framesQ = [framesQ; qPickTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Approaching %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nSeg, 1)]; %#ok<AGROW>

    qAtPick = qPickTraj(end, :);
    T_tcp_pick = getTransform(ur5e, qAtPick, 'tcp');
    tcpToPartTforms{partIdx} = T_tcp_pick \ pObj.T_init;

    nVac = max(3, round(0.15 * fps));
    framesQ = [framesQ; repmat(qAtPick, nVac, 1)]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; repmat(partIdx, nVac, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; true(nVac, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Vacuum ON - Grasped %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nVac, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nVac, 1)]; %#ok<AGROW>

    % B) Đặt vật (Place)
    dropPos = dropPoses(stepNum, :);
    T_place = trvec2tform(dropPos) * eul2tform([0, pi, 0], 'ZYX');
    [qPlace, ~] = ik('tcp', T_place, ikWeights, homePos);

    placePath = exampleHelperCHOMPMotionPlanner(uint8(TargetEnvs.Sim3d), ...
        binLength, binWidth, binHeight, binCenterPosition, binRotation, ...
        double(numObs), obstaclePose, [qAtPick; homePos; qPlace], uint8(GripperTypeEnum.Vacuum), 0);
    qPlaceTraj = iSmoothTraj(placePath, vellimits, accellimits, dt);

    nSeg = size(qPlaceTraj, 1);
    framesQ = [framesQ; qPlaceTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; repmat(partIdx, nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; true(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Transporting %s to Sorting Table (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum - 1, nSeg, 1)]; %#ok<AGROW>

    qAtPlace = qPlaceTraj(end, :);
    T_tcp_place = getTransform(ur5e, qAtPlace, 'tcp');
    T_release = T_tcp_place * tcpToPartTforms{partIdx};
    eulRel = tform2eul(T_release, 'ZYX');
    T_settled = trvec2tform([T_release(1,4), T_release(2,4), zTablePart]) * eul2tform([eulRel(1), 0, 0], 'ZYX');
    framesSettle(end + 1) = struct('frameIdx', size(framesQ, 1) + 1, 'partIdx', partIdx, 'T_final', T_settled); %#ok<AGROW>

    framesQ = [framesQ; repmat(qAtPlace, nVac, 1)]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nVac, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nVac, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Vacuum OFF - Placed %s (%d/%d)', pObj.shortLabel, stepNum, numParts)}, nVac, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum, nVac, 1)]; %#ok<AGROW>

    % C) Quay về Home (Return Home)
    qHomeTraj = iSmoothTraj([qAtPlace; homePos], vellimits, accellimits, dt);
    nSeg = size(qHomeTraj, 1);
    framesQ = [framesQ; qHomeTraj]; %#ok<AGROW>
    framesPartIdx = [framesPartIdx; zeros(nSeg, 1)]; %#ok<AGROW>
    framesVacuum = [framesVacuum; false(nSeg, 1)]; %#ok<AGROW>
    framesStatus = [framesStatus; repmat({sprintf('Returning to Home (%d/%d placed)', stepNum, numParts)}, nSeg, 1)]; %#ok<AGROW>
    framesPickedCnt = [framesPickedCnt; repmat(stepNum, nSeg, 1)]; %#ok<AGROW>

    qCurr = qHomeTraj(end, :);
end

nEnd = round(0.6 * fps);
framesQ = [framesQ; repmat(qCurr, nEnd, 1)];
framesPartIdx = [framesPartIdx; zeros(nEnd, 1)];
framesVacuum = [framesVacuum; false(nEnd, 1)];
framesStatus = [framesStatus; repmat({'Completed! All 8/8 PVC parts sorted.'}, nEnd, 1)];
framesPickedCnt = [framesPickedCnt; repmat(numParts, nEnd, 1)];

totalFrames = size(framesQ, 1);

% 1) Lưu bộ nhớ đệm MATLAB để runBinPickingLight3D mở tức thì
cacheFile = fullfile(rootDir, 'BinPicking_Light3D_TrajCache.mat');
save(cacheFile, 'framesQ', 'framesPartIdx', 'framesVacuum', 'framesStatus', ...
    'framesPickedCnt', 'framesSettle', 'tcpToPartTforms');
fprintf('  Đã lưu bộ nhớ đệm MATLAB: %s (%d khung hình)\n', cacheFile, totalFrames);

% 2) Tính động học thuận (FK) từng khung hình cho toàn bộ khâu robot & 8 chi tiết PVC -> JSON
fprintf('  Đang tính động học thuận (FK) cho %d khung hình...\n', totalFrames);
baseBody = 'base_link_inertia';
if ~any(strcmp(ur5e.BodyNames, baseBody))
    baseBody = 'base_link';
end
bodyNames = {baseBody, 'shoulder_link', 'upper_arm_link', 'forearm_link', ...
    'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'IO_Coupling', 'EPick', 'Tube', 'tcp'};
nBodies = numel(bodyNames);

% Độ lệch cục bộ trực quan chính xác theo URDF & exampleHelperAddGripper (RPY = XYZ intrinsic / đảo ngược ZYX)
rpy2t = @(xyz, rpy) trvec2tform(xyz) * eul2tform([rpy(3), rpy(2), rpy(1)], 'ZYX');
tEpick = eul2tform([0 0 pi/2]); tEpick(1:3,4) = [0; 0; 0.101-0.0139];
tTube  = eye(4);                tTube(1:3,4)  = [0; 0; -0.007];
tBell  = eul2tform([0 0 -pi/2]); tBell(1:3,4) = [-0.030; 0; -0.02];

visualOffsets = {
    rpy2t([0 0 0],        [0 0 pi])
    rpy2t([0 0 0],        [0 0 pi])
    rpy2t([0 0 0.138],    [pi/2 0 -pi/2])
    rpy2t([0 0 0.007],    [pi/2 0 -pi/2])
    rpy2t([0 0 -0.127],   [pi/2 0 0])
    rpy2t([0 0 -0.0997],  [0 0 0])
    rpy2t([0 0 -0.0989],  [pi/2 0 0])
    eul2tform([pi 0 0])
    tEpick
    tTube
    tBell
};

% Làm phẳng ma trận 4x4 theo cột (làm tròn 4 chữ số thập phân để JSON gọn nhẹ)
linkMats = zeros(totalFrames, nBodies * 16);
partMats = zeros(totalFrames, numParts * 16);
tcpPos   = zeros(totalFrames, 3);

currPartT = cell(1, numParts);
for i = 1:numParts
    currPartT{i} = parts(i).T_init;
end

settleMap = zeros(1, totalFrames);
for s = 1:numel(framesSettle)
    settleMap(min(totalFrames, framesSettle(s).frameIdx)) = s;
end

for f = 1:totalFrames
    q = framesQ(f, :);
    for b = 1:nBodies
        T = getTransform(ur5e, q, bodyNames{b});
        Tvis = T * visualOffsets{b};
        linkMats(f, (b-1)*16 + (1:16)) = round(Tvis(:)', 4);
        if b == nBodies
            T_tcp = T;
            tcpPos(f, :) = round(T(1:3, 4)', 4);
        end
    end
    pIdx = framesPartIdx(f);
    if pIdx > 0
        currPartT{pIdx} = T_tcp * tcpToPartTforms{pIdx};
    end
    if settleMap(f) > 0
        sInfo = framesSettle(settleMap(f));
        currPartT{sInfo.partIdx} = sInfo.T_final;
    end
    for p = 1:numParts
        Tp = currPartT{p};
        partMats(f, (p-1)*16 + (1:16)) = round(Tp(:)', 4);
    end
end

out = struct();
out.fps = fps;
out.totalFrames = totalFrames;
out.robotZ = robotZ;
out.bodyNames = bodyNames;
out.partNames = {parts.name};
out.partLabels = {parts.shortLabel};
out.vacuum = uint8(framesVacuum(:)');
out.pickedCount = framesPickedCnt(:)';
out.status = framesStatus(:)';
out.tcpPos = tcpPos;
out.linkMats = linkMats;
out.partMats = partMats;

jsonFile = fullfile(rootDir, 'binpicking_sim_data.json');
fid = fopen(jsonFile, 'w');
fwrite(fid, jsonencode(out), 'char');
fclose(fid);
fprintf('  Đã lưu JSON cho Trình xem 60 FPS: %s (%.1f MB) trong %.1fs\n', ...
    jsonFile, dir(jsonFile).bytes / 1e6, toc(t0));
fprintf('EXPORT_DONE_OK\n');
end

function qTraj = iSmoothTraj(path, vellimits, accellimits, dt)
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
    nPts = size(cleanPath, 1);
    tOrig = linspace(0, max(0.8, 0.25 * nPts), nPts);
    tGrid = 0:dt:tOrig(end);
    qTraj = interp1(tOrig, cleanPath, tGrid, 'pchip');
end
end
