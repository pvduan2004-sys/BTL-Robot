function isReady = prepareAndRunCPU(autoRun)
%prepareAndRunCPU Trình kiểm tra trước khi chạy, cấu hình CPU và khởi chạy mô hình
%   Chạy tập lệnh này từ thư mục example1-sim3D trong MATLAB R2024a trở lên:
%       prepareAndRunCPU        % Kiểm tra Add-On, cấu hình mô hình cho CPU, mở mô hình Simulink
%       prepareAndRunCPU(true)  % Tự động chạy mô phỏng nếu tất cả kiểm tra đều đạt

if nargin < 1
    autoRun = false;
end

rootDir = fileparts(mfilename('fullpath'));
cd(rootDir);
rehash;

fprintf('\n==============================================================\n');
fprintf(' Gắp vật thể thông minh (example1-sim3D) - Kiểm tra & Thiết lập\n');
fprintf('==============================================================\n\n');

%% 1. Mở Dự án MATLAB (MATLAB Project)
projFile = fullfile(rootDir, 'IntelligentBinPickingExampleWithSimulink.prj');
try
    currProj = matlab.project.rootProject;
catch
    currProj = [];
end

if isempty(currProj) || ~strcmpi(char(currProj.RootFolder), rootDir)
    fprintf('[1/4] Đang mở Dự án MATLAB...\n');
    openProject(projFile);
else
    fprintf('[1/4] Dự án MATLAB đã được mở sẵn: %s\n', currProj.RootFolder);
end

%% 2. Kiểm tra các Toolbox & Add-On bắt buộc
fprintf('\n[2/4] Đang kiểm tra các toolbox & Gói hỗ trợ bắt buộc...\n');
allOk = true;

requiredToolboxes = {
    'Simulink',                                'simulink'
    'Stateflow',                               'stateflow'
    'Robotics System Toolbox',                 'robotics'
    'Simulink 3D Animation',                   'sl3d'
    'Computer Vision Toolbox',                 'vision'
    'Deep Learning Toolbox',                   'nnet'
    'Image Processing Toolbox',                'images'
    'Optimization Toolbox',                    'optim'
    'Statistics and Machine Learning Toolbox', 'stats'
};

for k = 1:size(requiredToolboxes, 1)
    tbName = requiredToolboxes{k, 1};
    tbDir  = requiredToolboxes{k, 2};
    v = ver(tbDir);
    if ~isempty(v)
        fprintf('  [OK]        %s (%s)\n', tbName, v(1).Release);
    else
        fprintf('  [THIẾU]     %s\n', tbName);
        allOk = false;
    end
end

% Kiểm tra Gói hỗ trợ Pose Mask R-CNN & Mask R-CNN (tùy chọn - có sẵn chế độ dự phòng offline)
hasPoseMaskRCNN = ~isempty(which('vision.internal.cnn.supportpackages.IsPoseMaskRCNNInstalled'));
hasMaskRCNN = ~isempty(which('vision.internal.cnn.supportpackages.IsMaskRCNNInstalled'));
useOfflineMode = ~(hasPoseMaskRCNN && hasMaskRCNN);
if hasPoseMaskRCNN && hasMaskRCNN
    fprintf('  [OK]        Gói hỗ trợ Pose Mask R-CNN & Mask R-CNN (Chế độ Học sâu)\n');
else
    fprintf('  [THÔNG TIN] Chưa cài Pose Mask R-CNN / Mask R-CNN -> Bật chế độ dự phòng OFFLINE Scene+Depth (không cần đăng nhập MathWorks).\n');
end

% Kiểm tra mô hình robot UR5e
try
    rbtCheck = loadrobot('universalUR5e', 'DataFormat', 'row'); %#ok<NASGU>
    fprintf('  [OK]        Mô hình Robot UR5e (universalUR5e)\n');
catch ME
    fprintf('  [THIẾU]     Mô hình Robot UR5e: %s\n', ME.message);
    allOk = false;
end

% Kiểm tra khả năng dùng GPU (chỉ thông báo thông tin)
hasCUDA = false;
try
    if exist('canUseGPU', 'file')
        hasCUDA = logical(canUseGPU);
    end
catch
    hasCUDA = false;
end
if hasCUDA
    fprintf('  [THÔNG TIN] Phát hiện GPU CUDA (vẫn giữ chế độ CPU theo cấu hình; có thể đổi ExecutionEnvironment nếu muốn).\n');
else
    fprintf('  [THÔNG TIN] Không phát hiện GPU CUDA -> PoseMaskRCNNModel sẽ chạy trên CPU.\n');
end

% Kiểm tra trình biên dịch C++ (nếu thiếu, chuyển các khối Code generation sang Interpreted execution)
hasExternalCompiler = false;
try
    cComp = mex.getCompilerConfigurations('C++', 'Installed');
    if ~isempty(cComp)
        hasExternalCompiler = true;
        fprintf('  [OK]        Đã cài đặt trình biên dịch C++: %s\n', cComp(1).Name);
    else
        fprintf('  [THÔNG TIN] Chưa cài trình biên dịch C/C++ ngoài -> sẽ chuyển các khối ''Code generation'' sang ''Interpreted execution''.\n');
    end
catch
    fprintf('  [THÔNG TIN] Chưa cài trình biên dịch C/C++ ngoài -> sẽ chuyển các khối ''Code generation'' sang ''Interpreted execution''.\n');
end

%% 3. Mở & Cấu hình mô hình Simulink cho CPU (Không dùng MEX CHOMP)
fprintf('\n[3/4] Đang mở và cấu hình SimulinkModel/IntelligentBinPicking.slx...\n');
modelName = 'IntelligentBinPicking';
modelPath = fullfile(rootDir, 'SimulinkModel', [modelName '.slx']);

open_system(modelPath);

% Nếu có lần mô phỏng trước đang chạy hoặc tạm dừng, dừng lại trước để set_param & sim thành công
simStatus = get_param(modelName, 'SimulationStatus');
if ~strcmpi(simStatus, 'stopped')
    fprintf('  [THÔNG TIN] Mô hình hiện đang ở trạng thái ''%s'' -> đang dừng mô phỏng trước đó...\n', simStatus);
    set_param(modelName, 'SimulationCommand', 'stop');
    tWait = tic;
    while ~strcmpi(get_param(modelName, 'SimulationStatus'), 'stopped') && toc(tWait) < 15
        pause(0.2);
    end
end

% Làm mới tham số base workspace & xóa cache persistent để các thay đổi script có hiệu lực ngay
try
    evalin('base', 'clear exampleHelperCHOMPMotionPlanner PoseMaskRCNNModel; initRobotModelParam;');
    fprintf('  [OK]        Đã làm mới tham số workspace (imageSize = [%d %d], downSample = %d)\n', ...
        evalin('base', 'imageSize(1)'), evalin('base', 'imageSize(2)'), ...
        evalin('base', 'downSampleForTrajectoryWaypoints'));
catch ME
    fprintf('  [CẢNH BÁO]  Không thể làm mới initRobotModelParam: %s\n', ME.message);
end

poseBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, 'LookUnderMasks', 'all', 'BlockType', 'MATLABSystem', 'System', 'PoseMaskRCNNModel');
chompBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, 'LookUnderMasks', 'all', 'BlockType', 'MATLABSystem', 'System', 'MotionPlannerCHOMP');

dirtyChanged = false;
if ~isempty(poseBlocks)
    poseBlock = poseBlocks{1};
    if ~strcmpi(get_param(poseBlock, 'ExecutionEnvironment'), 'cpu')
        set_param(poseBlock, 'ExecutionEnvironment', 'cpu');
        fprintf('  [CẬP NHẬT]  %s -> ExecutionEnvironment = ''cpu''\n', poseBlock);
        dirtyChanged = true;
    else
        fprintf('  [OK]        %s đã đặt sẵn ExecutionEnvironment = ''cpu''\n', poseBlock);
    end
else
    fprintf('  [CẢNH BÁO]  Không tìm thấy khối PoseMaskRCNNModel trong %s\n', modelName);
end

if ~isempty(chompBlocks)
    chompBlock = chompBlocks{1};
    if ~strcmpi(get_param(chompBlock, 'IsMEXed'), 'off')
        set_param(chompBlock, 'IsMEXed', 'off');
        fprintf('  [CẬP NHẬT]  %s -> IsMEXed = ''off''\n', chompBlock);
        dirtyChanged = true;
    else
        fprintf('  [OK]        %s đã đặt sẵn IsMEXed = ''off''\n', chompBlock);
    end
else
    fprintf('  [CẢNH BÁO]  Không tìm thấy khối MotionPlannerCHOMP trong %s\n', modelName);
end

if ~hasExternalCompiler
    cgBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, ...
        'FollowLinks', 'off', 'LookUnderMasks', 'all', 'SimulateUsing', 'Code generation');
    for i = 1:numel(cgBlocks)
        blk = cgBlocks{i};
        try
            set_param(blk, 'SimulateUsing', 'Interpreted execution');
            fprintf('  [CẬP NHẬT]  %s -> SimulateUsing = ''Interpreted execution''\n', blk);
            dirtyChanged = true;
        catch ME
            fprintf('  [CẢNH BÁO]  Không thể cập nhật SimulateUsing cho %s: %s\n', blk, ME.message);
        end
    end
end

% Áp dụng các tối ưu đồ họa nhẹ cho Unreal Engine / Intel Iris Xe
sceneBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, ...
    'FollowLinks', 'off', 'LookUnderMasks', 'all', 'MaskType', 'Simulation 3D Scene Configuration');
for i = 1:numel(sceneBlocks)
    sBlk = sceneBlocks{i};
    try
        if ~strcmpi(get_param(sBlk, 'EnableWeather'), 'off')
            set_param(sBlk, 'EnableWeather', 'off');
            fprintf('  [CẬP NHẬT]  %s -> EnableWeather = ''off''\n', sBlk);
            dirtyChanged = true;
        end
    catch ME
        fprintf('  [CẢNH BÁO]  Bỏ qua cập nhật EnableWeather: %s\n', ME.message);
    end
    try
        if ~strcmp(get_param(sBlk, 'HorizontalResolution'), '800') || ~strcmp(get_param(sBlk, 'VerticalResolution'), '450')
            set_param(sBlk, 'HorizontalResolution', '800', 'VerticalResolution', '450');
            fprintf('  [CẬP NHẬT]  %s -> Độ phân giải khung hình = 800x450 (nhẹ hơn cho Intel Iris Xe)\n', sBlk);
            dirtyChanged = true;
        end
    catch ME
        fprintf('  [CẢNH BÁO]  Bỏ qua cập nhật độ phân giải khung hình: %s\n', ME.message);
    end
end

% Tắt vẽ lại liên tục của Video Viewer (giảm giật lag giao diện MATLAB)
vvBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, ...
    'FollowLinks', 'off', 'LookUnderMasks', 'all', 'BlockType', 'VideoViewer');
for i = 1:numel(vvBlocks)
    vBlk = vvBlocks{i};
    try
        if ~strcmpi(get_param(vBlk, 'Commented'), 'on')
            set_param(vBlk, 'Commented', 'on');
            fprintf('  [CẬP NHẬT]  %s -> Commented = ''on'' (giảm giật giao diện)\n', vBlk);
            dirtyChanged = true;
        end
    catch ME
        fprintf('  [CẢNH BÁO]  Bỏ qua cập nhật VideoViewer: %s\n', ME.message);
    end
end

% Tắt đổ bóng động trên các lưới STL PVC di chuyển & trần nhà trong Sim3D
actorBlocks = find_system(modelName, 'MatchFilter', @Simulink.match.allVariants, ...
    'FollowLinks', 'off', 'LookUnderMasks', 'all', 'MaskType', 'Simulation 3D Actor');
for i = 1:numel(actorBlocks)
    aBlk = actorBlocks{i};
    try
        initTxt = get_param(aBlk, 'InitScriptText');
        if ~isempty(regexp(initTxt, 'Shadows\s*=\s*true', 'once'))
            newTxt = regexprep(initTxt, 'Shadows\s*=\s*true', 'Shadows = false');
            set_param(aBlk, 'InitScriptText', newTxt);
            fprintf('  [CẬP NHẬT]  %s -> đã tắt Shadows động\n', aBlk);
            dirtyChanged = true;
        end
    catch ME
        fprintf('  [CẢNH BÁO]  Bỏ qua cập nhật Shadows của Actor (%s): %s\n', aBlk, ME.message);
    end
end

if dirtyChanged
    save_system(modelName);
    fprintf('  [ĐÃ LƯU]    Đã lưu cấu hình CPU mới vào %s\n', modelPath);
end

%% 4. Tổng kết & Tự động chạy (tùy chọn)
fprintf('\n[4/4] Tóm tắt trạng thái:\n');
isReady = allOk;
if isReady
    if useOfflineMode
        fprintf('  SẴN SÀNG! (Chế độ Pose OFFLINE Scene+Depth - không cần đăng nhập MathWorks)\n');
    else
        fprintf('  SẴN SÀNG! (Chế độ Học sâu Pose Mask R-CNN đầy đủ trên CPU)\n');
    end
    fprintf('  - Hồ sơ hiệu năng: camera 320x180 (offline), khung hình Unreal 800x450, tắt bóng/thời tiết/VideoViewer, CHOMP nhanh (MaxIter=20), downSample=15.\n');
    if autoRun
        fprintf('  - Đang bắt đầu mô phỏng ngay bây giờ (hãy mở Diagnostic Viewer để theo dõi thao tác của robot)...\n\n');
        sim(modelName);
    else
        fprintf('  - Tiếp theo: Nhấn nút RUN màu xanh trong Simulink (hoặc chạy prepareAndRunCPU(true)).\n');
        fprintf('  - Mẹo: Mở "View Diagnostics" trong lúc mô phỏng để theo dõi tiến trình nhận diện và gắp/đặt.\n\n');
    end
else
    fprintf('  CHƯA SẴN SÀNG: Thiếu một hoặc nhiều Toolbox cốt lõi của MATLAB hoặc mô hình UR5e.\n\n');
end
end
