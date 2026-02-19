%% 1. 初期化と接続
clear; close all; clc;

sim = remApi('remoteApi'); 
sim.simxFinish(-1);
clientID = sim.simxStart('127.0.0.1', 19997, true, true, 5000, 5);

if (clientID > -1)
    disp('Connected to remote API server (Port 19997)');
    sim.simxSynchronous(clientID, false);
    sim.simxStartSimulation(clientID, sim.simx_opmode_blocking);
    pause(0.5); 
else
    disp('Failed connecting to remote API server');
    return;
end

% === 動画保存の設定 ===
VideoFileName = 'Multi_Mission_Path_Record.avi'; 
v_writer = VideoWriter(VideoFileName, 'Motion JPEG AVI'); 
v_writer.FrameRate = 15; 
open(v_writer);

% === ★追加: 定期画像保存用の設定 ===
NextSaveTime = 15.0; % 最初の保存タイミング (30秒)
SaveInterval = 15.0; % 保存間隔

% === パラメータ設定 ===
Quad_num = 4;                  
OriginalIDs = [5, 6, 7, 8];    
QuadNames = {'Quadcopter#1', 'Quadcopter#2', 'Quadcopter#3', 'Quadcopter#5'};
TargetNames = {'Quadcopter_target#1', 'Quadcopter_target#2', 'Quadcopter_target#3', 'Quadcopter_target#5'};

Delta_t = 0.05;                
MaxLoops = 50000;              
StartStep = 20;                

L_speed = 0.8;                 
MaxSpeedLimit = 1.0;           
TargetAltitude = 1.3;          
MaxAltitude = 1.5;             

% 壁回避パラメータ
d_safe = 0.5;                  
MinObsDist = 0.1;
k_rep = 1.0;                   
MaxRepulsion = 1.0;            

% ドローン間回避パラメータ
DroneSafeDist = 0.8;   
DroneKp = 20.0;        

% 終了条件
TargetArea_m2 = 283.0;         
StopCoverage = 97.0;           

%% 2. ハンドル取得 & ストリーミング開始
QuadHandle = zeros(1, Quad_num);
TargetHandle = zeros(1, Quad_num);

for i = 1:Quad_num
    [~, QuadHandle(i)] = sim.simxGetObjectHandle(clientID, QuadNames{i}, sim.simx_opmode_blocking);
    [~, TargetHandle(i)] = sim.simxGetObjectHandle(clientID, TargetNames{i}, sim.simx_opmode_blocking);
    
    sim.simxGetObjectPosition(clientID, QuadHandle(i), -1, sim.simx_opmode_streaming);
    sim.simxGetObjectOrientation(clientID, QuadHandle(i), -1, sim.simx_opmode_streaming);
    
    origID = OriginalIDs(i);
    sim.simxGetStringSignal(clientID, ['scan_ranges' num2str(origID) '1'], sim.simx_opmode_streaming);
    sim.simxGetStringSignal(clientID, ['scan_ranges' num2str(origID) '2'], sim.simx_opmode_streaming);
end
pause(0.5); 

%% 3. マップと変数の初期化
MapArea = [-15, 25, -15, 15];  
MapRes = 0.05;

try
    GlobalMap = init_map(MapArea, MapRes);
catch
    GlobalMap.xmin = MapArea(1); GlobalMap.xmax = MapArea(2);
    GlobalMap.ymin = MapArea(3); GlobalMap.ymax = MapArea(4);
    GlobalMap.res = MapRes;
    GlobalMap.cols = ceil((GlobalMap.xmax - GlobalMap.xmin) / GlobalMap.res);
    GlobalMap.rows = ceil((GlobalMap.ymax - GlobalMap.ymin) / GlobalMap.res);
    GlobalMap.data = 0.5 * ones(GlobalMap.cols, GlobalMap.rows);
    GlobalMap.x_range = [GlobalMap.xmin, GlobalMap.xmax];
    GlobalMap.y_range = [GlobalMap.ymin, GlobalMap.ymax];
end

CurrentPos = zeros(3, Quad_num);
CurrentAng = zeros(3, Quad_num);
CurrentGoals = zeros(3, Quad_num); 
CurrentPath = cell(1, Quad_num);   
PathIndex = ones(1, Quad_num);     
StuckCount = zeros(1, Quad_num);   
LastCheckPos = zeros(3, Quad_num); 

% 経路履歴保存用の変数
PathHistory = cell(1, Quad_num);

for i = 1:Quad_num
    [res, p] = sim.simxGetObjectPosition(clientID, TargetHandle(i), -1, sim.simx_opmode_buffer);
    if res == sim.simx_return_ok
        CurrentGoals(:, i) = p';
    else
        CurrentGoals(:, i) = [0; 0; TargetAltitude];
    end
    LastCheckPos(:, i) = CurrentGoals(:, i);
end

startTime = tic; % タイマー開始
figure('Name', 'Multi-Drone Mission', 'Position', [100, 100, 800, 600]);

%% 4. メインループ
for loop = 1:MaxLoops
    
    % --- 全機体の状態取得 ---
    for i = 1:Quad_num
        [~, p] = sim.simxGetObjectPosition(clientID, QuadHandle(i), -1, sim.simx_opmode_buffer);
        [~, a] = sim.simxGetObjectOrientation(clientID, QuadHandle(i), -1, sim.simx_opmode_buffer);
        if ~isempty(p)
            CurrentPos(:, i) = p(:);
            PathHistory{i} = [PathHistory{i}, CurrentPos(:, i)];
        end
        if ~isempty(a), CurrentAng(:, i) = a(:); end
    end
    
    % --- マップ更新 ---
    for i = 1:Quad_num
        if loop > StartStep && CurrentPos(3, i) > 0.3
            origID = OriginalIDs(i);
            [~, data1] = sim.simxGetStringSignal(clientID, ['scan_ranges' num2str(origID) '1'], sim.simx_opmode_buffer);
            [~, data2] = sim.simxGetStringSignal(clientID, ['scan_ranges' num2str(origID) '2'], sim.simx_opmode_buffer);
            
            ranges1 = sim.simxUnpackFloats(data1);
            ranges2 = sim.simxUnpackFloats(data2);
            
            if ~isempty(ranges1) && ~isempty(ranges2)
                stepnum = length(ranges1); 
                GlobalMap = update_grid_map_strong(GlobalMap, CurrentPos(:, i), CurrentAng(:, i), ranges1, ranges2, stepnum, CurrentPos);
            end
        end
    end
    
    % --- スタック判定 ---
    if loop > StartStep && mod(loop, 50) == 0
        for i = 1:Quad_num
            dist_moved = norm(CurrentPos(:, i) - LastCheckPos(:, i));
            dist_to_goal = norm(CurrentGoals(1:2, i) - CurrentPos(1:2, i));
            
            if dist_to_goal > 0.5 && dist_moved < 0.05 
                StuckCount(i) = StuckCount(i) + 1;
            else
                StuckCount(i) = 0;
            end
            
            if StuckCount(i) > 60
                disp(['!!! Drone ' num2str(i) ' STUCK: Resetting Goal !!!']);
                CurrentGoals(1:2, i) = CurrentPos(1:2, i); 
                CurrentPath{i} = [];
                StuckCount(i) = 0;
            end
            LastCheckPos(:, i) = CurrentPos(:, i);
        end
    end
    
    % --- 目標決定 ---
    NeedUpdate = false;
    if mod(loop, 200) == 0, NeedUpdate = true; end 
    for i = 1:Quad_num
        dist = norm(CurrentGoals(1:2, i) - CurrentPos(1:2, i));
        if dist < 0.8, NeedUpdate = true; end
    end
    
    if NeedUpdate && loop > StartStep
        try
            NewAssignedGoals = get_coordinated_goals(GlobalMap, CurrentPos);
        catch
            NewAssignedGoals = [];
        end
        
        if ~isempty(NewAssignedGoals)
            for i = 1:Quad_num
                GoalPt = NewAssignedGoals(:, i);
                dist_change = norm(GoalPt(1:2) - CurrentGoals(1:2, i));
                
                if dist_change > 0.5 || isempty(CurrentPath{i})
                    CurrentGoals(1:2, i) = GoalPt(1:2);
                    CurrentGoals(3, i) = TargetAltitude;
                    try
                        Path = astar_search(GlobalMap, CurrentPos(1:2, i), CurrentGoals(1:2, i));
                        if ~isempty(Path)
                            CurrentPath{i} = Path;
                            PathIndex(i) = 1;
                        else
                            CurrentPath{i} = [];
                        end
                    catch
                         CurrentPath{i} = [];
                    end
                end
            end
        end
    end
    
    % --- 制御入力 ---
    for i = 1:Quad_num
        DesiredVel = [0; 0; 0];
        
        if loop > StartStep
            % 1. 基本移動
            if ~isempty(CurrentPath{i}) && PathIndex(i) <= size(CurrentPath{i}, 2)
                Waypoint = CurrentPath{i}(:, PathIndex(i));
                VecToWP = Waypoint - CurrentPos(1:2, i);
                DistToWP = norm(VecToWP);
                
                if DistToWP < 0.4
                    PathIndex(i) = PathIndex(i) + 1;
                    if PathIndex(i) <= size(CurrentPath{i}, 2)
                        Waypoint = CurrentPath{i}(:, PathIndex(i));
                        VecToWP = Waypoint - CurrentPos(1:2, i);
                        DistToWP = norm(VecToWP);
                    else
                        DistToWP = 0;
                    end
                end
                
                if DistToWP > 0.05
                    DesiredVel(1:2) = (VecToWP / DistToWP) * L_speed;
                end
            else
                GoalVec = CurrentGoals(1:2, i) - CurrentPos(1:2, i);
                dist = norm(GoalVec);
                if dist > 0.1
                    DesiredVel(1:2) = (GoalVec / dist) * L_speed;
                end
            end
            
            % 2. 高度制御
            AltError = TargetAltitude - CurrentPos(3, i);
            DesiredVel(3) = AltError * 1.0; 
            
            % 3. 壁回避
            WallRep = calculate_repulsion(GlobalMap, CurrentPos(1:2, i), d_safe, k_rep, MinObsDist, MaxRepulsion);
            DesiredVel(1:2) = DesiredVel(1:2) + WallRep;
            
            % 4. ドローン間回避
            DroneRep = calculate_drone_repulsion_p2(CurrentPos(1:2, i), CurrentPos(1:2, :), i, DroneSafeDist, DroneKp);
            DesiredVel(1:2) = DesiredVel(1:2) + DroneRep;

            % 5. 速度制限
            spd = norm(DesiredVel);
            if spd > MaxSpeedLimit
                DesiredVel = DesiredVel / spd * MaxSpeedLimit;
            end
        end
        
        NextTargetPos = CurrentPos(:, i) + DesiredVel(:) * 0.4;
        if NextTargetPos(3) > MaxAltitude, NextTargetPos(3) = MaxAltitude; end
        sim.simxSetObjectPosition(clientID, TargetHandle(i), -1, NextTargetPos, sim.simx_opmode_oneshot);
    end
    
    % --- 情報表示 ---
    if mod(loop, 4) == 0
        elapsedTime = toc(startTime);
        KnownCells = sum(GlobalMap.data(:) ~= 0.5);
        ExploredArea_m2 = KnownCells * (MapRes * MapRes);
        RelativeCoverage = (ExploredArea_m2 / TargetArea_m2) * 100;
        
        % コンソール表示
        if mod(loop, 40) == 0
            clc;
            disp(['Step: ' num2str(loop) ' | Time: ' num2str(elapsedTime, '%.1f') ' s']);
            disp(['Explored Area: ' num2str(ExploredArea_m2, '%.2f') ' m2']);
            disp(['Coverage: ' num2str(RelativeCoverage, '%.2f') ' %']);
        end
        
        % グラフ描画
        imagesc(GlobalMap.x_range, GlobalMap.y_range, GlobalMap.data');
        axis xy; hold on;
        colormap([1 1 1; 0.5 0.5 0.5; 1 0 0]); caxis([0 1]);
        
        Colors = {'bo', 'ro', 'go', 'ko'};
        for i = 1:Quad_num
            % 過去の軌跡を点線で描画
            if ~isempty(PathHistory{i})
                plot(PathHistory{i}(1, :), PathHistory{i}(2, :), [Colors{i}(1) ':'], 'LineWidth', 1.5);
            end
            
            % 現在位置とゴール
            plot(CurrentPos(1, i), CurrentPos(2, i), Colors{i}, 'MarkerSize', 8, 'LineWidth', 2);
            plot(CurrentGoals(1, i), CurrentGoals(2, i), 'mx', 'MarkerSize', 10, 'LineWidth', 2);
            
            % 計画経路（A*）
            if ~isempty(CurrentPath{i})
                plot(CurrentPath{i}(1, :), CurrentPath{i}(2, :), [Colors{i}(1) '-'], 'LineWidth', 1);
            end
        end
        
        % タイトル（カバー率のみ）
        title(['Explored: ' num2str(ExploredArea_m2, '%.1f') 'm2 (' num2str(RelativeCoverage, '%.1f') '%)']);
        
        % ★追加: 左上に時間を表示
        strTime = ['Time: ' num2str(elapsedTime, '%.1f') ' s'];
        text(0.02, 0.95, strTime, 'Units', 'normalized', ...
             'FontSize', 14, 'FontWeight', 'bold', 'Color', 'black', ...
             'BackgroundColor', 'white', 'EdgeColor', 'black');
        
        set(gca, 'XDir', 'reverse', 'YDir', 'reverse');
        drawnow;
        frame = getframe(gcf);
        writeVideo(v_writer, frame);

        % ★追加: 30秒ごとの画像保存処理
        if elapsedTime >= NextSaveTime
            ImageFileName = sprintf('Snapshot_Multi_%04dsec.png', round(elapsedTime));
            saveas(gcf, ImageFileName);
            disp(['★ Snapshot saved: ' ImageFileName]);
            NextSaveTime = NextSaveTime + SaveInterval;
        end

        % 終了条件
        if RelativeCoverage >= StopCoverage
            disp(['★ Mission Complete! Total Time: ' num2str(elapsedTime, '%.2f') ' s ★']);
            break; % ループを抜けて保存処理へ
        end
    end
    
    pause(Delta_t); 
end

% --- 終了処理とデータ保存 ---
close(v_writer);

% 軌跡データを保存
save('DronePathData.mat', 'PathHistory');
disp('Path data saved to DronePathData.mat');

disp(['Video saved as ' VideoFileName]);
disp('Simulation Finished.');


%% === 内部関数 ===

function Repulsion = calculate_drone_repulsion_p2(MyPos, AllDronePos, MyID, SafeDist, Kp)
    Repulsion = [0; 0];
    NumDrones = size(AllDronePos, 2);
    
    for j = 1:NumDrones
        if j == MyID, continue; end 
        OtherPos = AllDronePos(:, j);
        diff_vec = MyPos - OtherPos;
        dist = norm(diff_vec);
        
        if dist < SafeDist
            dist = max(dist, 0.05);
            error_dist = SafeDist - dist;
            force_mag = Kp * (error_dist ^ 2);
            Repulsion = Repulsion + force_mag * (diff_vec / dist);
        end
    end
    
    if norm(Repulsion) > 2.0
        Repulsion = Repulsion / norm(Repulsion) * 2.0;
    end
end

function Map = update_grid_map_strong(Map, Pose, Ang, ranges1, ranges2, stepnum, AllDronePos)
    MaxDist = 4.0;      
    Prob_Occ = 0.99;    
    Prob_Free = 0.4;    
    Thresh_Max = 0.99; Thresh_Min = 0.01; DroneRadius = 1.0; 
    rob_x = round((Pose(1) - Map.xmin) / Map.res) + 1;
    rob_y = round((Pose(2) - Map.ymin) / Map.res) + 1;
    fov = 240 * (pi/180);
    angles = linspace(-fov/2, fov/2, stepnum);
    yaw = Ang(3);
    valid1 = (ranges1 > 0.2); valid2 = (ranges2 > 0.2);
    r_all = [ranges1(valid1), ranges2(valid2)];
    th_all = [angles(valid1) + yaw, angles(valid2) + yaw + pi];
    
    for i = 1:length(r_all)
        dist = r_all(i); theta = th_all(i);
        is_hit = (dist < MaxDist - 0.1); if ~is_hit, dist = MaxDist; end
        world_x = Pose(1) + dist * cos(theta); world_y = Pose(2) + dist * sin(theta);
        
        if is_hit && ~isempty(AllDronePos)
            is_drone_body = false;
            for k = 1:size(AllDronePos, 2)
                dx = world_x - AllDronePos(1, k); dy = world_y - AllDronePos(2, k);
                if sqrt(dx^2 + dy^2) < DroneRadius && sqrt(dx^2 + dy^2) > 0.1
                    is_drone_body = true; break; 
                end
            end
            if is_drone_body, continue; end
        end
        
        obs_x = round((world_x - Map.xmin) / Map.res) + 1;
        obs_y = round((world_y - Map.ymin) / Map.res) + 1;
        num_points = ceil(dist / Map.res * 1.5); 
        line_x = round(linspace(rob_x, obs_x, num_points));
        line_y = round(linspace(rob_y, obs_y, num_points));
        valid_idx = (line_x >= 1 & line_x <= Map.cols & line_y >= 1 & line_y <= Map.rows);
        line_x = line_x(valid_idx); line_y = line_y(valid_idx);
        if isempty(line_x), continue; end
        
        if is_hit, free_len = length(line_x) - 1; else, free_len = length(line_x); end
        if free_len > 0
            free_ind = sub2ind(size(Map.data), line_x(1:free_len), line_y(1:free_len));
            if ~isempty(free_ind)
                 cur = Map.data(free_ind);
                 Map.data(free_ind) = (cur * Prob_Free) ./ (cur * Prob_Free + (1 - cur) * (1 - Prob_Free));
            end
        end
        
        if is_hit
            center_x = line_x(end); center_y = line_y(end);
            for dx = -1:1
                for dy = -1:1
                    nx = center_x + dx; ny = center_y + dy;
                    if nx >= 1 && nx <= Map.cols && ny >= 1 && ny <= Map.rows
                        idx = sub2ind(size(Map.data), nx, ny);
                        cur = Map.data(idx);
                        Map.data(idx) = (cur * Prob_Occ) ./ (cur * Prob_Occ + (1 - cur) * (1 - Prob_Occ));
                    end
                end
            end
        end
    end
    Map.data(Map.data > Thresh_Max) = Thresh_Max;
    Map.data(Map.data < Thresh_Min) = Thresh_Min;
end

function Repulsion = calculate_repulsion(Map, Pos, d_safe, k_rep, MinObsDist, MaxRepulsion)
    Repulsion = [0; 0];
    gx = round((Pos(1) - Map.xmin) / Map.res) + 1;
    gy = round((Pos(2) - Map.ymin) / Map.res) + 1;
    search_range = ceil(d_safe / Map.res);
    x_min = max(1, gx - search_range); x_max = min(Map.cols, gx + search_range);
    y_min = max(1, gy - search_range); y_max = min(Map.rows, gy + search_range);
    for ix = x_min : x_max
        for iy = y_min : y_max
            if Map.data(ix, iy) > 0.6
                obs_x = Map.xmin + (ix-1)*Map.res;
                obs_y = Map.ymin + (iy-1)*Map.res;
                vec = Pos - [obs_x; obs_y];
                dist_sq = sum(vec.^2);
                if dist_sq < d_safe^2 && dist_sq > MinObsDist^2
                    dist = sqrt(dist_sq);
                    force_mag = k_rep * (1.0/dist - 1.0/d_safe);
                    Repulsion = Repulsion + force_mag * (vec / dist);
                end
            end
        end
    end
    rmag = norm(Repulsion);
    if rmag > MaxRepulsion, Repulsion = Repulsion / rmag * MaxRepulsion; end
end