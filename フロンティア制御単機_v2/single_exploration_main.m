%% 1. 初期化と接続
clear; close all; clc;

sim = remApi('remoteApi'); 

sim.simxFinish(-1);
% ポート番号 19997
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

% === 動画保存の設定 (AVI形式) ===
VideoFileName = 'Exploration_Single_Path.avi'; 
v_writer = VideoWriter(VideoFileName, 'Motion JPEG AVI'); 
v_writer.FrameRate = 5; 
open(v_writer);
disp(['Recording video to: ' VideoFileName]);

% === 定期画像保存用の設定 ===
NextSaveTime = 30.0; % 最初の保存タイミング (30秒)
SaveInterval = 30.0; % 保存間隔

% === パラメータ設定 (元の値を維持) ===
RobotName = 'Quadcopter#1';      
TargetName = 'Quadcopter_target#1'; 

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

% 終了条件
TargetArea_m2 = 287.0;         
StopCoverage = 97.0;           

%% 2. ハンドル取得 & ストリーミング開始
[~, RobotHandle] = sim.simxGetObjectHandle(clientID, RobotName, sim.simx_opmode_blocking);
[~, TargetHandle] = sim.simxGetObjectHandle(clientID, TargetName, sim.simx_opmode_blocking);

SensorName1 = 'scan_ranges51'; 
SensorName2 = 'scan_ranges52';

sim.simxGetObjectPosition(clientID, RobotHandle, -1, sim.simx_opmode_streaming);
sim.simxGetObjectOrientation(clientID, RobotHandle, -1, sim.simx_opmode_streaming);
sim.simxGetObjectVelocity(clientID, RobotHandle, sim.simx_opmode_streaming);
sim.simxGetStringSignal(clientID, SensorName1, sim.simx_opmode_streaming);
sim.simxGetStringSignal(clientID, SensorName2, sim.simx_opmode_streaming);

[res, p] = sim.simxGetObjectPosition(clientID, TargetHandle, -1, sim.simx_opmode_buffer);
if res == sim.simx_return_ok
    CurrentGoal = p'; 
else
    CurrentGoal = [0, 0, TargetAltitude];
end

pause(0.5); 

%% 3. マップと変数の初期化
MapArea = [-15, 25, -15, 15];  
MapRes = 0.1;                  
GlobalMap = init_map(MapArea, MapRes);

CurrentPos = [0; 0; 0];
CurrentAng = [0; 0; 0];
CurrentVel = 0;

VisitedGoals = [];                    
CurrentPath = [];
NewGoal = []; 
PathIndex = 1;
StuckCount = 0;
LastCheckPos = [0; 0; 0]; % スタック判定用初期位置

% 飛行経路履歴
PathHistory = [];

startTime = tic;

figure('Name', 'Exploration Monitor', 'Position', [100, 100, 800, 600]);

%% 4. メインループ
for loop = 1:MaxLoops
    
    % --- 状態取得 ---
    [~, p] = sim.simxGetObjectPosition(clientID, RobotHandle, -1, sim.simx_opmode_buffer);
    [~, a] = sim.simxGetObjectOrientation(clientID, RobotHandle, -1, sim.simx_opmode_buffer);
    [~, v_lin, ~] = sim.simxGetObjectVelocity(clientID, RobotHandle, sim.simx_opmode_buffer);
    
    if ~isempty(p)
        CurrentPos = p(:);
        PathHistory = [PathHistory, CurrentPos(1:2)];
    end
    if ~isempty(a), CurrentAng = a(:); end
    if ~isempty(v_lin), CurrentVel = norm(v_lin); end
    
    % --- マップ更新 ---
    if loop > StartStep && CurrentPos(3) > 0.3
        [~, data1] = sim.simxGetStringSignal(clientID, SensorName1, sim.simx_opmode_buffer);
        [~, data2] = sim.simxGetStringSignal(clientID, SensorName2, sim.simx_opmode_buffer);
        
        ranges1 = sim.simxUnpackFloats(data1);
        ranges2 = sim.simxUnpackFloats(data2);
        
        if ~isempty(ranges1) && ~isempty(ranges2)
            stepnum = length(ranges1); 
            GlobalMap = update_grid_map(GlobalMap, CurrentPos, CurrentAng, ranges1, ranges2, stepnum);
        end
    end
    
    % --- スタック判定 ---
    if loop > StartStep
        dist_moved = norm(CurrentPos(1:2) - LastCheckPos(1:2));
        LastCheckPos = CurrentPos; 
        
        if dist_moved < 0.01 
            StuckCount = StuckCount + 1;
        else
            StuckCount = 0;
        end
        
        if StuckCount > 80
            disp('★スタック検知: 現在の目標を放棄して別ルートを探します');
            if ~isempty(CurrentGoal)
                VisitedGoals = [VisitedGoals, CurrentGoal(:)]; 
            end
            CurrentGoal(1:2) = CurrentPos(1:2);         
            CurrentPath = [];
            StuckCount = 0;
        end
    end
    
    % --- 目標決定 & 経路計画 ---
    dist_to_final_goal = norm(CurrentGoal(1:2) - CurrentPos(1:2));
    
    if (dist_to_final_goal < 0.5 || mod(loop, 100) == 0) && loop > StartStep
        NewGoal = get_single_goal(GlobalMap, CurrentPos, VisitedGoals);
        if ~isempty(NewGoal)
            CurrentGoal(1:2) = NewGoal(1:2);
            CurrentGoal(3) = TargetAltitude;
            CurrentPath = astar_search(GlobalMap, CurrentPos(1:2), CurrentGoal(1:2));
            PathIndex = 1;
            
            if isempty(CurrentPath)
                VisitedGoals = [VisitedGoals, CurrentGoal(:)];
            end
        else
            CurrentGoal(1:2) = CurrentPos(1:2);
            CurrentPath = [];
        end
    end
    
    % --- 制御入力計算 ---
    DesiredVel = [0; 0; 0];
    
    if loop > StartStep
        if ~isempty(CurrentPath) && PathIndex <= size(CurrentPath, 2)
            Waypoint = CurrentPath(:, PathIndex);
            VecToWP = Waypoint - CurrentPos(1:2);
            DistToWP = norm(VecToWP);
            
            if DistToWP < 0.3
                PathIndex = PathIndex + 1;
                if PathIndex <= size(CurrentPath, 2)
                    Waypoint = CurrentPath(:, PathIndex);
                    VecToWP = Waypoint - CurrentPos(1:2);
                    DistToWP = norm(VecToWP);
                else
                    DistToWP = 0; 
                end
            end
            
            if DistToWP > 0.05
                DesiredVel(1:2) = (VecToWP / DistToWP) * L_speed;
            end
            
        elseif ~isempty(NewGoal) && isempty(CurrentPath)
            GoalVec = CurrentGoal(1:2) - CurrentPos(1:2);
            dist = norm(GoalVec);
            if dist > 0.1
                DesiredVel(1:2) = (GoalVec(1:2) / dist) * L_speed;
            end
        end
        
        AltError = TargetAltitude - CurrentPos(3);
        DesiredVel(3) = AltError * 1.0; 
        
        Repulsion = calculate_repulsion(GlobalMap, CurrentPos(1:2), d_safe, k_rep, MinObsDist, MaxRepulsion);
        DesiredVel(1:2) = DesiredVel(1:2) + Repulsion;
        
        spd = norm(DesiredVel);
        if spd > MaxSpeedLimit
            DesiredVel = DesiredVel / spd * MaxSpeedLimit;
        end
    end
    
    % --- 制御コマンド送信 ---
    NextTargetPos = CurrentPos(:) + DesiredVel(:) * 0.4; 
    if NextTargetPos(3) > MaxAltitude, NextTargetPos(3) = MaxAltitude; end
    sim.simxSetObjectPosition(clientID, TargetHandle, -1, NextTargetPos, sim.simx_opmode_oneshot);
    
    % --- 情報表示 & 動画/画像保存 ---
    if mod(loop, 50) == 0
        elapsedTime = toc(startTime);
        KnownCells = sum(GlobalMap.data(:) ~= 0.5);
        ExploredArea_m2 = KnownCells * (MapRes * MapRes);
        RelativeCoverage = (ExploredArea_m2 / TargetArea_m2) * 100;
        
        clc;
        disp('========================================');
        disp(['Step: ' num2str(loop)]);
        disp(['Time: ' num2str(elapsedTime, '%.1f') ' s']);
        disp(['Coverage: ' num2str(RelativeCoverage, '%.2f') ' %']);
        disp('========================================');
        
        % グラフ描画
        imagesc(GlobalMap.x_range, GlobalMap.y_range, GlobalMap.data');
        axis xy; hold on;
        
        colormap([1 1 1; 0.5 0.5 0.5; 1 0 0]); 
        caxis([0 1]);
        
        if ~isempty(PathHistory)
            plot(PathHistory(1, :), PathHistory(2, :), 'b:', 'LineWidth', 1.5);
        end
        
        plot(CurrentPos(1), CurrentPos(2), 'bo', 'MarkerSize', 8, 'LineWidth', 2);
        plot(CurrentGoal(1), CurrentGoal(2), 'gx', 'MarkerSize', 12, 'LineWidth', 2);
        
        if ~isempty(CurrentPath)
            plot(CurrentPath(1,:), CurrentPath(2,:), 'b-', 'LineWidth', 1.5);
        end
        
        % タイトル（カバー率のみ）
        title(['Coverage: ' num2str(RelativeCoverage, '%.1f') '%']);
        
        % ★追加: 左上に時間を表示（正規化座標を使用）
        strTime = ['Time: ' num2str(elapsedTime, '%.1f') ' s'];
        text(0.02, 0.95, strTime, 'Units', 'normalized', ...
             'FontSize', 14, 'FontWeight', 'bold', 'Color', 'black', ...
             'BackgroundColor', 'white', 'EdgeColor', 'black');
        
        set(gca, 'XDir', 'reverse', 'YDir', 'reverse');
        drawnow;
        
        % 動画フレーム保存
        frame = getframe(gcf);
        writeVideo(v_writer, frame);

        % 30秒ごとの画像保存処理
        if elapsedTime >= NextSaveTime
            ImageFileName = sprintf('Snapshot_%04dsec.png', round(elapsedTime));
            saveas(gcf, ImageFileName);
            disp(['★ Snapshot saved: ' ImageFileName]);
            NextSaveTime = NextSaveTime + SaveInterval;
        end
        
        % 終了条件
        if RelativeCoverage >= StopCoverage
            disp('★ Mission Complete! ★');
            break;
        end
    end
    
    pause(Delta_t); 
end

% --- 終了処理 ---
close(v_writer);

save('SingleDronePathData.mat', 'PathHistory');
disp('Path data saved to SingleDronePathData.mat');

disp(['Video saved as ' VideoFileName]);
disp('Simulation Finished.');

%% === 探索終了後の障害物のみ表示 (膨張処理付き) ===
figure('Name', 'Final Obstacle Map (Dilated)');
BinaryObstacleMap = zeros(size(GlobalMap.data));
BinaryObstacleMap(GlobalMap.data > 0.6) = 1;
DilationSize = 1; 
se = strel('square', 2 * DilationSize + 1); 
InflatedObstacleMap = imdilate(BinaryObstacleMap, se);
cmap = [1 1 1; 1 0 0]; 
imagesc(GlobalMap.x_range, GlobalMap.y_range, InflatedObstacleMap');
axis xy;
set(gca, 'XDir', 'reverse', 'YDir', 'reverse'); 
axis equal; 
grid on;
colormap(cmap);
caxis([0 1]);
title(['Detected Obstacles (Red) - Dilated: ' num2str(DilationSize)]);
xlabel('X [m]'); ylabel('Y [m]');

%% === 内部関数 ===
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