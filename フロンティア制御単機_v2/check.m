%% CoppeliaSim オブジェクト名確認ツール
% シーン内に存在する "Quadcopter" 系オブジェクトの正式名を検索して表示します。

clear; close all; clc;

% 1. 接続設定
sim = remApi('remoteApi');
sim.simxFinish(-1);
clientID = sim.simxStart('127.0.0.1', 19997, true, true, 5000, 5); % ポートは19999に設定中

if (clientID > -1)
    disp('=========================================');
    disp(' Connected to CoppeliaSim!');
    disp(' Searching for objects...');
    disp('=========================================');
else
    disp('Failed connecting to remote API server. (Check Port 19999?)');
    return;
end

% 2. 検索対象のベース名
BaseNames = {'Quadcopter', 'Quadcopter_target', 'fastHokuyo', 'floor', 'wall'};

% 3. 検索ループ (サフィックスなし ～ #9 まで調査)
FoundCount = 0;

for b = 1:length(BaseNames)
    base = BaseNames{b};
    
    % サフィックスのパターン: "Name", "Name#0", "Name#1", ... "Name#9"
    % (-1 はサフィックスなしを表すことにする)
    for k = -1:9
        if k == -1
            CheckName = base;
        else
            CheckName = [base '#' num2str(k)];
        end
        
        % ハンドル取得を試みる
        [res, handle] = sim.simxGetObjectHandle(clientID, CheckName, sim.simx_opmode_blocking);
        
        if res == sim.simx_return_ok
            fprintf('FOUND: %-20s (Handle: %d)\n', CheckName, handle);
            FoundCount = FoundCount + 1;
        end
    end
end

disp('=========================================');
if FoundCount == 0
    disp('No matching objects found.');
    disp('Hint: Check if the simulation is running or scene is loaded.');
else
    disp(['Scan Complete. Found ' num2str(FoundCount) ' objects.']);
    disp('Please use these EXACT names in your main script.');
end

sim.simxFinish(clientID);