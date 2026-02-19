function AssignedGoals = get_coordinated_goals(Map, LeaderPositions)

    AssignedGoals = LeaderPositions; 
    
    % --- 1. フロンティアの抽出 ---
    Thresh_Free = 0.3;
    Thresh_Unknown = 0.45;
    MinClusterSize = 5; 
    
    IsFree = (Map.data < Thresh_Free);
    IsUnknown = (Map.data > Thresh_Unknown & Map.data < 0.6);
    
    try
        se = strel('square', 3);
        IsUnknownDilated = imdilate(IsUnknown, se);
    catch
        U = IsUnknown;
        IsUnknownDilated = U | circshift(U,1,1) | circshift(U,-1,1) | circshift(U,1,2) | circshift(U,-1,2);
    end
    
    FrontierCells = IsFree & IsUnknownDilated;
    
    try
        [L, num] = bwlabel(FrontierCells, 8);
    catch
        L = double(FrontierCells);
        num = sum(FrontierCells(:)) > 0;
    end
    
    if num == 0
        return; 
    end
    
    % --- 2. 候補地点のリストアップ ---
    Candidates = [];
    Utilities = []; 
    
    for k = 1:num
        [r, c] = find(L == k);
        if length(r) < MinClusterSize
            continue;
        end
        
        mean_r = mean(r);
        mean_c = mean(c);
        world_x = Map.xmin + (mean_r - 1) * Map.res;
        world_y = Map.ymin + (mean_c - 1) * Map.res;
        
        Candidates = [Candidates, [world_x; world_y; 1.2]];
        Utilities = [Utilities, length(r)];
    end
    
    if isempty(Candidates)
        return;
    end
    
    % --- 3. 目標割り当て (強力な排他制御) ---
    beta = 5.0; 
    
    % ★ここが重要: 互いの目標を離す距離
    % ルートが被らないように、かなり大きく(5m)取る
    MinGoalDist = 5.0; 
    
    AssignedIndices = []; 
    AssignedPositions = []; 
    
    for i = 1:NumRobots
        MyPos = LeaderPositions(:, i);
        BestU = -inf;
        BestIdx = -1;
        
        for j = 1:size(Candidates, 2)
            % A. 既に割り当てられたクラスターは除外
            if any(AssignedIndices == j)
                continue;
            end
            
            CandidatePos = Candidates(:, j);
            
            % B. 他機のゴールと距離が近すぎる場合は除外
            IsTooClose = false;
            if ~isempty(AssignedPositions)
                for k = 1:size(AssignedPositions, 2)
                    dist = norm(CandidatePos(1:2) - AssignedPositions(1:2, k));
                    if dist < MinGoalDist
                        IsTooClose = true;
                        break;
                    end
                end
            end
            
            if IsTooClose
                continue; 
            end
            
            % 効用計算: (広さ) - beta * (距離)
            dist = norm(MyPos(1:2) - CandidatePos(1:2));
            U = Utilities(j) - beta * dist;
            
            if U > BestU
                BestU = U;
                BestIdx = j;
            end
        end
        
        if BestIdx ~= -1
            AssignedGoals(:, i) = Candidates(:, BestIdx);
            AssignedIndices = [AssignedIndices, BestIdx];
            AssignedPositions = [AssignedPositions, Candidates(:, BestIdx)];
        end
    end
end