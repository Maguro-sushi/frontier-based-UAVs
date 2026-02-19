function BestGoal = get_single_goal(Map, CurrentPos, VisitedGoals)

    BestGoal = [];
    
    % --- 1. フロンティア抽出 ---
    Thresh_Free = 0.3;
    Thresh_Unknown = 0.45;
    MinClusterSize = 5; 
    
    IsFree = (Map.data < Thresh_Free);
    IsUnknown = (Map.data > Thresh_Unknown & Map.data < 0.6);
    
    % Unknown領域を膨張 (Image Processing Toolboxがない場合のエラー回避付き)
    try
        se = strel('square', 3);
        IsUnknownDilated = imdilate(IsUnknown, se);
    catch
        % 手動での膨張処理 (Toolboxなし用)
        U = IsUnknown;
        IsUnknownDilated = U | circshift(U,1,1) | circshift(U,-1,1) | circshift(U,1,2) | circshift(U,-1,2);
    end
    
    FrontierCells = IsFree & IsUnknownDilated;
    
    % ラベリング処理
    try
        [L, num] = bwlabel(FrontierCells, 8);
    catch
        % bwlabelがない場合の簡易処理
        L = double(FrontierCells);
        num = double(max(FrontierCells(:)) > 0);
    end
    
    if num == 0
        return;
    end
    
    % --- 2. 評価と選択 ---
    beta = 3.0;         % 距離の重み
    BestUtility = -inf; % 最大効用値の初期化
    IgnoreRadius = 0.5; % 既に行った場所とみなす半径
    
    for k = 1:num
        [r, c] = find(L == k);
        
        % 小さすぎるフロンティアは無視
        if length(r) < MinClusterSize
            continue;
        end
        
        % 重心(Centroid)計算
        mean_r = mean(r);
        mean_c = mean(c);
        
        % ワールド座標へ変換
        cx = Map.xmin + (mean_r - 1) * Map.res;
        cy = Map.ymin + (mean_c - 1) * Map.res;
        CandidatePos = [cx; cy];
        
        % --- 重複チェック (VisitedGoalsに含まれるか) ---
        is_visited = false;
        if ~isempty(VisitedGoals)
            for v = 1:size(VisitedGoals, 2)
                % 履歴からデータを取り出し、強制的に縦ベクトルにし、かつ最初の2要素(x,y)だけ使う
                HistoryPoint = VisitedGoals(:, v); 
                
                % 形状と要素数を合わせて比較
                if norm(CandidatePos(:) - HistoryPoint(1:2)) < IgnoreRadius
                    is_visited = true;
                    break;
                end
            end
        end
        
        if is_visited
            continue;
        end
        
        % --- 効用計算 (Utility) ---
        % U = (領域の広さ) - beta * (現在地からの距離)
        ClusterSize = length(r);
        Dist = norm(CurrentPos(1:2) - CandidatePos);
        
        Utility = ClusterSize - beta * Dist;
        
        % 最大効用のものを更新
        if Utility > BestUtility
            BestUtility = Utility;
            BestGoal = CandidatePos;
        end
    end
end