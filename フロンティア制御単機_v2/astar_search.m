function Path = astar_search(Map, StartPos, GoalPos)
% ASTAR_SEARCH A*アルゴリズムによる経路探索
% StartPos, GoalPos: [x; y] ワールド座標
% Path: [x1, y1; x2, y2; ...] 経路点のリスト (見つからなければ空)

    % グリッド座標へ変換
    sx = round((StartPos(1) - Map.xmin) / Map.res) + 1;
    sy = round((StartPos(2) - Map.ymin) / Map.res) + 1;
    gx = round((GoalPos(1) - Map.xmin) / Map.res) + 1;
    gy = round((GoalPos(2) - Map.ymin) / Map.res) + 1;
    
    % 範囲チェック
    if sx < 1 || sx > Map.cols || sy < 1 || sy > Map.rows || ...
       gx < 1 || gx > Map.cols || gy < 1 || gy > Map.rows
        Path = []; return;
    end
    
    % ゴールが障害物の中なら、近くの空き地を探す (簡易リカバリー)
    if Map.data(gx, gy) > 0.6
        % 周囲を探索して空いている場所を新ゴールにする
        found = false;
        for r = 1:5
            for dx = -r:r
                for dy = -r:r
                    nx = gx+dx; ny = gy+dy;
                    if nx>0 && nx<=Map.cols && ny>0 && ny<=Map.rows && Map.data(nx,ny) < 0.6
                        gx = nx; gy = ny;
                        found = true; break;
                    end
                end
                if found, break; end
            end
            if found, break; end
        end
        if ~found, Path = []; return; end
    end

    % A* 初期化
    G = inf(Map.cols, Map.rows);
    F = inf(Map.cols, Map.rows);
    ParentX = zeros(Map.cols, Map.rows);
    ParentY = zeros(Map.cols, Map.rows);
    Closed = false(Map.cols, Map.rows);
    
    G(sx, sy) = 0;
    F(sx, sy) = heuristic(sx, sy, gx, gy);
    
    % OpenList: [f_score, x, y]
    OpenList = [F(sx, sy), sx, sy];
    
    found_path = false;
    
    while ~isempty(OpenList)
        % F値が最小のノードを取得
        [~, idx] = min(OpenList(:, 1));
        current = OpenList(idx, :);
        cx = current(2);
        cy = current(3);
        
        % OpenListから削除
        OpenList(idx, :) = [];
        Closed(cx, cy) = true;
        
        % ゴール到達判定
        if cx == gx && cy == gy
            found_path = true;
            break;
        end
        
        % 8近傍探索
        neighbors = [0 1; 0 -1; 1 0; -1 0; 1 1; 1 -1; -1 1; -1 -1];
        dist_cost = [1  1   1   1   1.4  1.4   1.4   1.4];
        
        for k = 1:8
            nx = cx + neighbors(k, 1);
            ny = cy + neighbors(k, 2);
            
            % マップ外チェック
            if nx < 1 || nx > Map.cols || ny < 1 || ny > Map.rows
                continue;
            end
            
            % 障害物チェック (閾値0.6)
            if Map.data(nx, ny) > 0.6 || Closed(nx, ny)
                continue;
            end
            
            % 安全マージン（壁に近すぎる場所も避ける: コスト加算）
            penalty = 0;
            if Map.data(nx, ny) > 0.4 % Unknownや壁付近
                 penalty = 5.0; 
            end
            
            tentative_g = G(cx, cy) + dist_cost(k) + penalty;
            
            if tentative_g < G(nx, ny)
                ParentX(nx, ny) = cx;
                ParentY(nx, ny) = cy;
                G(nx, ny) = tentative_g;
                F(nx, ny) = G(nx, ny) + heuristic(nx, ny, gx, gy);
                
                % OpenListにあるか確認して更新または追加
                % (簡易実装: 毎回追加してsort依存にする方法もあるが、ここでは検索する)
                found_in_open = false;
                for i = 1:size(OpenList, 1)
                    if OpenList(i, 2) == nx && OpenList(i, 3) == ny
                        OpenList(i, 1) = F(nx, ny);
                        found_in_open = true;
                        break;
                    end
                end
                if ~found_in_open
                    OpenList = [OpenList; F(nx, ny), nx, ny];
                end
            end
        end
    end
    
    % 経路復元
    if found_path
        Path = [];
        curr_x = gx;
        curr_y = gy;
        while curr_x ~= sx || curr_y ~= sy
            wx = Map.xmin + (curr_x - 1) * Map.res;
            wy = Map.ymin + (curr_y - 1) * Map.res;
            Path = [[wx; wy], Path];
            
            px = ParentX(curr_x, curr_y);
            py = ParentY(curr_x, curr_y);
            curr_x = px;
            curr_y = py;
        end
        % スタート地点は含めない（動き出し用）
    else
        Path = [];
    end
end

function h = heuristic(x1, y1, x2, y2)
    % ユークリッド距離をヒューリスティックにする
    h = sqrt((x1 - x2)^2 + (y1 - y2)^2);
end