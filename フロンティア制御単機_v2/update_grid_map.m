function Map = update_grid_map(Map, Pose, Ang, ranges1, ranges2, stepnum)
% UPDATE_GRID_MAP (壁保持 & 黄色化防止版)
% 1. 壁(>0.6)はFree更新で消さない
% 2. MaxDist=4.0m で幻の壁防止

    % === パラメータ設定 ===
    MaxDist = 4.0;      
    
    Prob_Occ = 0.7;     
    Prob_Free = 0.35; % 壁保持を入れたので、Free更新は標準的な強さに戻す
    
    Thresh_Max = 0.98;  
    Thresh_Min = 0.02;  
    % ====================
    
    rob_x = round((Pose(1) - Map.xmin) / Map.res) + 1;
    rob_y = round((Pose(2) - Map.ymin) / Map.res) + 1;
    
    fov = 240 * (pi/180);
    angles = linspace(-fov/2, fov/2, stepnum);
    yaw = Ang(3);
    
    valid1 = (ranges1 > 0.2); 
    valid2 = (ranges2 > 0.2);
    
    r_all = [ranges1(valid1), ranges2(valid2)];
    th_all = [angles(valid1) + yaw, angles(valid2) + yaw + pi];
    
    for i = 1:length(r_all)
        dist = r_all(i);
        theta = th_all(i);
        
        is_hit = (dist < MaxDist - 0.1); 
        if ~is_hit
            dist = MaxDist; 
        end
        
        world_x = Pose(1) + dist * cos(theta);
        world_y = Pose(2) + dist * sin(theta);
        
        obs_x = round((world_x - Map.xmin) / Map.res) + 1;
        obs_y = round((world_y - Map.ymin) / Map.res) + 1;
        
        num_points = ceil(dist / Map.res * 1.5);
        line_x = round(linspace(rob_x, obs_x, num_points));
        line_y = round(linspace(rob_y, obs_y, num_points));
        
        valid_idx = (line_x >= 1 & line_x <= Map.cols & ...
                     line_y >= 1 & line_y <= Map.rows);
        line_x = line_x(valid_idx);
        line_y = line_y(valid_idx);
        
        if isempty(line_x), continue; end
        
        % 1. 通過領域 (Free) の更新
        if is_hit
            free_len = length(line_x) - 1;
        else
            free_len = length(line_x);
        end
        
        if free_len > 0
            free_ind = sub2ind(size(Map.data), line_x(1:free_len), line_y(1:free_len));
            
            % ★ここが修正ポイント: 既に壁(>0.6)の場所はFree更新リストから除外して保持する★
            keep_wall_mask = Map.data(free_ind) > 0.6;
            free_ind(keep_wall_mask) = []; 
            
            if ~isempty(free_ind)
                Map.data(free_ind) = (Map.data(free_ind) * Prob_Free) ./ ...
                    (Map.data(free_ind) * Prob_Free + (1 - Map.data(free_ind)) * (1 - Prob_Free));
            end
        end
        
        % 2. 壁領域 (Occupied) の更新
        if is_hit
            occ_ind = sub2ind(size(Map.data), line_x(end), line_y(end));
            Map.data(occ_ind) = (Map.data(occ_ind) * Prob_Occ) ./ ...
                (Map.data(occ_ind) * Prob_Occ + (1 - Map.data(occ_ind)) * (1 - Prob_Occ));
        end
    end
    
    Map.data(Map.data > Thresh_Max) = Thresh_Max;
    Map.data(Map.data < Thresh_Min) = Thresh_Min;

end