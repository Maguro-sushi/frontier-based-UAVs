function Map = init_map(Area, Res)
% Area: [xmin, xmax, ymin, ymax], Res: resolution(m)
    Map.res = Res;
    Map.xmin = Area(1);
    Map.xmax = Area(2);
    Map.ymin = Area(3);
    Map.ymax = Area(4);
    Map.cols = ceil((Map.xmax - Map.xmin) / Map.res);
    Map.rows = ceil((Map.ymax - Map.ymin) / Map.res);
    Map.data = 0.5 * ones(Map.cols, Map.rows); % 0.5 = Unknown
    Map.x_range = linspace(Map.xmin, Map.xmax, Map.cols);
    Map.y_range = linspace(Map.ymin, Map.ymax, Map.rows);
end