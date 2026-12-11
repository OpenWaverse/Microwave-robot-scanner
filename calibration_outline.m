function outline = calibration_outline(points)
% 将已确认点按最近邻顺序连接；去除重合点，三个及以上点闭合。
% 这是显示用的连接顺序，不改变校准编号、采点顺序或拟合数据。
points = unique(points, 'rows', 'sorted');
count = size(points, 1);
if count < 2
    outline = points;
    return;
end
order = zeros(count, 1);
order(1) = 1;
remaining = true(count, 1);
remaining(1) = false;
for index = 2:count
    candidates = find(remaining);
    delta = points(candidates, :) - points(order(index - 1), :);
    [~, nearest] = min(sum(delta.^2, 2));
    order(index) = candidates(nearest);
    remaining(order(index)) = false;
end
outline = points(order, :);
if count >= 3
    outline(end + 1, :) = outline(1, :);
end
end
