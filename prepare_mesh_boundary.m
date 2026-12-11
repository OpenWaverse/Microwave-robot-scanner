function [vertices, dense] = prepare_mesh_boundary(points)
% 旧文件各行应沿轮廓依次排列；线性加密不改变实测折线的形状。
validateattributes(points, {'numeric'}, {'real', 'finite', '2d', 'ncols', 2});
vertices = double(points);
if size(vertices, 1) > 1 && isequal(vertices(1, :), vertices(end, :))
    vertices(end, :) = [];
end
vertices = vertices([true; any(diff(vertices, 1, 1) ~= 0, 2)], :);
if size(vertices, 1) < 3 || size(unique(vertices, 'rows'), 1) ~= size(vertices, 1)
    error('mesh:Boundary', 'The boundary needs at least 3 distinct points in perimeter order.');
end
n = size(vertices, 1);
vertices(end + 1, :) = vertices(1, :);
scale = max(1, max(max(vertices) - min(vertices)));
areaTolerance = 1e-10 * scale^2;
if polyarea(vertices(:, 1), vertices(:, 2)) <= areaTolerance
    error('mesh:Boundary', 'The boundary has zero area. Choose a complete closed outline.');
end
for i = 1:n
    a = vertices(i, :); b = vertices(i + 1, :);
    for j = i+2:n
        if i == 1 && j == n, continue; end
        c = vertices(j, :); d = vertices(j + 1, :);
        cross2 = @(u, v) u(1) * v(2) - u(2) * v(1);
        signs = [cross2(b-a, c-a), cross2(b-a, d-a), cross2(d-c, a-c), cross2(d-c, b-c)];
        overlap = all(max(min(a, b), min(c, d)) <= min(max(a, b), max(c, d)) + 1e-10*scale);
        if overlap && min(signs(1:2)) <= areaTolerance && max(signs(1:2)) >= -areaTolerance && ...
                min(signs(3:4)) <= areaTolerance && max(signs(3:4)) >= -areaTolerance
            error('mesh:BoundaryOrder', 'Boundary edges cross. The old file must list points in perimeter order.');
        end
    end
end
lengths = sqrt(sum(diff(vertices).^2, 2));
distance = [0; cumsum(lengths)];
% 通常按 0.5 mm 弧长间隔补点，同时保留顶点并限制显示用点数。
sampleCount = min(20000, max(1, ceil(distance(end) / 0.5)));
queries = unique([distance; linspace(0, distance(end), sampleCount + 1)']);
dense = interp1(distance, vertices, queries, 'linear');
end
