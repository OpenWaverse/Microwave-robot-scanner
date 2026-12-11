function mesh = build_calibration_mesh(points, spacing, origin)
% 在旧坐标系建立规则网格，并加入每条网格线与轮廓的交点。
validateattributes(spacing, {'numeric'}, {'real', 'finite', 'positive', 'size', [1, 2]});
validateattributes(origin, {'numeric'}, {'real', 'finite', 'size', [1, 2]});
[vertices, dense] = prepare_mesh_boundary(points);
lower = min(vertices); upper = max(vertices);
first = ceil((lower - origin) ./ spacing - 1e-10);
last = floor((upper - origin) ./ spacing + 1e-10);
counts = max(0, last - first + 1);
if any(~isfinite(counts)) || prod(counts) > 50000 || sum(counts) > 5000
    error('mesh:TooDense', 'Mesh is too dense (limit: 50,000 grid candidates). Increase the spacing.');
end
x = origin(1) + (first(1):last(1)) * spacing(1);
y = origin(2) + (first(2):last(2)) * spacing(2);
[xx, yy] = meshgrid(x, y);
[inside, boundary] = inpolygon(xx(:), yy(:), vertices(:, 1), vertices(:, 2));
lattice = [xx(inside), yy(inside)];
latticeBoundary = boundary(inside);
intersections = zeros(0, 2);
segments = zeros(0, 2);
for dimension = 1:2
    if dimension == 1, levels = x; else, levels = y; end
    for level = levels
        hits = zeros(0, 2);
        for edge = 1:size(vertices, 1)-1
            a = vertices(edge, :); b = vertices(edge + 1, :);
            delta = b(dimension) - a(dimension);
            if delta == 0
                if abs(a(dimension) - level) < 1e-9
                    hits = [hits; a; b]; %#ok<AGROW>
                end
            else
                t = (level - a(dimension)) / delta;
                if t >= -1e-10 && t <= 1+1e-10
                    hit = a + min(1, max(0, t)) * (b-a);
                    hit(dimension) = level;
                    hits(end + 1, :) = hit; %#ok<AGROW>
                end
            end
        end
        [~, keep] = unique(round(hits * 1e9) / 1e9, 'rows');
        hits = hits(keep, :);
        hits = sortrows(hits, 3-dimension);
        intersections = [intersections; hits]; %#ok<AGROW>
        for k = 1:size(hits, 1)-1
            midpoint = mean(hits(k:k+1, :), 1);
            if inpolygon(midpoint(1), midpoint(2), vertices(:, 1), vertices(:, 2))
                segments = [segments; hits(k:k+1, :); NaN, NaN]; %#ok<AGROW>
            end
        end
    end
end
% 仅为消除浮点重复点进行纳米级合并，不对 mesh 套用鼠标的 0.5 mm 吸附。
combined = [lattice; intersections];
[~, keep] = unique(round(combined * 1e8) / 1e8, 'rows', 'stable');
mesh.points_old_xy = combined(keep, :);
flags = [latticeBoundary; true(size(intersections, 1), 1)];
mesh.is_boundary = flags(keep);
mesh.is_regular_grid = keep <= size(lattice, 1);
mesh.spacing_mm = spacing;
mesh.origin_old_xy = origin;
mesh.boundary_vertices_old_xy = vertices;
mesh.boundary_old_xy = dense;
mesh.segments_old_xy = segments;
if isempty(mesh.points_old_xy)
    error('mesh:Empty', 'No mesh points fall inside the outline. Reduce the spacing.');
end
end
