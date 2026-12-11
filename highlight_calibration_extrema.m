function highlight_calibration_extrema(ax, points)
% 标出全部旧数据的四个坐标极值；并列极值全部高亮。
if isempty(points), return; end
values = [min(points(:, 1)), max(points(:, 1)), min(points(:, 2)), max(points(:, 2))];
names = {'X min', 'X max', 'Y min', 'Y max'};
colors = [0.8, 0.25, 0; 0.8, 0.25, 0; 0.45, 0, 0.8; 0.45, 0, 0.8];
summary = cell(4, 1);
for k = 1:4
    dimension = ceil(k / 2);
    ids = find(points(:, dimension) == values(k));
    plot(ax, points(ids, 1), points(ids, 2), 's', 'Color', colors(k, :), ...
        'MarkerSize', 12, 'LineWidth', 2, 'Tag', 'ReferenceExtrema', 'HitTest', 'off');
    for row = ids'
        text(ax, points(row, 1), points(row, 2), sprintf('\n%s: P%d (%.6g, %.6g)', ...
            names{k}, row, points(row, 1), points(row, 2)), 'Color', colors(k, :), ...
            'FontWeight', 'bold', 'VerticalAlignment', 'top', 'HitTest', 'off', 'Tag', 'ExtremaLabel');
    end
    summary{k} = sprintf('%s = %.6g mm', names{k}, values(k));
end
text(ax, 0.02, 0.98, strjoin(summary, newline), 'Units', 'normalized', ...
    'VerticalAlignment', 'top', 'BackgroundColor', 'white', 'FontWeight', 'bold', ...
    'Tag', 'ExtremaSummary', 'HitTest', 'off');
end
