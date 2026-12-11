function quality = check_calibration_rigid2d(oldPoints, newPoints, fit, tolerance)
% 检查全部对应点对；有限采样不能证明整个样品没有局部形变。
pairs = nchoosek(1:size(oldPoints, 1), 2);
quality.edge_point_pairs = pairs;
quality.two_point_only = size(oldPoints, 1) == 2;
oldEdges = oldPoints(pairs(:, 1), :) - oldPoints(pairs(:, 2), :);
newEdges = newPoints(pairs(:, 1), :) - newPoints(pairs(:, 2), :);
quality.old_edge_lengths_mm = sqrt(sum(oldEdges.^2, 2));
quality.new_edge_lengths_mm = sqrt(sum(newEdges.^2, 2));
quality.edge_error_mm = abs(quality.new_edge_lengths_mm - quality.old_edge_lengths_mm);
quality.edge_tolerance_mm = tolerance.edge_absolute_mm + ...
    tolerance.edge_relative * quality.old_edge_lengths_mm;
quality.point_error_mm = sqrt(sum(fit.residuals_mm.^2, 2));
oldCentered = oldPoints - mean(oldPoints, 1);
newCentered = newPoints - mean(newPoints, 1);
oldSingular = svd(oldCentered);
newSingular = svd(newCentered);
quality.reference_shape_ratio = oldSingular(2) / max(oldSingular(1), eps);
quality.current_shape_ratio = newSingular(2) / max(newSingular(1), eps);
quality.estimated_scale = sum(sum((oldCentered * fit.rotation_matrix') .* newCentered)) / sum(oldCentered(:).^2);
% 使用全部点的最佳正交变换判断镜像，不依赖输入前三点的排列。
[u, ~, v] = svd(oldCentered' * newCentered);
quality.orientation_reversed = ~quality.two_point_only && det(v * u') < 0;
reasons = strings(0, 1);
if ~quality.two_point_only && (quality.reference_shape_ratio < 0.01 || quality.current_shape_ratio < 0.01)
    reasons(end + 1) = "Points are coincident or nearly collinear. Select well-spread points.";
end
if quality.orientation_reversed
    reasons(end + 1) = "Point orientation is reversed. Check reference IDs and point order.";
end
if any(quality.edge_error_mm > quality.edge_tolerance_mm)
    reasons(end + 1) = "Point-to-point distances changed beyond tolerance (possible wrong input, scaling or deformation).";
end
if any(quality.point_error_mm > tolerance.point_error_mm)
    reasons(end + 1) = "Rigid-fit point error exceeds tolerance. Re-check the corresponding points.";
end
quality.valid = isempty(reasons);
quality.reasons = reasons;
quality.tolerance = tolerance;
end
