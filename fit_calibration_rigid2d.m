function result = fit_calibration_rigid2d(referencePoints, currentPoints)
% 拟合二维刚体变换：当前坐标 = 旧坐标 * R' + t，不拟合缩放或镜像。
validateattributes(referencePoints, {'numeric'}, {'real', 'finite', '2d', 'ncols', 2});
validateattributes(currentPoints, {'numeric'}, {'real', 'finite', 'size', size(referencePoints)});
if size(referencePoints, 1) < 2
    error('recalibration:TooFewPoints', 'At least two corresponding points are required.');
end
referencePoints = double(referencePoints);
currentPoints = double(currentPoints);
oldCenter = mean(referencePoints, 1);
newCenter = mean(currentPoints, 1);
oldCentered = referencePoints - oldCenter;
newCentered = currentPoints - newCenter;
if norm(oldCentered, 'fro') < 1e-9 || norm(newCentered, 'fro') < 1e-9
    error('recalibration:DegeneratePoints', ...
        'The points coincide. Use spatially separated reference and measured points.');
end
[u, singularValues, v] = svd(oldCentered' * newCentered);
if singularValues(1, 1) < 1e-12
    error('recalibration:UndeterminedRotation', 'These point pairs do not determine a rotation.');
end
rotation = v * diag([1, sign(det(v * u'))]) * u';
translation = newCenter - oldCenter * rotation';
predicted = referencePoints * rotation' + translation;
residuals = currentPoints - predicted;
result.rotation_matrix = rotation;
result.rotation_angle_deg = atan2d(rotation(2, 1), rotation(1, 1));
result.new_origin_mm = translation;
result.predicted_points_mm = predicted;
result.residuals_mm = residuals;
result.rms_error_mm = sqrt(mean(sum(residuals.^2, 2)));
result.transform_convention = 'current_xy = old_xy * rotation_matrix'' + new_origin_mm';
end
