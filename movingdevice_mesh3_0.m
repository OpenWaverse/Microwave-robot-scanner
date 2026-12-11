function state = movingdevice_mesh3_0(fig, sp, reference, fit, startID, initialMm, initialSteps, robotState, cfg)
% 在同一窗口切换到旧坐标 mesh 页面，复用已连接串口和当前步数。
% robotState / cfg (optional): homing state and robot_config from
% movingdevice3_0. Nodes outside the travel limits are marked and cannot be
% selected; moves go through robot_move.
if nargin < 9 || isempty(cfg), cfg = robot_config(); end
if nargin < 8 || isempty(robotState), robotState = robot_new_state(cfg); end
children = findall(fig, '-property', 'Visible');
children(children == fig) = [];
visibility = get(children, 'Visible');
callbacks = get(fig, {'WindowKeyPressFcn', 'WindowKeyReleaseFcn', 'WindowButtonDownFcn', 'CloseRequestFcn'});
set(children, 'Visible', 'off');
panel = uipanel(fig, 'Units', 'normalized', 'Position', [0, 0, 1, 1], 'BorderType', 'none', 'Tag', 'MeshPage');
pageCleanup = onCleanup(@() restorePage(fig, children, visibility, callbacks, panel));
try
    state = runMesh(fig, panel, sp, reference, fit, startID, initialMm, initialSteps, robotState, cfg);
catch exception
    if isgraphics(fig), rethrow(exception); end
    % 页面尚在创建时关闭窗口，不再访问已删除的控件。
    state = struct('position_steps', initialSteps, 'movement_history', zeros(0, 2), 'retry', false, ...
        'robot_state', robotState);
end
end

function state = runMesh(fig, panel, sp, reference, fit, startID, initialMm, initialSteps, robotState, cfg)
STEP_PER_MM = cfg.step_per_mm;
originSteps = round(initialMm * STEP_PER_MM);
outsideLimits = false(0, 1);   % mesh nodes outside the robot travel limits
positionSteps = initialSteps;
history = zeros(0, 2);
quitRequested = false;
retryRequested = false;
busy = false;
motionValid = true;
pendingNode = [];
selectedNode = [];
visited = false(0, 1);
mesh = [];
boundary = [];
meshReady = false;
scan = evalin('base', 'mesh_scan_config');
scan.mesh_ready = false;
scan.requires_start_positioning = false;
scan.mapping_mode = 'Full rigid inverse: old coordinates to current device coordinates';
scan.position_formula = 'current_xy = (old_xy - current_to_old_translation_mm) * current_to_old_rotation_matrix';
scan.current_to_old_translation_mm = fit.new_origin_mm;
scan.current_to_old_rotation_matrix = fit.rotation_matrix;
scan.start_target_current_xy = (reference(startID, :) - fit.new_origin_mm) * fit.rotation_matrix;
scan.points_old_xy = zeros(0, 2);
scan.points_current_xy = zeros(0, 2);
scan.motion_valid = true;
scan.visited_node_ids = [];
set(fig, 'WindowKeyPressFcn', @keyPressed, 'WindowKeyReleaseFcn', [], ...
    'WindowButtonDownFcn', [], 'CloseRequestFcn', @closeRequested);
heading = 'Rigid consistency check PASSED';
if fit.quality.two_point_only
    heading = 'Two-point fit: no independent check point; translation and rotation only.';
end
uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.02, 0.9, 0.96, 0.09], ...
    'FontSize', 13, 'Tag', 'ScanSummary', 'String', sprintf(['%s\nMesh start point: P%d | ' ...
    'Scan rotation: %.6f deg | RMS error: %.6g mm'], heading, startID, -fit.rotation_angle_deg, fit.rms_error_mm));
ax = axes(panel, 'Units', 'normalized', 'Position', [0.07, 0.18, 0.66, 0.66], 'Tag', 'MeshCoordinates');
hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'Old X (mm)'); ylabel(ax, 'Old Y (mm)');
title(ax, 'Old calibration mesh - select a node, then confirm movement');
set(ax, 'ButtonDownFcn', []);
disableDefaultInteractivity(ax);
plot(ax, reference(:, 1), reference(:, 2), '.', 'Color', [0.3, 0.3, 0.3], 'HitTest', 'off', 'PickableParts', 'none');
try
    [~, boundary] = prepare_mesh_boundary(reference);
    plot(ax, boundary(:, 1), boundary(:, 2), '-', 'Color', [0, 0.5, 0.25], ...
        'LineWidth', 2, 'Tag', 'MeshBoundary', 'HitTest', 'off', 'PickableParts', 'none');
    lower = min(boundary); upper = max(boundary); margin = max(5, 0.05 * max(upper-lower));
    xlim(ax, [lower(1)-margin, upper(1)+margin]); ylim(ax, [lower(2)-margin, upper(2)+margin]);
    boundaryError = '';
catch exception
    boundaryError = exception.message;
end
highlight_calibration_extrema(ax, reference);
set(findall(ax, 'Tag', 'ExtremaLabel'), 'PickableParts', 'none');
set(findall(ax, 'Tag', 'ReferenceExtrema'), 'PickableParts', 'none');
plot(ax, reference(startID, 1), reference(startID, 2), 'mp', 'MarkerSize', 13, ...
    'LineWidth', 2, 'HitTest', 'off', 'PickableParts', 'none');
currentMarker = plot(ax, NaN, NaN, 'kx', 'MarkerSize', 13, 'LineWidth', 2, ...
    'Tag', 'MeshCurrentPosition', 'HitTest', 'off', 'PickableParts', 'none');
selectedMarker = plot(ax, NaN, NaN, 'mo', 'MarkerSize', 13, 'LineWidth', 2, ...
    'Tag', 'MeshSelectedNode', 'HitTest', 'off', 'PickableParts', 'none');
visitedMarker = plot(ax, NaN, NaN, 'go', 'MarkerSize', 7, 'LineWidth', 1.5, ...
    'Tag', 'MeshVisitedNodes', 'HitTest', 'off', 'PickableParts', 'none');
uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.76, 0.78, 0.21, 0.04], 'String', 'Mesh spacing X / Y (mm)');
spacingX = uicontrol(panel, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.76, 0.73, 0.09, 0.045], 'String', '5', 'Tag', 'MeshSpacingX');
spacingY = uicontrol(panel, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.87, 0.73, 0.09, 0.045], 'String', '5', 'Tag', 'MeshSpacingY');
generateButton = uicontrol(panel, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.76, 0.66, 0.2, 0.05], ...
    'String', 'Generate mesh', 'Tag', 'GenerateMesh', 'Callback', @generateMesh);
uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.75, 0.49, 0.23, 0.15], 'FontSize', 10, ...
    'String', sprintf(['Blue: regular mesh nodes\nOrange: boundary intersections\nGreen rings: visited nodes\nBlack cross: commanded position\n' ...
    'Grid is anchored at P%d.\nBoundary follows the old file order.\nBlank clicks and movement keys are disabled.'], startID));
positionStatus = uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.75, 0.335, 0.23, 0.145], ...
    'FontSize', 11, 'FontWeight', 'bold', 'Tag', 'MeshPositionStatus');
nodeStatus = uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.75, 0.2, 0.23, 0.125], ...
    'FontSize', 11, 'Tag', 'MeshNodeStatus');
uicontrol(panel, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.76, 0.14, 0.2, 0.045], ...
    'String', 'Back to re-calibration', 'Tag', 'MeshRetry', 'Callback', @retry);
confirmButton = uicontrol(panel, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.76, 0.09, 0.2, 0.045], 'String', 'Confirm move', 'Tag', 'ConfirmMeshMove', ...
    'FontWeight', 'bold', 'Enable', 'off', 'Callback', @confirmMove);
status = uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.02, 0.045, 0.71, 0.07], ...
    'FontSize', 12, 'Tag', 'MeshStatus');
uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.02, 0.005, 0.96, 0.03], ...
    'String', 'Workspace: mesh_scan_config, mesh_grid_points (old XY), recalibration_rms_mm | Q / Esc: Exit');
if isempty(boundaryError)
    set(status, 'String', 'Enter X / Y mesh spacing, then click Generate mesh. No movement is sent when generating a mesh.');
else
    set(status, 'String', boundaryError); set(generateButton, 'Enable', 'off');
end
updatePosition(); publish();
setappdata(panel, 'Ready', true);
while ~quitRequested && ~retryRequested
    pause(0.02);
    if quitRequested || retryRequested || isempty(pendingNode), continue; end
    node = pendingNode; pendingNode = [];
    target = mesh.points_current_xy(node, :);
    targetSteps = round((target - initialMm) * STEP_PER_MM);
    delta = targetSteps - positionSteps;
    try
        if any(delta ~= 0)
            % "-dy,dx" through robot_move (limits, timeout from the move
            % length). Nodes outside the limits cannot be selected, so a
            % mesh target is never clipped.
            robotState.total_steps = originSteps + positionSteps;
            [robotState, moveOk, moveMessage] = robot_move(sp, robotState, delta, cfg, @robotLog);
            if ~moveOk
                if contains(moveMessage, "OUT_OF_RANGE")
                    % Rejected before moving: the position is still valid.
                    busy = false; updatePosition();
                    set(generateButton, 'Enable', 'on');
                    set(status, 'String', char(moveMessage));
                    continue;
                end
                error('mesh:Motion', '%s', moveMessage);
            end
            positionSteps = robotState.total_steps - originSteps;
            history(end + 1, :) = initialMm + positionSteps / STEP_PER_MM; %#ok<AGROW>
        end
        visited(node) = true;
        scan.last_completed_node_id = node;
        busy = false;
        publish();
        if ~quitRequested
            updatePosition();
            set(visitedMarker, 'XData', mesh.points_old_xy(visited, 1), 'YData', mesh.points_old_xy(visited, 2));
            set(generateButton, 'Enable', 'on');
            set(status, 'String', sprintf('Node %d reached. Select another node, then click Confirm move.', node));
        end
    catch exception
        % 通信失败后位置未知，禁止继续计算相对步数，也不把目标当成已到达。
        busy = false; motionValid = false; scan.motion_valid = false;
        publish();
        updatePosition();
        if isgraphics(status)
            set(status, 'String', ['Motion stopped: ' exception.message ' Close and restart (the robot is homed again).']);
        end
    end
end
state.position_steps = positionSteps;
state.movement_history = history;
state.retry = retryRequested;
state.robot_state = robotState;

    function generateMesh(varargin)
        if busy || ~motionValid || quitRequested, return; end
        spacing = [str2double(get(spacingX, 'String')), str2double(get(spacingY, 'String'))];
        % 每次生成前使旧 mesh 失效，输入错误时不能误点旧节点。
        meshReady = false; mesh = []; visited = false(0, 1);
        selectedNode = []; set(confirmButton, 'Enable', 'off');
        set(nodeStatus, 'String', 'No target selected.');
        delete(findall(ax, 'Tag', 'MeshNodes')); delete(findall(ax, 'Tag', 'MeshGridLines'));
        delete(findall(ax, 'Tag', 'MeshOutsideNodes')); outsideLimits = false(0, 1);
        set(visitedMarker, 'XData', NaN, 'YData', NaN);
        set(selectedMarker, 'XData', NaN, 'YData', NaN);
        scan.last_completed_node_id = []; publish(); updatePosition();
        try
            mesh = build_calibration_mesh(reference, spacing, reference(startID, :));
            mesh.points_current_xy = (mesh.points_old_xy - fit.new_origin_mm) * fit.rotation_matrix;
            visited = false(size(mesh.points_old_xy, 1), 1);
            plot(ax, mesh.segments_old_xy(:, 1), mesh.segments_old_xy(:, 2), '-', 'Color', [0.72, 0.78, 0.83], ...
                'Tag', 'MeshGridLines', 'HitTest', 'off', 'PickableParts', 'none');
            for type = 0:1
                ids = find(mesh.is_boundary == logical(type));
                if type == 0, color = [0.1, 0.4, 0.85]; else, color = [0.95, 0.4, 0.05]; end
                scatter(ax, mesh.points_old_xy(ids, 1), mesh.points_old_xy(ids, 2), 28, color, 'filled', ...
                    'Tag', 'MeshNodes', 'UserData', ids, 'ButtonDownFcn', @nodeClicked, 'PickableParts', 'visible');
            end
            uistack(currentMarker, 'top'); uistack(selectedMarker, 'top'); uistack(visitedMarker, 'top');
            meshReady = true;
            set(status, 'String', sprintf('%d nodes generated (%d on boundary). Select a node, then click Confirm move.', ...
                size(mesh.points_old_xy, 1), nnz(mesh.is_boundary)));
            % Nodes the robot cannot reach (homed axes only): red crosses.
            targetSteps = round(mesh.points_current_xy * STEP_PER_MM);
            limitSteps = round(cfg.limit_mm * STEP_PER_MM);
            outsideLimits = any((targetSteps < 0 | targetSteps > limitSteps) & robotState.homed, 2);
            if any(outsideLimits)
                plot(ax, mesh.points_old_xy(outsideLimits, 1), mesh.points_old_xy(outsideLimits, 2), 'rx', ...
                    'MarkerSize', 9, 'LineWidth', 1.5, 'Tag', 'MeshOutsideNodes', 'HitTest', 'off', 'PickableParts', 'none');
                set(status, 'String', sprintf(['%d nodes generated. Warning: %d nodes are outside the travel limits ' ...
                    '(0..%g x 0..%g mm) and cannot be reached (red crosses).'], ...
                    size(mesh.points_old_xy, 1), nnz(outsideLimits), cfg.limit_mm));
            end
        catch exception
            mesh = []; set(status, 'String', exception.message);
        end
        publish();
    end

    function nodeClicked(source, event)
        if busy || ~meshReady || ~motionValid || quitRequested || ~strcmp(get(fig, 'SelectionType'), 'normal'), return; end
        if isstruct(event) && isfield(event, 'IntersectionPoint')
            point = event.IntersectionPoint;
        elseif isobject(event) && isprop(event, 'IntersectionPoint')
            point = event.IntersectionPoint;
        else
            cursor = get(ax, 'CurrentPoint'); point = cursor(1, :);
        end
        ids = get(source, 'UserData');
        if isempty(ids) || numel(point) < 2 || any(~isfinite(point(1:2))), return; end
        [distance, nearest] = min(sum((mesh.points_old_xy(ids, :) - point(1:2)).^2, 2));
        pixels = getpixelposition(ax, true);
        mmPerPixel = max([diff(xlim(ax))/pixels(3), diff(ylim(ax))/pixels(4)]);
        if sqrt(distance) > 8 * mmPerPixel, return; end
        node = ids(nearest);
        if numel(outsideLimits) >= node && outsideLimits(node)
            set(status, 'String', sprintf('Node %d is outside the robot travel limits (0..%g x 0..%g mm) and cannot be reached.', ...
                node, cfg.limit_mm));
            return;
        end
        targetSteps = round((mesh.points_current_xy(node, :) - initialMm) * STEP_PER_MM);
        if any(~isfinite(targetSteps)) || any(abs(targetSteps - positionSteps) > double(intmax('int32')))
            set(status, 'String', 'Target displacement exceeds the controller range.'); return;
        end
        % 点选只预览目标，只有确认按钮才能排入运动命令。
        selectedNode = node;
        set(confirmButton, 'Enable', 'on');
        set(selectedMarker, 'XData', mesh.points_old_xy(node, 1), 'YData', mesh.points_old_xy(node, 2));
        old = mesh.points_old_xy(node, :); current = mesh.points_current_xy(node, :);
        set(nodeStatus, 'String', sprintf('Node %d\nOld target: (%.6g, %.6g) mm\nDevice target: (%.6g, %.6g) mm', ...
            node, old(1), old(2), current(1), current(2)));
        set(status, 'String', 'Target selected. Review its coordinates, then click Confirm move.');
    end

    function confirmMove(varargin)
        if busy || ~meshReady || ~motionValid || quitRequested || isempty(selectedNode), return; end
        pendingNode = selectedNode;
        selectedNode = [];
        busy = true;
        set(confirmButton, 'Enable', 'off');
        set(generateButton, 'Enable', 'off');
        updatePosition();
        set(status, 'String', 'Moving to the confirmed mesh node. Please wait.');
    end

    function updatePosition()
        current = initialMm + positionSteps / STEP_PER_MM;
        old = current * fit.rotation_matrix' + fit.new_origin_mm;
        if isgraphics(currentMarker), set(currentMarker, 'XData', old(1), 'YData', old(2)); end
        if ~isgraphics(positionStatus), return; end
        heading = 'Current position (commanded)';
        if busy
            heading = 'Moving - last completed position';
        elseif ~motionValid
            heading = 'Position unknown - last completed values';
        end
        nodeText = '';
        if meshReady && isfield(scan, 'last_completed_node_id') && ~isempty(scan.last_completed_node_id)
            nodeText = sprintf('\nLast reached node: %d', scan.last_completed_node_id);
        end
        set(positionStatus, 'String', sprintf('%s\nOld X: %.4f mm | Y: %.4f mm\nDevice X: %.4f mm | Y: %.4f mm%s', ...
            heading, old(1), old(2), current(1), current(2), nodeText));
    end

    function publish()
        scan.valid = motionValid;
        scan.mesh_ready = meshReady;
        scan.current_position_mm = initialMm + positionSteps / STEP_PER_MM;
        scan.current_position_old_mm = scan.current_position_mm * fit.rotation_matrix' + fit.new_origin_mm;
        scan.points_old_xy = zeros(0, 2); scan.points_current_xy = zeros(0, 2);
        scan.spacing_mm = []; scan.grid_origin_old_xy = [];
        scan.is_boundary = false(0, 1); scan.is_regular_grid = false(0, 1);
        scan.boundary_old_xy = boundary;
        scan.visited_node_ids = find(visited);
        if meshReady
            scan.points_old_xy = mesh.points_old_xy;
            scan.points_current_xy = mesh.points_current_xy;
            scan.spacing_mm = mesh.spacing_mm;
            scan.grid_origin_old_xy = mesh.origin_old_xy;
            scan.is_boundary = mesh.is_boundary;
            scan.is_regular_grid = mesh.is_regular_grid;
        end
        assignin('base', 'mesh_scan_config', scan);
        assignin('base', 'mesh_grid_points', scan.points_old_xy);
    end

    function robotLog(message)
        % Progress messages of robot_move.
        fprintf('%s\n', message);
        if isgraphics(status), set(status, 'String', char(message)); end
        drawnow limitrate;
    end

    function retry(varargin)
        if busy || ~motionValid, return; end
        retryRequested = true;
    end

    function keyPressed(~, event)
        if any(strcmpi(event.Key, {'q', 'escape'})), closeRequested(); end
    end

    function closeRequested(varargin)
        quitRequested = true; pendingNode = [];
        if isgraphics(fig), delete(fig); end
    end
end

function restorePage(fig, children, visibility, callbacks, panel)
if ~isgraphics(fig), return; end
if isgraphics(panel), delete(panel); end
for k = 1:numel(children)
    if isgraphics(children(k)), set(children(k), 'Visible', visibility{k}); end
end
set(fig, {'WindowKeyPressFcn', 'WindowKeyReleaseFcn', 'WindowButtonDownFcn', 'CloseRequestFcn'}, callbacks);
end
