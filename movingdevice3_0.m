function movingdevice3_0(onRecalibrated)
% 版本 3.0：键盘、鼠标和绝对目标输入共用同一运动控制。
% Homing version: "Start control" connects, homes both axes on the
% KTP-15-L sensors and moves to cfg.park_mm. Coordinates are absolute mm
% from the sensors (0..cfg.limit_mm). Settings: robot_config.m.
if nargin < 1, onRecalibrated = []; end
cfg = robot_config();
[referenceCalibration, sourceFile, cancelled] = chooseCalibrationData();
if cancelled, return; end
fig = figure('Visible', 'off');
figureCleanup = onCleanup(@() closeFigure(fig));
runControl(fig, referenceCalibration, sourceFile, cfg, onRecalibrated);
end

function runControl(fig, referenceCalibration, sourceFile, cfg, onRecalibrated)
STEP_PER_MM = cfg.step_per_mm;
CLICK_GRID_MM = 0.5;
% The start position is the park position reached after homing.
initialPositionMm = cfg.park_mm;
parkSteps = round(initialPositionMm * STEP_PER_MM);
robotState = robot_new_state(cfg);
% 圆柱作用位置 = 电机记录位置 + 此偏移，沿当前设备坐标轴，单位 mm。
SCAN_OFFSET_CURRENT_MM = cfg.scan_offset_mm;
X_RANGE_MM = [-10, cfg.limit_mm(1) + 10];
Y_RANGE_MM = [-10, cfg.limit_mm(2) + 10];
isRecalibration = ~isempty(sourceFile);
% 默认按上、下顺序选取 Y 极值点；并列时使用文件中第一个点。
defaultReferenceIDs = '';
if isRecalibration
    [~, topID] = max(referenceCalibration(:, 2));
    [~, bottomID] = min(referenceCalibration(:, 2));
    defaultReferenceIDs = sprintf('%d %d', topID, bottomID);
end
calibrationFile = fullfile(fileparts(mfilename('fullpath')), ...
    ['calibration_3_0_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss_SSS')) '.mat']);
% 默认容差，可根据实际定位精度调整；边长允许误差为绝对项加相对项。
tolerance.edge_absolute_mm = 3;
tolerance.edge_relative = 0.02;
tolerance.point_error_mm = 3;
reference_indices = [];
mesh_start_id = [];
recalibration_points = zeros(0, 2);
movement_history = initialPositionMm;
positionMm = initialPositionMm;
positionSteps = [0, 0];
pendingTarget = [];
result = [];
calibration_complete = false;
confirmed = false;
busy = false;
quitRequested = false;
movementEnabled = true;
pendingKey = "";
heldKeys = strings(0, 1);
statusNote = '';   % limit / recovery note shown with the next prompt
set(fig, 'Name', 'Moving Device 3.0 - Calibration', 'NumberTitle', 'off', ...
    'MenuBar', 'none', 'ToolBar', 'none', 'Position', [50, 30, 1300, 820], 'WindowState', 'maximized', ...
    'WindowKeyPressFcn', @keyPressed, 'WindowKeyReleaseFcn', @keyReleased, ...
    'CloseRequestFcn', @requestQuit);
statusLabel = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.02, 0.89, 0.96, 0.1], 'FontSize', 14, 'Tag', 'RecalibrationStatus');
referenceLabel = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.02, 0.81, 0.10, 0.045], 'String', 'Reference IDs (2+):');
idInput = uicontrol(fig, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.12, 0.81, 0.09, 0.05], 'String', defaultReferenceIDs, 'FontSize', 12, 'Tag', 'ReferenceIDs');
idButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.22, 0.81, 0.13, 0.05], 'String', 'Use reference points', 'Callback', @selectReferences);
meshLabel = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.36, 0.81, 0.11, 0.045], 'String', 'Mesh start point ID:');
meshInput = uicontrol(fig, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.48, 0.81, 0.07, 0.05], 'String', '', 'Tag', 'MeshStartID');
originButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.58, 0.81, 0.18, 0.05], 'String', 'Start control', ...
    'Enable', 'off', 'Callback', @confirmOrigin, 'KeyPressFcn', @keyPressed, 'KeyReleaseFcn', @keyReleased);
continueButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.79, 0.81, 0.17, 0.05], 'String', 'Continue', ...
    'Enable', 'off', 'Callback', @requestContinue);
oldAxes = axes(fig, 'Units', 'normalized', 'Position', [0.06, 0.35, 0.41, 0.43], 'Tag', 'ReferenceCoordinates');
configureAxes(oldAxes, 'Old calibration - reference coordinates');
plot(oldAxes, referenceCalibration(:, 1), referenceCalibration(:, 2), 'bo');
referenceOutline = calibration_outline(referenceCalibration);
plot(oldAxes, referenceOutline(:, 1), referenceOutline(:, 2), '-', ...
    'Color', [0, 0.5, 0.25], 'LineWidth', 2, 'Tag', 'ReferenceOutline', 'HitTest', 'off');
oldSelection = plot(oldAxes, NaN, NaN, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
% 旧轮廓只标注极值点，全部编号和坐标仍可在表格中查看。
highlight_calibration_extrema(oldAxes, referenceCalibration);
newAxes = axes(fig, 'Units', 'normalized', 'Position', [0.56, 0.35, 0.41, 0.43]);
configureAxes(newAxes, 'Re-calibration - current coordinates');
trail = plot(newAxes, 0, 0, 'b.--', 'DisplayName', 'Current movement');
outlineLine = plot(newAxes, NaN, NaN, '-', 'Color', [0, 0.5, 0.25], ...
    'LineWidth', 2, 'Tag', 'CalibrationOutline', 'HitTest', 'off');
newMarkers = plot(newAxes, NaN, NaN, 'ro', 'MarkerSize', 9, 'DisplayName', 'Re-calibrated points');
currentMarker = plot(newAxes, 0, 0, 'ks', 'MarkerFaceColor', 'k', 'DisplayName', 'Current position');
set([trail, newMarkers, currentMarker], 'HitTest', 'off');
set(newAxes, 'ButtonDownFcn', @targetClicked, 'Tag', 'CurrentCoordinates');
referenceTable = uitable(fig, 'Units', 'normalized', 'Position', [0.04, 0.23, 0.42, 0.075], ...
    'Data', [(1:size(referenceCalibration, 1))', referenceCalibration], 'RowName', [], ...
    'ColumnName', {'Reference point ID', 'Old X (mm)', 'Old Y (mm)'}, ...
    'ColumnEditable', [false, false, false], 'ColumnWidth', {160, 150, 150}, ...
    'CellSelectionCallback', @selectTable);
dataTable = uitable(fig, 'Units', 'normalized', 'Position', [0.54, 0.23, 0.42, 0.075], ...
    'Data', zeros(0, 3), 'RowName', [], ...
    'ColumnName', {'Reference point ID', 'Current X (mm)', 'Current Y (mm)'}, ...
    'ColumnEditable', [false, true, true], 'ColumnFormat', {'numeric', 'numeric', 'numeric'}, ...
    'ColumnWidth', {160, 150, 150}, 'CellEditCallback', @editPoint, 'CellSelectionCallback', @selectTable);
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04, 0.16, 0.10, 0.04], 'String', 'Target X (mm)');
targetX = uicontrol(fig, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.15, 0.16, 0.13, 0.05], 'String', '', 'Tag', 'TargetX', 'Enable', 'off');
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.30, 0.16, 0.10, 0.04], 'String', 'Target Y (mm)');
targetY = uicontrol(fig, 'Style', 'edit', 'Units', 'normalized', ...
    'Position', [0.41, 0.16, 0.13, 0.05], 'String', '', 'Tag', 'TargetY', 'Enable', 'off');
moveButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.57, 0.16, 0.19, 0.05], 'String', 'Move to entered target', 'Enable', 'off', 'Callback', @targetEntered);
targetMarker = plot(newAxes, NaN, NaN, 'mx', 'MarkerSize', 12, 'HitTest', 'off');
plot(newAxes, initialPositionMm(1), initialPositionMm(2), 'gd', 'MarkerSize', 10, 'HitTest', 'off');
text(newAxes, initialPositionMm(1), initialPositionMm(2), ...
    sprintf(' Park (%.9g, %.9g)', initialPositionMm(1), initialPositionMm(2)), 'HitTest', 'off');
% Allowed travel after homing (0 = sensors).
plot(newAxes, [0, cfg.limit_mm(1), cfg.limit_mm(1), 0, 0], [0, 0, cfg.limit_mm(2), cfg.limit_mm(2), 0], ...
    'r--', 'LineWidth', 1, 'Tag', 'TravelLimits', 'HitTest', 'off');
if ~isRecalibration
    set(oldAxes, 'Visible', 'off');
    set(findall(oldAxes), 'Visible', 'off');
    set(referenceTable, 'Visible', 'off');
    set(referenceLabel, 'Visible', 'off');
    set(idInput, 'Visible', 'off'); set(idButton, 'Visible', 'off');
    set([meshLabel, meshInput], 'Visible', 'off');
    set(originButton, 'Enable', 'on');
    set(newAxes, 'Position', [0.06, 0.25, 0.57, 0.53]);
    set(dataTable, 'Position', [0.68, 0.25, 0.29, 0.53], ...
        'ColumnName', {'Point ID', 'X (mm)', 'Y (mm)'}, 'ColumnWidth', {90, 120, 120});
    title(newAxes, 'Calibration - click to move (0.5 mm snap)');
end
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.02, 0.065, 0.53, 0.065], 'FontSize', 11, ...
    'String', sprintf('Arrows: 5 mm | WASD: 1 mm | Enter: Record | Q / Esc: Exit\nMouse: 0.5 mm snap | Typed targets: no grid snap | Resume movement after editing.'));
resumeButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.56, 0.075, 0.18, 0.05], 'String', 'Resume movement', ...
    'Callback', @focusPlot, 'KeyPressFcn', @keyPressed, 'KeyReleaseFcn', @keyReleased);
set(fig, 'WindowButtonDownFcn', @windowClicked);
retryButton = uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', [0.77, 0.075, 0.20, 0.05], 'String', 'Re-calibrate', ...
    'Enable', 'off', 'Callback', @requestRetry);
workspaceLabel = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.02, 0.005, 0.96, 0.05], 'String', ['Reference file: ' sourceFile]);
updatePlot();
publishWorkspace();
if isRecalibration
    showStatus('Enter 2 or more reference IDs and the mesh start point ID, then click Use reference points.');
else
    showStatus('Click Start control to connect, home the robot and move to the park position.');
end
set(fig, 'Visible', 'on');
while ~confirmed && ~quitRequested
    pause(0.02);
end
if quitRequested, return; end
busy = true;
showStatus('Connecting to the controller...');
drawnow;
sp = openController(cfg);
serialCleanup = onCleanup(@() robot_close(sp));
% Homing replaces the typed initial coordinates: x, then y, then park.
[robotState, homingOk, homingMessage] = robot_home(sp, robotState, cfg, @robotLog);
if quitRequested, return; end
if ~homingOk
    showStatus(sprintf('Homing failed: %s', homingMessage));
    uiwait(errordlg(sprintf(['Homing failed:\n%s\n\nCheck the sensors (mover_robot_manual, "sens") ' ...
        'and the directions in robot_config.m, then restart.'], homingMessage), 'Homing failed', 'modal'));
    requestQuit();
    return;
end
positionSteps = robotState.total_steps - parkSteps;
positionMm = initialPositionMm + positionSteps / STEP_PER_MM;
movement_history(end + 1, :) = positionMm;
updatePlot();
busy = false;
if quitRequested, return; end
delete(originButton);
set(continueButton, 'Enable', 'on');
set(retryButton, 'Enable', 'on');
if ~isRecalibration, set(retryButton, 'Visible', 'off'); end
set([targetX, targetY, moveButton], 'Enable', 'on');
publishWorkspace();
promptPoint();
while ~quitRequested
    pause(0.02);
    if quitRequested || pendingKey == "", continue; end
    key = pendingKey;
    pendingKey = "";
    if key == "retry"
        % 保留当前已知电机位置，不把当前位置错误地重新设为零。
        recalibration_points = zeros(0, 2);
        result = [];
        calibration_complete = false;
        movementEnabled = true;
        heldKeys = strings(0, 1);
        set(continueButton, 'Enable', 'on');
        set(dataTable, 'ColumnEditable', [false, true, true]);
        set(idInput, 'Enable', 'on');
        set(idButton, 'Enable', 'on');
        set(meshInput, 'Enable', 'on');
        delete(findall(fig, 'Tag', 'FittedOrigin'));
        updateTable();
        updatePlot();
        publishWorkspace();
        promptPoint();
        continue;
    end
    if calibration_complete, continue; end
    if key == "continue"
        if isRecalibration && size(recalibration_points, 1) ~= numel(reference_indices)
            showStatus(sprintf('Record all selected points: %d / %d recorded.', size(recalibration_points, 1), numel(reference_indices)));
            continue;
        elseif ~isRecalibration && size(recalibration_points, 1) < 3
            showStatus('At least 3 calibration points are required.');
            continue;
        end
        if ~isRecalibration
            calibration_complete = true;
            if ~publishWorkspace()
                calibration_complete = false;
                continue;
            end
            showStatus('Calibration complete. Points saved to MAT and workspace. Close the window to exit.');
            set(continueButton, 'Enable', 'off');
            set(dataTable, 'ColumnEditable', [false, false, false]);
            continue;
        end
        try
            % 检查仍以旧参考边长为容差基准，输出变换改为本次坐标到旧坐标。
            forwardFit = fit_calibration_rigid2d(referenceCalibration(reference_indices, :), recalibration_points);
            result = fit_calibration_rigid2d(recalibration_points, referenceCalibration(reference_indices, :));
            result.quality = check_calibration_rigid2d(referenceCalibration(reference_indices, :), recalibration_points, forwardFit, tolerance);
            result.transform_convention = 'old_xy = current_xy * rotation_matrix'' + new_origin_mm';
            result.origin_description = 'Current coordinate origin expressed in the old coordinate frame (mm)';
        catch exception
            result = struct('quality', struct('valid', false, 'reasons', string(exception.message)));
            publishWorkspace();
            showStatus(exception.message);
            continue;
        end
        if ~result.quality.valid
            publishWorkspace();
            showStatus('Rigid check FAILED. Correct the table or click Re-calibrate. Mesh-grid data is not valid.');
            fprintf('Re-calibration rejected:\n%s\n', strjoin(result.quality.reasons, newline));
            continue;
        end
        % 校验通过后先回到本次启动位置；不把圆柱安装偏移加到返回目标。
        busy = true;
        pendingKey = "";
        pendingTarget = [];
        heldKeys = strings(0, 1);
        set(continueButton, 'Enable', 'off');
        set(moveButton, 'Enable', 'off');
        set(retryButton, 'Enable', 'off');
        showStatus(sprintf('Re-calibration passed. Returning to the park position (%.6g, %.6g) mm. Please wait.', initialPositionMm));
        try
            returnSteps = -positionSteps;
            if any(returnSteps ~= 0)
                % 只有收到 DONE 后才更新已完成位置 (moveRobot updates it).
                [moveOk, moveMessage] = moveRobot(returnSteps);
                if quitRequested, return; end
                if ~moveOk || any(positionSteps ~= 0)
                    error('recalibration:Return', 'Return to the park position failed. %s', moveMessage);
                end
            end
        catch exception
            calibration_complete = false;
            publishWorkspace();
            failedScan = evalin('base', 'mesh_scan_config');
            failedScan.motion_valid = false;
            failedScan.return_to_initial_complete = false;
            assignin('base', 'mesh_scan_config', failedScan);
            rethrow(exception);
        end
        busy = false;
        if quitRequested || ~isgraphics(fig), return; end
        set(moveButton, 'Enable', 'on');
        set(retryButton, 'Enable', 'on');
        calibration_complete = true;
        scanFit = result;
        % 旧坐标 = (电机坐标 + 安装偏移) * R' + 原始 t。
        % 因此有效平移为 t + 偏移 * R'；逆变换得到的电机目标减去偏移。
        % 原始拟合与 RMS 保持不变，显示和移动共用这一组正反变换。
        scanFit.new_origin_mm = result.new_origin_mm + SCAN_OFFSET_CURRENT_MM * result.rotation_matrix';
        publishWorkspace();
        % 完成校准后冻结采点，切换到仅允许网格节点移动的页面。
        set(continueButton, 'Enable', 'off');
        set(dataTable, 'ColumnEditable', [false, false, false]);
        updatePlot();
        message = sprintf('Mesh start: P%d | Scan rotation (old grid -> motor): %.6f deg\nRMS error: %.6g mm. Opening the mesh page.', ...
            mesh_start_id, -result.rotation_angle_deg, result.rms_error_mm);
        if result.quality.two_point_only
            message = sprintf('No independent check point: translation and rotation only. RMS is a fitting residual.\n%s', message);
        end
        showStatus(message);
        fprintf('%s\nWorkspace: mesh_scan_config\n', message);
        fprintf('Scan mounting offset (device frame): X = %g mm, Y = %g mm.\n', SCAN_OFFSET_CURRENT_MM);
        if ~isempty(onRecalibrated)
            % 串口由本流程持有，大窗口关闭后才清理，交接时不重新连接。
            session.controller = sp;
            session.reference = referenceCalibration;
            session.fit = scanFit;
            session.start_id = mesh_start_id;
            session.initial_position_mm = initialPositionMm;
            session.position_steps = positionSteps;
            % Homing state and settings, so the next stages keep the limits.
            session.robot_state = robotState;
            session.robot_config = cfg;
            session.scan = evalin('base', 'mesh_scan_config');
            set(fig, 'Visible', 'off');
            onRecalibrated(session);
            quitRequested = true;
            continue;
        end
        meshState = movingdevice_mesh3_0(fig, sp, referenceCalibration, scanFit, mesh_start_id, initialPositionMm, positionSteps, robotState, cfg);
        positionSteps = meshState.position_steps;
        positionMm = initialPositionMm + positionSteps / STEP_PER_MM;
        % The mesh page moves the robot itself: take back its homing state.
        robotState = meshState.robot_state;
        robotState.total_steps = parkSteps + positionSteps;
        movement_history = [movement_history; meshState.movement_history]; %#ok<AGROW>
        data = evalin('base', 'recalibration');
        data.movement_history = movement_history;
        data.movement_history_old = movement_history * result.rotation_matrix' + result.new_origin_mm;
        data.mesh_scan = evalin('base', 'mesh_scan_config');
        assignin('base', 'recalibration', data);
        if meshState.retry
            pendingKey = "retry";
        else
            quitRequested = true;
        end
        continue;
    elseif any(key == ["return", "enter"])
        if isRecalibration && size(recalibration_points, 1) >= numel(reference_indices)
            promptPoint();
            continue;
        end
        recalibration_points(end + 1, :) = positionMm; %#ok<AGROW>
        updateTable();
        updatePlot();
        publishWorkspace();
        promptPoint();
        continue;
    elseif isRecalibration && size(recalibration_points, 1) >= numel(reference_indices)
        promptPoint();
        continue;
    end
    if key == "target"
        steps = pendingTarget - positionSteps;
        pendingTarget = [];
    else
    switch key
        case {"w", "uparrow"}, delta = [0, 1];
        case {"s", "downarrow"}, delta = [0, -1];
        case {"a", "leftarrow"}, delta = [-1, 0];
        case {"d", "rightarrow"}, delta = [1, 0];
        otherwise, continue;
    end
    distanceMm = 1;
    if any(key == ["uparrow", "downarrow", "leftarrow", "rightarrow"]), distanceMm = 5; end
    busy = true;
    showStatus(sprintf('Moving %.6g mm. Please wait.', distanceMm));
    steps = delta * round(distanceMm * STEP_PER_MM);
    end
    busy = true;
    set(moveButton, 'Enable', 'off');
    if all(steps == 0)
        busy = false;
        set(moveButton, 'Enable', 'on');
        showStatus('Already at the requested target.');
        continue;
    end
    requestedPosition = initialPositionMm + (positionSteps + steps) / STEP_PER_MM;
    set(targetMarker, 'XData', requestedPosition(1), 'YData', requestedPosition(2));
    showStatus(sprintf('Moving to (%.6g, %.6g) mm. Please wait.', requestedPosition(1), requestedPosition(2)));
    % robot_move clips the target to 0..cfg.limit_mm and sends "-dy,dx"
    % (界面 X 驱动 Arduino Y，界面 Y 驱动 Arduino X，第一个通道取负)。
    moveRobot(steps);
    if quitRequested, continue; end
    busy = false;
    if isgraphics(moveButton), set(moveButton, 'Enable', 'on'); end
    updatePlot();
    publishWorkspace();
    promptPoint();
end

    function selectReferences(varargin)
        if busy || ~isempty(recalibration_points), return; end
        value = strtrim(string(get(idInput, 'String')));
        ids = str2double(regexp(value, '[,\s]+', 'split'));
        if numel(ids) < 2 || ~isreal(ids) || any(~isfinite(ids)) || any(ids ~= fix(ids)) || ...
                any(ids < 1 | ids > size(referenceCalibration, 1)) || numel(unique(ids)) ~= numel(ids)
            showStatus('Enter at least 2 distinct valid point IDs separated by spaces or commas.');
            return;
        end
        selected = referenceCalibration(ids, :);
        if size(unique(selected, 'rows'), 1) ~= numel(ids)
            showStatus('Choose reference points at different coordinates.');
            return;
        end
        startID = str2double(get(meshInput, 'String'));
        if ~isreal(startID) || ~isfinite(startID) || startID ~= fix(startID) || ...
                startID < 1 || startID > size(referenceCalibration, 1)
            showStatus('Enter a valid mesh start point ID from the old reference table.');
            return;
        end
        mesh_start_id = startID;
        reference_indices = ids(:);
        set(retryButton, 'String', sprintf('Re-calibrate (%d points)', numel(ids)));
        set(oldSelection, 'XData', selected(:, 1), 'YData', selected(:, 2));
        set(idInput, 'Enable', 'off');
        set(idButton, 'Enable', 'off');
        set(meshInput, 'Enable', 'off');
        delete(findall(oldAxes, 'Tag', 'MeshStartMarker'));
        plot(oldAxes, referenceCalibration(startID, 1), referenceCalibration(startID, 2), ...
            'mp', 'MarkerSize', 15, 'LineWidth', 2, 'Tag', 'MeshStartMarker', 'HitTest', 'off');
        figure(fig);
        if confirmed
            publishWorkspace();
            promptPoint();
        else
            set(originButton, 'Enable', 'on');
            showStatus('Reference IDs selected. Click Start control to connect and home the robot.');
            if numel(ids) == 2
                showStatus('2 references selected. Transverse deformation cannot be checked. Click Start control.');
            end
        end
    end

    function confirmOrigin(varargin)
        if (isRecalibration && isempty(reference_indices)) || confirmed || quitRequested, return; end
        confirmed = true;
        busy = true;
        movementEnabled = true;
        heldKeys = strings(0, 1);
    end

    function keyPressed(~, event)
        keyName = lower(string(event.Key));
        if any(keyName == ["q", "escape"]), requestQuit(); return; end
        if ~movementEnabled || calibration_complete || (isRecalibration && isempty(reference_indices)), return; end
        if any(heldKeys == keyName), return; end
        heldKeys(end + 1, 1) = keyName;
        if confirmed && ~busy && pendingKey == "" && ...
                any(keyName == ["w", "s", "a", "d", "uparrow", "downarrow", "leftarrow", "rightarrow", "return", "enter"])
            pendingKey = keyName;
        end
    end

    function keyReleased(~, event)
        heldKeys(heldKeys == lower(string(event.Key))) = [];
    end

    function requestContinue(varargin)
        if ~confirmed || busy || calibration_complete || pendingKey ~= "", return; end
        pendingKey = "continue";
    end

    function requestRetry(varargin)
        if ~confirmed || busy || pendingKey ~= "", return; end
        pendingKey = "retry";
    end

    function targetClicked(~, ~)
        if ~strcmp(get(fig, 'SelectionType'), 'normal'), return; end
        point = get(newAxes, 'CurrentPoint');
        queueTarget(round(point(1, 1:2) / CLICK_GRID_MM) * CLICK_GRID_MM);
    end

    function targetEntered(~, ~)
        xy = [str2double(get(targetX, 'String')), str2double(get(targetY, 'String'))];
        queueTarget(xy);
    end

    function queueTarget(xy)
        if ~confirmed || busy || calibration_complete || quitRequested || pendingKey ~= "", return; end
        if isRecalibration && size(recalibration_points, 1) >= numel(reference_indices)
            promptPoint(); return;
        end
        if ~isreal(xy) || any(~isfinite(xy))
            showStatus('Enter finite numeric X and Y coordinates in mm.'); return;
        end
        % No range check here: robot_move clips the target to 0..cfg.limit_mm.
        targetSteps = round((xy - initialPositionMm) * STEP_PER_MM);
        if any(abs(targetSteps - positionSteps) > double(intmax('int32')))
            showStatus('Target displacement exceeds the controller range.'); return;
        end
        pendingTarget = targetSteps;
        pendingKey = "target";
        busy = true;
        set(moveButton, 'Enable', 'off');
    end

    function requestQuit(varargin)
        quitRequested = true;
        pendingKey = "";
        closeFigure(fig);
    end

    function selectTable(~, ~)
        movementEnabled = false;
        heldKeys = strings(0, 1);
        if ~busy, pendingKey = ""; end
        if ~calibration_complete
            showStatus('Table selected: movement paused. Click Resume movement when finished.');
        end
    end

    function focusPlot(~, ~)
        if quitRequested || calibration_complete || ~isgraphics(resumeButton), return; end
        % 将键盘焦点从表格移到具有按键回调的控件，不能只抬起窗口。
        movementEnabled = false;
        uicontrol(resumeButton);
        movementEnabled = true;
        heldKeys = strings(0, 1);
        if isRecalibration && isempty(reference_indices)
            showStatus('Select at least 2 reference point IDs first.');
        elseif ~confirmed
            showStatus('Click Start control to connect and home the robot.');
        elseif ~busy
            promptPoint();
        end
    end

    function windowClicked(~, ~)
        % 表格、编号输入框和按钮保留自身行为；坐标图、文字和空白区恢复移动。
        target = hittest(fig);
        if isequal(target, newAxes) || isequal(ancestor(target, 'axes'), newAxes)
            return;
        end
        if isgraphics(target, 'uitable') || ~isempty(ancestor(target, 'uitable'))
            return;
        end
        if isgraphics(target, 'uicontrol') && ~strcmp(get(target, 'Style'), 'text')
            if strcmp(get(target, 'Style'), 'edit')
                movementEnabled = false;
                heldKeys = strings(0, 1);
            end
            return;
        end
        focusPlot([], []);
    end

    function editPoint(~, event)
        value = event.NewData;
        if busy || calibration_complete || ~isempty(event.Error) || ~isnumeric(value) || ...
                ~isscalar(value) || ~isreal(value) || ~isfinite(value) || event.Indices(2) < 2
            updateTable();
            return;
        end
        recalibration_points(event.Indices(1), event.Indices(2) - 1) = value;
        result = [];
        updatePlot();
        publishWorkspace();
    end

    function promptPoint()
        count = size(recalibration_points, 1);
        if isRecalibration && count < numel(reference_indices)
            id = reference_indices(count + 1);
            message = sprintf('Re-calibration %d / %d: locate reference P%d (old X = %.6g, Y = %.6g mm). Press Enter to record.', ...
                count + 1, numel(reference_indices), id, referenceCalibration(id, 1), referenceCalibration(id, 2));
        elseif isRecalibration
            message = sprintf('%d / %d corresponding points recorded. Review the table, then click Continue to calculate.', count, numel(reference_indices));
        else
            message = sprintf('Please set calibration point %d. Enter: record. Continue: finish (minimum 3 points).', count + 1);
        end
        if ~isRecalibration, fprintf('%s\n', message); end
        if ~isempty(statusNote)
            % Keep the last limit / recovery note visible above the prompt.
            message = sprintf('%s\n%s', statusNote, message);
            statusNote = '';
        end
        showStatus(message);
    end

    function showStatus(message)
        if isgraphics(statusLabel)
            set(statusLabel, 'String', sprintf('%s\nCurrent position: X = %.6g mm, Y = %.6g mm', message, positionMm(1), positionMm(2)));
        end
    end

    function robotLog(message)
        % Progress messages of robot_home / robot_move (window + console).
        % Limit notes are kept and shown with the next prompt.
        message = char(message);
        fprintf('%s\n', message);
        if startsWith(message, 'Limit:') || startsWith(message, 'The Arduino rejected')
            statusNote = strtrim(sprintf('%s\n%s', statusNote, message));
        elseif strcmp(message, 'Nothing to move.')
            statusNote = 'At the travel limit: nothing to move.';
        end
        showStatus(message);
        drawnow limitrate;
    end

    function [ok, message] = moveRobot(steps)
        % Relative move with clipping (robot_move). If the position is lost
        % (timeout, sensor hard limit, unexpected reply), offer to home
        % again: coordinates are absolute, so recorded points stay valid.
        [robotState, ok, message] = robot_move(sp, robotState, steps, cfg, @robotLog);
        if ~ok && ~all(robotState.homed)
            ok = recoverPosition(message);
        end
        positionSteps = robotState.total_steps - parkSteps;
        positionMm = initialPositionMm + positionSteps / STEP_PER_MM;
        movement_history(end + 1, :) = positionMm;
    end

    function ok = recoverPosition(reason)
        ok = false;
        showStatus(sprintf('Robot position lost: %s', reason));
        choice = questdlg(sprintf(['Robot position lost:\n%s\n\nHome again now? Coordinates are absolute ' ...
            '(0 = sensors), so the points already recorded stay valid. The robot returns to the park position.'], reason), ...
            'Position lost', 'Home again', 'Quit', 'Home again');
        if ~strcmp(choice, 'Home again')
            requestQuit();
            return;
        end
        [robotState, ok, homingMessage] = robot_home(sp, robotState, cfg, @robotLog);
        if ~ok
            uiwait(errordlg(sprintf('Homing failed:\n%s', homingMessage), 'Homing failed', 'modal'));
            requestQuit();
            return;
        end
        statusNote = 'Position recovered: homed again and back at the park position.';
    end

    function updateTable()
        set(dataTable, 'Data', [pointIDs(), recalibration_points]);
    end

    function updatePlot()
        if ~isgraphics(newAxes), return; end
        set(trail, 'XData', movement_history(:, 1), 'YData', movement_history(:, 2));
        set(currentMarker, 'XData', positionMm(1), 'YData', positionMm(2));
        set(newMarkers, 'XData', recalibration_points(:, 1), 'YData', recalibration_points(:, 2));
        outline = calibration_outline(recalibration_points);
        set(outlineLine, 'XData', outline(:, 1), 'YData', outline(:, 2));
        delete(findall(newAxes, 'Tag', 'CalibrationPointLabel'));
        labelPoints(newAxes, recalibration_points, pointIDs());
        points = [movement_history; recalibration_points; initialPositionMm];
        lowerBound = min(points, [], 1) - 2;
        upperBound = max(points, [], 1) + 2;
        X_RANGE_MM = [min(X_RANGE_MM(1), lowerBound(1)), max(X_RANGE_MM(2), upperBound(1))];
        Y_RANGE_MM = [min(Y_RANGE_MM(1), lowerBound(2)), max(Y_RANGE_MM(2), upperBound(2))];
        xlim(newAxes, X_RANGE_MM);
        ylim(newAxes, Y_RANGE_MM);
    end

    function ids = pointIDs()
        if isRecalibration
            ids = reference_indices(1:size(recalibration_points, 1));
        else
            ids = (1:size(recalibration_points, 1))';
        end
    end

    function saved = publishWorkspace()
            saved = true;
            % 诊断和最终坐标分开发布；未通过检查时清空 mesh-grid 数据，防止沿用旧结果。
            data.reference_calibration = referenceCalibration;
            data.reference_indices = reference_indices;
            data.recalibration_points = recalibration_points;
            data.movement_history = movement_history;
            data.source_file = sourceFile;
            data.initial_position_mm = initialPositionMm;
            % Coordinates are absolute mm from the homing sensors.
            data.coordinate_frame = 'homed: 0 = KTP-15-L sensors, 0..limit_mm';
            data.robot_homed = robotState.homed;
            data.limit_mm = cfg.limit_mm;
            data.calibration_complete = calibration_complete;
            data.result = result;
            data.valid = calibration_complete;
            data.rms_error_mm = [];
            data.has_independent_check_point = false;
            data.tolerance = tolerance;
            data.calibration = zeros(0, 2);
            if calibration_complete && isRecalibration
                data.rms_error_mm = result.rms_error_mm;
                data.has_independent_check_point = ~result.quality.two_point_only;
                % 输出所有本次采点转换到旧坐标系的坐标，行顺序对应 reference_indices。
                data.calibration = recalibration_points * result.rotation_matrix' + result.new_origin_mm;
                data.movement_history_old = movement_history * result.rotation_matrix' + result.new_origin_mm;
                data.transform_convention = result.transform_convention;
                data.rotation_angle_deg = result.rotation_angle_deg;
                data.new_origin_mm = result.new_origin_mm;
            end
            if isRecalibration
                scan.valid = calibration_complete;
                scan.mesh_ready = false;
                scan.rms_error_mm = data.rms_error_mm;
                scan.has_independent_check_point = data.has_independent_check_point;
                scan.start_point_id = mesh_start_id;
                scan.requires_start_positioning = true;
                scan.start_old_xy = [];
                scan.start_current_xy = [];
                scan.start_current_is_measured = false;
                scan.rotation_angle_deg = [];
                scan.rotation_matrix = [];
                if ~isempty(mesh_start_id)
                    scan.start_old_xy = referenceCalibration(mesh_start_id, :);
                end
                if calibration_complete
                    scan.return_to_initial_complete = true;
                    scan.current_position_mm = positionMm;
                    scan.mounting_offset_current_mm = SCAN_OFFSET_CURRENT_MM;
                    scan.calibration_current_to_old_translation_mm = result.new_origin_mm;
                    scan.current_to_old_translation_mm = scanFit.new_origin_mm;
                    scan.current_to_old_rotation_matrix = result.rotation_matrix;
                    scan.start_target_current_xy = (scan.start_old_xy - scanFit.new_origin_mm) * result.rotation_matrix;
                    % 扫描使用旧网格到电机坐标的逆向旋转，与诊断变换方向区分。
                    scan.rotation_angle_deg = -result.rotation_angle_deg;
                    scan.rotation_matrix = result.rotation_matrix';
                    scan.rms_error_mm = result.rms_error_mm;
                    row = find(reference_indices == mesh_start_id, 1);
                    if ~isempty(row)
                        scan.start_current_xy = recalibration_points(row, :);
                        scan.start_current_is_measured = true;
                    else
                        scan.start_current_xy = (scan.start_old_xy - result.new_origin_mm) * result.rotation_matrix;
                    end
                    scan.position_formula = 'current_xy = (old_xy - current_to_old_translation_mm) * current_to_old_rotation_matrix';
                end
                data.mesh_scan = scan;
                assignin('base', 'mesh_scan_config', scan);
                assignin('base', 'recalibration', data);
                % 未完成、拒绝或重试时清空独立结果，避免误用上次的 RMS。
                assignin('base', 'recalibration_rms_mm', data.rms_error_mm);
                assignin('base', 'mesh_grid_points', zeros(0, 2));
                if isgraphics(workspaceLabel), set(workspaceLabel, 'String', 'Workspace: mesh_scan_config, recalibration_rms_mm (mm; empty until accepted)'); end
            else
                data.calibration = recalibration_points;
                assignin('base', 'calibration', recalibration_points);
                assignin('base', 'calibration_session', data);
                if confirmed
                    try
                        save(calibrationFile, '-struct', 'data');
                        if isgraphics(workspaceLabel), set(workspaceLabel, 'String', ['Saved: ' calibrationFile]); end
                    catch exception
                        saved = false;
                        showStatus(['Save failed: ' exception.message]);
                    end
                end
            end
    end

end

function configureAxes(ax, titleText)
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
set(ax, 'XAxisLocation', 'origin', 'YAxisLocation', 'origin');
xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)'); title(ax, titleText);
end

function labelPoints(ax, points, ids)
for index = 1:size(points, 1)
    text(ax, points(index, 1), points(index, 2), sprintf(' P%d (%.6g, %.6g)', ids(index), points(index, 1), points(index, 2)), ...
        'Tag', 'CalibrationPointLabel', 'HitTest', 'off', 'VerticalAlignment', 'bottom');
end
end

function closeFigure(fig)
if isgraphics(fig), delete(fig); end
end

function sp = openController(cfg)
% Opens cfg.port (robot_open) and checks that firmware V2 (homing and
% limits) is loaded.
[sp, identity] = robot_open(cfg);
if ~startsWith(identity, "MOVINGDEVICE_V2")
    robot_close(sp);
    error('movingdevice:Firmware', ...
        'Controller on %s replied "%s" to ID?. Firmware MOVINGDEVICE_V2 (homing) is required.', ...
        cfg.port, identity);
end
end







function [points, sourceFile, cancelled] = chooseCalibrationData()
% 先询问是否导入，再通过文件选择器读取；旧文件始终只读。
points = zeros(0, 2);
sourceFile = '';
cancelled = false;
choice = questdlg('Do you have existing calibration data?', ...
    'Calibration Data', 'Load existing', 'Start new', 'Cancel', 'Start new');
if isempty(choice) || strcmp(choice, 'Cancel')
    cancelled = true;
    return;
end
if strcmp(choice, 'Start new')
    return;
end
while true
    [fileName, directory] = uigetfile('*.mat', 'Select calibration data');
    if isequal(fileName, 0)
        cancelled = true;
        return;
    end
    selectedFile = fullfile(directory, fileName);
    try
        data = load(selectedFile);
        if isfield(data, 'calibration')
            candidate = data.calibration;
        elseif isfield(data, 'position_calibration')
            candidate = data.position_calibration;
        else
            error('movingdevice1_5:MissingData', ...
                'Select a MAT file containing calibration or position_calibration.');
        end
        if ~isnumeric(candidate) || ~isreal(candidate) || ~ismatrix(candidate) || ...
                size(candidate, 2) ~= 2 || size(candidate, 1) < 3 || any(~isfinite(candidate(:)))
            error('movingdevice1_5:InvalidData', ...
                'Re-calibration requires at least 3 finite X/Y reference points in mm (N-by-2).');
        end
        points = double(candidate);
        sourceFile = selectedFile;
        fprintf('Loaded %d calibration points from %s. Click Start control to home the robot next.\n', ...
            size(points, 1), sourceFile);
        return;
    catch exception
        uiwait(errordlg(exception.message, 'Cannot Load Calibration', 'modal'));
    end
end
end
