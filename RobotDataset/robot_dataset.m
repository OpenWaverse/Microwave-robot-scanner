% ROBOT_DATASET  Moves the robot over a mesh (square grid or triangular) inside the
% calibrated geometry and, at every mesh node, measures the full antenna S-matrix with the VNA
% and the two Mini-Circuits SP8T switches (same hardware code as
% SimpleMotorJog/simple_measure_S.m). Every measurement is appended to one
% HDF5 (.h5) file in the "data" folder next to this script.
%
% Edit the SETTINGS block and run the script.
%
% How it works:
%   1. The VNA and the switches are connected first, so a wiring problem
%      shows up before the (long) robot calibration.
%   2. The usual calibration window opens (movingdevice3_0, unchanged):
%        - answer "Load existing" and pick the reference .mat of the geometry
%        - write the reference IDs and the mesh start point ID (one node of the
%          square grid falls on it; the triangular mesh does not use it)
%        - "Start control": homing with the distance sensors, then park
%        - move to each reference point, Enter to record, then Continue
%   3. When the calibration passes, the DATASET window opens:
%        - Generate mesh      : "Square grid" (spacing X, Y in mm, as in the
%                               calibration tools; nodes closer than the wall
%                               margin to the wall are removed) or "Triangular" (generateMesh
%                               inside the outline shrunk by the wall margin;
%                               Hmax (mm) = max triangle side = density).
%        - Measure background : one S-matrix at the current robot position
%                               (take the target out of the tank first!).
%                               The first background opens a new .h5 file.
%        - Start dataset      : shows the trajectory from the current robot
%                               position in a new window. With the triangular
%                               mesh the order can be tsp, greedy or none.
%                               "Accept trajectory": the robot visits every
%                               node, waits settleTime, measures and saves to
%                               the same .h5 file. "Cancel": nothing is done.
%                               Needs a background measured before it.
%        - Stop               : stops after the current node. "Start dataset"
%                               again continues from the next node (the path
%                               that is left is shown first).
%        - New dataset        : closes the current .h5 (finished or not); the
%                               next background opens a new one.
%        - VNA and ECal       : points, start and stop frequency + Apply
%                               (only between datasets: a .h5 has one
%                               frequency axis; Apply after New dataset).
%                               "ECal every N measurements" on/off: read
%                               before every measurement, so it can be
%                               changed while the dataset is running.
%        - Plot               : the last measurement as S, or as Delta S = S
%                               minus the first background of the dataset,
%                               at f (GHz); diagonal blank or not; colorbar
%                               auto or manual (min/max dB). Always usable,
%                               also while measuring and during the ECal.
%        - Move robot by clicking the map (toggle above the map): when ON, a
%                               click on the map moves the robot so that the
%                               TARGET centre goes to that point (asks first;
%                               only when the window is idle).
%      One dataset = one .h5 = background + one pass over the mesh. When a
%      dataset is complete the file is closed automatically. More datasets
%      without closing the window or calibrating again:
%      (Generate mesh) -> Measure background -> Start dataset, and repeat.
%      Close the window to finish (VNA output OFF, switches disconnected).
%
% Switch mapping (same as simple_measure_S):
%   - Switch A goes to VNA port 1, switch B goes to VNA port 2.
%   - SW_A.antennas / SW_B.antennas: antenna number on switch port 1, 2, 3...
%     (0 = nothing connected). Every antenna on A is measured against every
%     antenna on B. Pairs on the SAME switch are not measured -> NaN.
%
% ECal (Keysight N7551A on port calPort of both switches):
%   calEvery = N -> ECal before the first measurement and then again after
%   every N measurements (background and dataset measurements both count).
%   calEvery = 1 -> ECal before every measurement. calEvery = 0 -> never.
%   This is only the value when the window opens: it can be changed there.
%
% HDF5 file (sizes as MATLAB shows them; Python/h5py shows the dimensions
% reversed, e.g. /dataset/S_real is (nMeas, numPoints, N, N) there):
%   /freq                        numPoints x 1   (Hz)
%   /background/S_real, S_imag   N x N x numPoints x nBackground
%   /background/time             1 x nBackground (POSIX time, s)
%   /background/ecal             1 x nBackground (1 = ECal right before)
%   /background/calEvery         1 x nBackground (ECal setting at that moment, 0 = off)
%   /background/pos_device_mm    2 x nBackground (robot x,y, 0 = sensors)
%   /dataset/S_real, S_imag      N x N x numPoints x nMeas
%   /dataset/background          1 x nMeas  (background used: index into /background,
%                                            the last one measured before Start)
%   /dataset/node                1 x nMeas  (column of /mesh/points_old_xy)
%   /dataset/pos_old_xy          2 x nMeas  (mm, geometry / reference frame)
%   /dataset/pos_device_mm       2 x nMeas  (mm, robot frame, 0 = sensors)
%   /dataset/time, /dataset/ecal 1 x nMeas
%   /dataset/calEvery            1 x nMeas  (ECal setting at that moment, 0 = off)
%   /mesh/points_old_xy          2 x nNodes (in measuring order)
%   /mesh/points_device_xy       2 x nNodes
%   /mesh/triangles              3 x nTriangles (columns of /mesh/points_old_xy;
%                                               triangular mesh only)
%   /mesh/boundary_old_xy        2 x nBoundary (outline; triangular: shrunk by the margin)
%   attributes of "/mesh"        type, its parameters, path algorithm/length/start
%   attributes of "/"            VNA settings, switch mapping, calibration
%   S(i,j,f): i = receiving antenna, j = transmitting antenna.
%
% Needs the Partial Differential Equation Toolbox (only for the triangular mesh:
% generateMesh) and the project folder (one level up) on the path: movingdevice3_0, robot_*.m,
% robot_config.m (COM port, limits, travel speed) ...

clear; clc; close all;

%% ======================= SETTINGS =======================
% --- VNA (same meaning as in simple_measure_S)
power_dBm   = 0;              % VNA output power
numPoints   = 11;            % frequency points
freqStart   = 0.5e9;          % Hz
freqStop    = 1.5e9;          % Hz
IFBW        = 1000;            % Hz
numAntennas = 12;             % size of the S matrix
visaAddress = "TCPIP0::localhost::hislip0::INSTR";
% PXI0::CHASSIS1::SLOT1::INDEX0::INSTR
% PXI0::6FE22A61C3D36BF3::INSTR
% PXI10::78C7FB29B458BE20::INSTR
% TCPIP0::localhost::hislip::INSTR

% --- Switches: antenna number on each switch port (index = port, 0 = empty)
SW_A.serial   = '12410080206';      % -> VNA port 1
SW_A.antennas = [1 3 5 7 9 11];     % switch ports 1..6
SW_B.serial   = '12410080235';      % -> VNA port 2
SW_B.antennas = [2 4 6 8 10 12];    % switch ports 1..6
switchWait    = 0.02;               % s, settle time after switching

% --- ECal (connected to port calPort of both switches)
calPort  = 7;                 % switch port (A and B) where the ECal is connected
calEvery = 1;                 % ECal after every calEvery measurements (0 = never)

% --- Mesh and robot
% Distance from the calibration pointer to the centre of the target, in the
% robot axes [x y] (mm): target centre = pointer position + targetOffset_mm.
% The mesh nodes are where the TARGET goes; the robot is moved so that the
% target (not the pointer) lands on each node. [0 0] = they coincide.
% (This replaces scan_offset_mm of robot_config.m for this script.)
targetOffset_mm  = [0 0];

% Mesh type selected when the window opens: 'square' or 'triangular'
meshType = 'triangular';

% Square grid. One node falls on the mesh start point of the calibration window.
meshSpacing      = [5 5];     % default [x y] spacing in mm (editable in the window)
useBoundaryNodes = false;     % true = also measure the nodes on the outline (wall!)

% Triangular mesh (generateMesh, PDE Toolbox). The nodes are the measuring
% points. The geometry is the calibrated outline shrunk by wallMargin, so
% that no node is closer than wallMargin to the wall.
meshHmax      = 10;           % default max triangle side in mm (= density; editable in the window)
wallMargin    = 10;           % default min distance node - wall in mm, square grid AND
                              % triangular mesh (editable in the window)
meshHmin      = [];           % min triangle side in mm ([] = generateMesh default)
meshHgrad     = 1.5;          % size growth between neighbour triangles (1 < Hgrad < 2)
% Order of the triangular mesh selected at first in the trajectory window (robot moves x and y together, so the move time is
% max(|dx|,|dy|): the path is optimised for that distance):
%   'tsp'    = nearest neighbour + 2-opt improvement (shortest, recommended)
%   'greedy' = nearest neighbour only
%   'none'   = order given by generateMesh (for comparison)
pathAlgorithm = 'tsp';
settleTime    = 1;            % s, wait after each move before measuring
parkAtEnd        = true;      % go back to the park position when all nodes are done

% --- Saving and plot
saveName = 'dataset';         % file: data/<saveName>_<date_time>.h5 (never overwritten)
plotFreq = 1.0e9;             % default frequency of the |S| matrix shown in the window (Hz, editable there)
% (power, IFBW and antennas are fixed here; points, start and stop frequency
%  and the ECal setting above are only the defaults of the window)
%% ========================================================

%% Paths
here = fileparts(mfilename('fullpath'));
projectFolder = fileparts(here);      % MicrowaveImaging_Project_... folder
addpath(projectFolder);               % movingdevice3_0, robot_*.m, mesh functions

%% Check the switch mapping (same checks as simple_measure_S)
allAnt = [SW_A.antennas(SW_A.antennas > 0), SW_B.antennas(SW_B.antennas > 0)];
if numel(unique(allAnt)) ~= numel(allAnt)
    error('An antenna number is assigned to more than one switch port.');
end
if any(allAnt < 1 | allAnt > numAntennas)
    error('Antenna numbers must be between 1 and numAntennas (%d).', numAntennas);
end
if numel(SW_A.antennas) > 8 || numel(SW_B.antennas) > 8
    error('SP8T switches have at most 8 ports.');
end
if calEvery > 0 && (any(find(SW_A.antennas > 0) == calPort) || any(find(SW_B.antennas > 0) == calPort))
    error('Switch port %d is used by the ECal: no antenna can be assigned to it.', calPort);
end
if ~any(strcmp(meshType, {'square', 'triangular'}))
    error('meshType must be ''square'' or ''triangular''.');
end
if ~any(strcmp(pathAlgorithm, {'tsp', 'greedy', 'none'}))
    error('pathAlgorithm must be ''tsp'', ''greedy'' or ''none''.');
end

%% All settings in one struct, passed to the dataset window
P = struct();
P.power_dBm = power_dBm;   P.numPoints = numPoints;
P.freqStart = freqStart;   P.freqStop  = freqStop;
P.IFBW      = IFBW;        P.numAntennas = numAntennas;
P.visaAddress = visaAddress;
P.SW_A = SW_A;             P.SW_B = SW_B;
P.portsA = find(SW_A.antennas > 0);   % used ports on switch A
P.portsB = find(SW_B.antennas > 0);   % used ports on switch B
P.switchWait = switchWait;
P.calPort = calPort;       P.calEvery = calEvery;
% ECal can be switched on in the window only if no antenna uses calPort
P.calPortFree = ~any(find(SW_A.antennas > 0) == calPort) && ~any(find(SW_B.antennas > 0) == calPort);
P.targetOffset_mm = targetOffset_mm;
P.meshType = meshType;
P.meshSpacing = meshSpacing; P.useBoundaryNodes = useBoundaryNodes;
P.meshHmax = meshHmax;     P.wallMargin = wallMargin;
P.meshHmin = meshHmin;     P.meshHgrad = meshHgrad;
P.pathAlgorithm = pathAlgorithm;
P.settleTime = settleTime; P.parkAtEnd = parkAtEnd;
P.saveName = saveName;     P.saveFolder = fullfile(here, 'data');
P.plotFreq = plotFreq;
P.freq = linspace(freqStart, freqStop, numPoints).';

fprintf('Mapping:\n');
for p = P.portsA, fprintf('  Antenna %2d -> switch A port %d (VNA port 1)\n', SW_A.antennas(p), p); end
for p = P.portsB, fprintf('  Antenna %2d -> switch B port %d (VNA port 2)\n', SW_B.antennas(p), p); end

%% Connect switches and VNA
NET.addAssembly(fullfile(projectFolder, 'mcl_SolidStateSwitch_NET45.dll'));
P.swA = mcl_SolidStateSwitch_NET45.USB_Digital_Switch;
P.swB = mcl_SolidStateSwitch_NET45.USB_Digital_Switch;
P.swA.Connect(SW_A.serial);
P.swB.Connect(SW_B.serial);

P.vna = visadev(visaAddress);
P.vna.Timeout = 120;
P.vna.ByteOrder = "little-endian";    % matches FORM:BORD SWAP
configureTerminator(P.vna, "LF");
fprintf('VNA: %s\n', strtrim(writeread(P.vna, "*IDN?")));
setupVNA(P.vna, power_dBm, numPoints, freqStart, freqStop, IFBW);

%% Robot calibration window -> dataset window (runDataset, below)
% movingdevice3_0 calls runDataset only after a re-calibration passes
% ("Load existing" a reference .mat). It keeps the robot serial port open
% while runDataset runs and closes it afterwards.
try
    movingdevice3_0(@(session) runDataset(session, P));
catch err
    fprintf(2, 'Stopped: %s\n', err.message);
end

%% Clean up
try, writeline(P.vna, "OUTP:STAT OFF"); catch, end
try, P.swA.Disconnect(); catch, end
try, P.swB.Disconnect(); catch, end
P.vna = []; clear P
fprintf('Done.\n');


%% ===================== LOCAL FUNCTIONS =====================

function runDataset(session, P)
% Dataset window. Called by movingdevice3_0 once the re-calibration passed.
%   session.controller   : robot serial port (robot already homed)
%   session.robot_state  : robot position, absolute steps from the sensors
%   session.robot_config : robot_config() (step_per_mm, limit_mm, park_mm)
%   session.reference    : outline of the geometry, old (reference) frame, mm
%   session.fit          : rotation + translation, device frame -> old frame
%   session.start_id     : mesh start point (one node of the square grid is there)
sp    = session.controller;
cfg   = session.robot_config;
rob   = session.robot_state;
ref   = session.reference;

% Calibration transform measured with the POINTER (rows [x y], mm):
%   old_pointer = device * R' + tPointer
% movingdevice3_0 already added robot_config scan_offset_mm to the
% translation: remove it, then add targetOffset_mm from the SETTINGS, so
% "old" below is the position of the TARGET centre:
%   old_target = (device + targetOffset_mm) * R' + tPointer
R = session.fit.rotation_matrix;
tPointer = session.fit.new_origin_mm - cfg.scan_offset_mm * R';
fit = session.fit;
fit.new_origin_mm = tPointer + P.targetOffset_mm * R';

% Coordinate conversions (rows [x y], mm):
%   old    = geometry / reference frame (the frame of the calibration .mat),
%            position of the target centre
%   device = robot frame, 0 = distance sensors (what robot_move_to uses)
toOld    = @(dev) dev * fit.rotation_matrix' + fit.new_origin_mm;
toDevice = @(old) (old - fit.new_origin_mm) * fit.rotation_matrix;

% State of the window (kept for all the datasets)
rawMesh = [];       % mesh of "Generate mesh": .type, .old, .device, .triangles, .boundary ...
mesh = [];          % the same mesh with the nodes in the accepted measuring order
measSinceCal = Inf; % Inf -> ECal before the very first measurement
robotOk = true;     % false if the robot position was lost

% State of the CURRENT dataset. One dataset = one .h5 file = its
% background(s) + one pass over all the nodes. It is reset (next background
% opens a new .h5) when the dataset is complete or with "New dataset".
fileName = '';      % .h5 file of this dataset, created at its first background
nBg = 0;            % backgrounds saved in this file
datasetBg = 0;      % background used by the dataset (last one before Start)
started = false;    % true once Start dataset was pressed for this file
nextNode = 1;       % next node to measure

%% ---- Window: mesh on the left; last measurement and controls on the right
fig = figure('Name', 'Robot dataset', 'NumberTitle', 'off', 'Color', 'w', ...
    'MenuBar', 'none', 'Units', 'normalized', 'OuterPosition', [0.04 0.06 0.92 0.90]);
setappdata(fig, 'action', '');
% Buttons only write the requested action; the loop below executes it.
act = @(name) @(~, ~) setappdata(fig, 'action', name);

ax = axes(fig, 'Position', [0.055 0.21 0.55 0.75], 'FontSize', 11);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
xlabel(ax, 'X (mm, geometry frame)'); ylabel(ax, 'Y (mm, geometry frame)');
hOut   = plot(ax, ref([1:end 1], 1), ref([1:end 1], 2), '-', 'Color', [0 0.5 0.25], 'LineWidth', 2);
hMesh  = plot(ax, NaN, NaN, '-', 'Color', [0.70 0.77 0.92]);
hPath  = plot(ax, NaN, NaN, '-', 'Color', [0.30 0.45 0.80], 'LineWidth', 1.2);
hNodes = plot(ax, NaN, NaN, 'o', 'Color', [0.5 0.5 0.5], 'MarkerFaceColor', [0.85 0.85 0.85]);
hDone  = plot(ax, NaN, NaN, 'o', 'Color', [0 0.5 0], 'MarkerFaceColor', [0.2 0.8 0.2]);
hNow   = plot(ax, NaN, NaN, 'rx', 'MarkerSize', 16, 'LineWidth', 2.5);
legend(ax, [hOut hMesh hNodes hPath hDone hNow], ...
    {'Outline', 'Mesh', 'To measure', 'Accepted path', 'Measured', 'Robot'}, ...
    'Location', 'southoutside', 'NumColumns', 3, 'AutoUpdate', 'off', 'FontSize', 10);

hGoto  = plot(ax, NaN, NaN, '+', 'Color', [0.8 0 0.8], 'MarkerSize', 14, 'LineWidth', 2);
% Clicks on the map go to the axes (the lines do not catch them)
set([hOut hMesh hPath hNodes hDone hNow hGoto], 'PickableParts', 'none');
tglMove = uicontrol(fig, 'Style', 'togglebutton', 'Units', 'normalized', 'Position', [0.055 0.965 0.27 0.03], ...
    'String', 'Move robot by clicking the map: OFF', 'FontSize', 10);
set(tglMove, 'Callback', @(h, ~) showMoveToggle(h));

axS = axes(fig, 'Position', [0.69 0.725 0.24 0.235]);
title(axS, 'Last measurement');
setappdata(fig, 'lastS', []);      % last S-matrix shown (.S, .label, .freq)
setappdata(fig, 'bgRef', []);      % first background of the current dataset

panel = @(name, pos) uipanel(fig, 'Title', name, 'FontSize', 11, 'FontWeight', 'bold', ...
    'BackgroundColor', 'w', 'Position', pos);
button = @(parent, label, pos, name) uicontrol(parent, 'Style', 'pushbutton', 'Units', 'normalized', ...
    'Position', pos, 'String', label, 'FontSize', 12, 'Callback', act(name));
label = @(parent, txt, pos) uicontrol(parent, 'Style', 'text', 'Units', 'normalized', 'Position', pos, ...
    'String', txt, 'FontSize', 10, 'BackgroundColor', 'w', 'HorizontalAlignment', 'left');
field = @(parent, value, pos) uicontrol(parent, 'Style', 'edit', 'Units', 'normalized', 'Position', pos, ...
    'String', num2str(value), 'FontSize', 11);

% Plot of the last measurement: S, or Delta S = S minus the first background
% of the dataset, at the chosen frequency; diagonal (Sii) blank or not;
% colorbar automatic or manual (dB). Always usable: it only redraws the
% last saved measurement (also while measuring or during the ECal).
pPlot = panel('Plot', [0.64 0.575 0.345 0.10]);
pc.pop = uicontrol(pPlot, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.02 0.55 0.58 0.38], ...
    'String', {'S of the measurement', 'Delta S = S - first background of the dataset'}, 'FontSize', 10);
label(pPlot, 'f (GHz)', [0.63 0.56 0.15 0.30]);
pc.f = field(pPlot, P.plotFreq / 1e9, [0.80 0.53 0.18 0.40]);
pc.diag = uicontrol(pPlot, 'Style', 'checkbox', 'Units', 'normalized', 'Position', [0.02 0.06 0.27 0.40], ...
    'String', 'Diagonal = NaN', 'FontSize', 10, 'BackgroundColor', 'w', 'Value', 0);
pc.auto = uicontrol(pPlot, 'Style', 'checkbox', 'Units', 'normalized', 'Position', [0.30 0.06 0.25 0.40], ...
    'String', 'Auto colorbar', 'FontSize', 10, 'BackgroundColor', 'w', 'Value', 1);
label(pPlot, 'min', [0.56 0.10 0.07 0.30]);
pc.cmin = field(pPlot, '', [0.63 0.05 0.13 0.40]);
label(pPlot, 'max', [0.78 0.10 0.07 0.30]);
pc.cmax = field(pPlot, '', [0.85 0.05 0.13 0.40]);
set([pc.cmin pc.cmax], 'Enable', 'off', 'TooltipString', 'Colorbar limits in dB (Auto colorbar off)');
set([pc.pop pc.f pc.diag pc.auto pc.cmin pc.cmax], 'Callback', ...
    @(~, ~) plotControlsChanged(fig, axS, pc, P.numAntennas));

% VNA sweep (only between datasets: the .h5 has a fixed frequency axis) and
% ECal (read before every measurement: it can be changed while measuring)
pVna = panel('VNA and ECal', [0.64 0.445 0.345 0.125]);
label(pVna, 'Points',      [0.02 0.58 0.11 0.28]);
fldNp = field(pVna, P.numPoints,       [0.13 0.55 0.10 0.36]);
label(pVna, 'Start (GHz)', [0.25 0.58 0.15 0.28]);
fldF1 = field(pVna, P.freqStart / 1e9, [0.40 0.55 0.10 0.36]);
label(pVna, 'Stop (GHz)',  [0.52 0.58 0.14 0.28]);
fldF2 = field(pVna, P.freqStop / 1e9,  [0.66 0.55 0.10 0.36]);
btnVna = button(pVna, 'Apply', [0.79 0.53 0.19 0.40], 'vna');
chkCal = uicontrol(pVna, 'Style', 'checkbox', 'Units', 'normalized', 'Position', [0.02 0.08 0.24 0.36], ...
    'String', 'ECal every', 'FontSize', 10, 'BackgroundColor', 'w', 'Value', P.calEvery > 0);
fldCal = field(pVna, max(P.calEvery, 1), [0.27 0.07 0.10 0.36]);
label(pVna, 'measurements (1 = before every measurement)', [0.39 0.10 0.60 0.28]);
if ~P.calPortFree
    set([chkCal fldCal], 'Enable', 'off', 'TooltipString', ...
        sprintf('An antenna is assigned to switch port %d (calPort): ECal not possible.', P.calPort));
end

% 1. Mesh: the fields shown depend on the type of mesh
pMesh = panel('1. Mesh (values in mm)', [0.64 0.30 0.345 0.14]);
popType = uicontrol(pMesh, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.03 0.60 0.56 0.30], ...
    'String', {'Square grid', 'Triangular (generateMesh)'}, 'FontSize', 10, ...
    'Value', 1 + strcmp(P.meshType, 'triangular'));
btnMesh = button(pMesh, 'Generate mesh', [0.62 0.56 0.35 0.40], 'mesh');
hSq = [label(pMesh, 'Spacing X', [0.02 0.12 0.15 0.24]), field(pMesh, P.meshSpacing(1), [0.17 0.10 0.13 0.32]), ...
       label(pMesh, 'Spacing Y', [0.34 0.12 0.15 0.24]), field(pMesh, P.meshSpacing(2), [0.49 0.10 0.13 0.32]), ...
       label(pMesh, 'Wall margin', [0.65 0.12 0.19 0.24]), field(pMesh, P.wallMargin, [0.84 0.10 0.13 0.32])];
hTr = [label(pMesh, 'Hmax',      [0.03 0.12 0.24 0.24]), field(pMesh, P.meshHmax, [0.27 0.10 0.18 0.32]), ...
       label(pMesh, 'Wall margin', [0.53 0.12 0.26 0.24]), field(pMesh, P.wallMargin, [0.79 0.10 0.18 0.32])];
set(popType, 'Callback', @(~, ~) showMeshFields(popType, hSq, hTr));
showMeshFields(popType, hSq, hTr);

% 2. Background
pBg = panel('2. Background (without target)', [0.64 0.215 0.345 0.075]);
btnBg = button(pBg, 'Measure background', [0.03 0.12 0.94 0.80], 'background');

% 3. Dataset
pRun = panel('3. Dataset', [0.64 0.115 0.345 0.09]);
btnRun  = button(pRun, 'Start dataset', [0.03 0.12 0.36 0.80], 'run');
btnStop = button(pRun, 'Stop', [0.41 0.12 0.19 0.80], 'stop');
btnNew  = button(pRun, 'New dataset (.h5)', [0.62 0.12 0.35 0.80], 'new');
set(btnRun, 'FontWeight', 'bold', 'BackgroundColor', [0.80 0.93 0.80]);
set(btnStop, 'Enable', 'off');
mainButtons = [btnMesh, btnBg, btnRun, btnNew, btnVna];

% Status bar
pStatus = uipanel(fig, 'BackgroundColor', [0.94 0.95 0.97], 'Position', [0.015 0.015 0.97 0.085]);
status = uicontrol(pStatus, 'Style', 'text', 'Units', 'normalized', 'Position', [0.01 0.05 0.98 0.88], ...
    'BackgroundColor', [0.94 0.95 0.97], 'FontSize', 12, 'HorizontalAlignment', 'left');
say = @(msg) showStatus(status, msg);
logFcn = @(msg) say(char(msg));                 % progress messages of the robot / VNA
set(ax, 'ButtonDownFcn', @(~, ~) mapClicked(fig, ax, tglMove, btnBg, status));

showRobot(hNow, toOld(rob.total_steps / cfg.step_per_mm));
say(sprintf('Calibration OK (RMS %.3g mm). Choose the mesh type and its values, then click Generate mesh.', fit.rms_error_mm));

%% ---- Main loop: wait for a button, then do it
while isgraphics(fig)
    pause(0.05);
    if ~isgraphics(fig), break; end
    action = getappdata(fig, 'action');
    if isempty(action), continue; end
    setappdata(fig, 'action', '');

    switch action
        %% --------------------------------------------- Generate mesh
        case 'mesh'
            if started
                say('This dataset is measuring this mesh. Finish it or click New dataset to change the mesh.');
                continue;
            end
            say('Generating the mesh...');
            try
                % 1) nodes inside the outline
                if get(popType, 'Value') == 1
                    spacing = [str2double(get(hSq(2), 'String')), str2double(get(hSq(4), 'String'))];
                    margin = str2double(get(hSq(6), 'String'));
                    if ~all(spacing > 0), error('the spacing must be > 0 mm.'); end
                    if ~(margin >= 0), error('the wall margin must be >= 0 mm.'); end
                    m = buildSquareMesh(ref, spacing, ref(session.start_id, :), margin, P);
                else
                    Hmax = str2double(get(hTr(2), 'String'));
                    margin = str2double(get(hTr(4), 'String'));
                    if ~(Hmax > 0) || ~(margin >= 0)
                        error('Hmax must be > 0 and the wall margin >= 0 mm.');
                    end
                    m = buildTriMesh(ref, Hmax, margin, P);
                end
                % 2) keep only the nodes the robot can reach (and their triangles)
                dev = toDevice(m.old);
                reachable = all(dev >= 0 & dev <= cfg.limit_mm, 2);
                if ~any(reachable), error('the robot cannot reach any node (travel limits).'); end
            catch err
                say(['Mesh error: ' err.message]);
                continue;
            end
            m.device = dev;
            rawMesh = selectNodes(m, find(reachable));
            mesh = [];                                 % ordered when the path is accepted
            nextNode = 1;

            drawMesh(hMesh, rawMesh);
            set(hNodes, 'XData', rawMesh.old(:, 1), 'YData', rawMesh.old(:, 2));
            set([hDone hPath], 'XData', NaN, 'YData', NaN);
            msg = sprintf('%s mesh: %d nodes.', rawMesh.type, size(rawMesh.old, 1));
            if any(~reachable)
                msg = sprintf('%s %d nodes skipped (outside the robot travel limits).', msg, nnz(~reachable));
            end
            say([msg ' Measure the background, then Start dataset (it shows the trajectory first).']);

        %% --------------------------------------------- Measure background
        case 'background'
            set(mainButtons, 'Enable', 'off');
            try
                P.calEvery = readCalEvery(chkCal, fldCal, P.calEvery);
                if isempty(fileName), fileName = createH5(P, fit); end
                [S, ecal, measSinceCal] = measureS(P, measSinceCal, logFcn);
                pos = rob.total_steps / cfg.step_per_mm;
                h5_append(fileName, '/background/S_real', real(S));
                h5_append(fileName, '/background/S_imag', imag(S));
                h5_append(fileName, '/background/time', posixtime(datetime('now')));
                h5_append(fileName, '/background/ecal', ecal);
                h5_append(fileName, '/background/calEvery', P.calEvery);
                h5_append(fileName, '/background/pos_device_mm', pos);
                nBg = nBg + 1;
                if nBg == 1, setappdata(fig, 'bgRef', S); end   % reference of the difference plot
                showLast(fig, axS, pc, P, S, sprintf('Background %d', nBg));
                if started
                    say(sprintf('Background %d saved in %s (the running dataset keeps background %d).', ...
                        nBg, fileName, datasetBg));
                else
                    say(sprintf('Background %d saved in %s. Now put the target in and click Start dataset.', ...
                        nBg, fileName));
                end
            catch err
                say(['Background failed: ' err.message]);
            end
            if isgraphics(fig), set(mainButtons, 'Enable', 'on'); end

        %% --------------------------------------------- Start dataset
        %% --------------------------------------------- Start dataset
        case 'run'
            if ~robotOk
                say('Robot position lost: close the window and run again (the robot is homed again).');
                continue;
            end
            if isempty(rawMesh)
                say('Generate the mesh first.');
                continue;
            end
            % A dataset needs a background measured before it, in its own file.
            if ~started && nBg == 0
                say('Measure the background first: it is saved in the same .h5 as the dataset.');
                continue;
            end

            % Show the trajectory from the current robot position. Nothing
            % moves and nothing is saved until it is accepted.
            set(mainButtons, 'Enable', 'off');
            say('Computing the trajectory... check it in the new window and accept it.');
            robotXY = rob.total_steps / cfg.step_per_mm;
            try
                if started      % continue after Stop: the order is already in the .h5
                    [accepted, order, algo] = previewPath(mesh, nextNode, true, robotXY, ref, toOld, cfg, P, fig);
                else
                    [accepted, order, algo] = previewPath(rawMesh, 1, false, robotXY, ref, toOld, cfg, P, fig);
                end
                if ~isgraphics(fig), break; end
                setappdata(fig, 'action', '');
                if ~accepted
                    set(mainButtons, 'Enable', 'on');
                    say('Trajectory not accepted: the robot did not move. Start dataset shows it again.');
                    continue;
                end
                if ~started
                    mesh = selectNodes(rawMesh, order);          % nodes in measuring order
                    mesh.algorithm = algo;
                    mesh.startXY = robotXY;
                    mesh.pathLength = pathLength(robotXY, mesh.device);
                    saveMesh(fileName, mesh, P);
                    if strcmp(mesh.type, 'triangular'), P.pathAlgorithm = algo; end  % default next time
                    datasetBg = nBg;                   % the last background measured
                    started = true;
                    nextNode = 1;
                    set(hDone, 'XData', NaN, 'YData', NaN);
                    set(hPath, 'XData', mesh.old(:, 1), 'YData', mesh.old(:, 2));
                end
            catch err
                if ~isgraphics(fig), break; end
                set(mainButtons, 'Enable', 'on');
                say(['Cannot start the dataset: ' err.message]);
                continue;
            end
            nNodes = size(mesh.old, 1);
            set(btnStop, 'Enable', 'on');

            failed = false;                    % true -> keep the error message visible
            while nextNode <= nNodes
                drawnow;
                if ~isgraphics(fig) || strcmp(getappdata(fig, 'action'), 'stop'), break; end
                k = nextNode;
                tNode = tic;

                % 1) move the robot
                say(sprintf('Node %d / %d: moving to (%.1f, %.1f) mm...', k, nNodes, mesh.old(k, :)));
                [rob, ok, msg] = robot_move_to(sp, rob, mesh.device(k, :), cfg, logFcn);
                if ~ok
                    robotOk = all(rob.homed);    % false -> position no longer known
                    say(sprintf('Node %d: robot move failed: %s', k, msg));
                    failed = true;
                    break;
                end
                showRobot(hNow, toOld(rob.total_steps / cfg.step_per_mm));
                pause(P.settleTime);

                % 2) measure (ECal first when it is due) and 3) save
                try
                    P.calEvery = readCalEvery(chkCal, fldCal, P.calEvery);   % may change while running
                    [S, ecal, measSinceCal] = measureS(P, measSinceCal, ...
                        @(t) say(sprintf('Node %d / %d: %s', k, nNodes, t)));
                    h5_append(fileName, '/dataset/S_real', real(S));
                    h5_append(fileName, '/dataset/S_imag', imag(S));
                    h5_append(fileName, '/dataset/node', k);
                    h5_append(fileName, '/dataset/pos_old_xy', mesh.old(k, :));
                    h5_append(fileName, '/dataset/pos_device_mm', rob.total_steps / cfg.step_per_mm);
                    h5_append(fileName, '/dataset/time', posixtime(datetime('now')));
                    h5_append(fileName, '/dataset/ecal', ecal);
                    h5_append(fileName, '/dataset/calEvery', P.calEvery);
                    h5_append(fileName, '/dataset/background', datasetBg);
                catch err
                    say(sprintf('Node %d: measurement failed: %s (Start dataset retries this node)', k, err.message));
                    failed = true;
                    break;
                end
                nextNode = k + 1;

                if ~isgraphics(fig), break; end
                set(hDone, 'XData', mesh.old(1:k, 1), 'YData', mesh.old(1:k, 2));
                showLast(fig, axS, pc, P, S, sprintf('Node %d', k));
                eta = toc(tNode) * (nNodes - k) / 60;
                say(sprintf('Node %d / %d saved (%.0f s/node, ~%.0f min left).', k, nNodes, toc(tNode), eta));
            end

            if ~isgraphics(fig), break; end
            setappdata(fig, 'action', '');
            set(mainButtons, 'Enable', 'on'); set(btnStop, 'Enable', 'off');
            if nextNode > nNodes
                if P.parkAtEnd
                    [rob, ok] = robot_move_to(sp, rob, cfg.park_mm, cfg, logFcn);
                    if ok, showRobot(hNow, toOld(rob.total_steps / cfg.step_per_mm)); end
                end
                say(sprintf(['Dataset complete: %d nodes saved in %s\n' ...
                    'Next dataset (new .h5): Measure background, then Start dataset.'], nNodes, fileName));
                % This file is finished: the next background opens a new .h5.
                fileName = ''; nBg = 0; datasetBg = 0; started = false; nextNode = 1;
                setappdata(fig, 'bgRef', []);
            elseif ~failed
                say(sprintf(['Stopped at node %d / %d. Start dataset continues from node %d, ' ...
                    'or New dataset closes this file.'], nextNode - 1, nNodes, nextNode));
            end

        %% --------------------------------------------- New dataset (new .h5)
        case 'new'
            % Closes the current dataset (even if not finished) without
            % closing the window: calibration and connections are kept.
            if isempty(fileName)
                say('Ready for a new dataset: the next background opens a new .h5.');
                continue;
            end
            if started
                done = sprintf('%d of %d nodes', nextNode - 1, size(mesh.old, 1));
            else
                done = 'background only';
            end
            say(sprintf(['Dataset closed (%s): %s\nNew dataset: (Generate mesh), Measure background, ' ...
                'then Start dataset.'], done, fileName));
            fileName = ''; nBg = 0; datasetBg = 0; started = false; nextNode = 1;
            setappdata(fig, 'bgRef', []);
            set([hDone hPath], 'XData', NaN, 'YData', NaN);

        %% --------------------------------------------- VNA sweep (Apply)
        case 'vna'
            % The frequency axis is fixed inside one .h5: only between datasets.
            if ~isempty(fileName)
                say(['The sweep of this dataset is fixed (its .h5 is open). ' ...
                    'Click New dataset first, then Apply the new sweep.']);
                continue;
            end
            np = str2double(get(fldNp, 'String'));
            f1 = str2double(get(fldF1, 'String')) * 1e9;
            f2 = str2double(get(fldF2, 'String')) * 1e9;
            if ~(np >= 2 && np == round(np) && f1 > 0 && f2 > f1)
                say('Sweep not valid: points must be an integer >= 2 and 0 < start < stop (GHz).');
                continue;
            end
            set(mainButtons, 'Enable', 'off');
            say('Setting the new sweep on the VNA...');
            try
                setupVNA(P.vna, P.power_dBm, np, f1, f2, P.IFBW);
                P.numPoints = np;  P.freqStart = f1;  P.freqStop = f2;
                P.freq = linspace(f1, f2, np).';
                measSinceCal = Inf;            % the old ECal does not fit the new sweep
                msg = sprintf('New sweep: %d points, %.4g - %.4g GHz.', np, f1/1e9, f2/1e9);
                if readCalEvery(chkCal, fldCal, P.calEvery) > 0
                    msg = [msg ' An ECal runs before the next measurement.'];
                else
                    msg = [msg ' WARNING: ECal is off, the VNA correction may not fit the new sweep.'];
                end
                say([msg ' Next: Measure background (new .h5).']);
            catch err
                say(['VNA sweep failed: ' err.message ' (going back to the previous sweep)']);
                try, setupVNA(P.vna, P.power_dBm, P.numPoints, P.freqStart, P.freqStop, P.IFBW); catch, end
                set(fldNp, 'String', num2str(P.numPoints));
                set(fldF1, 'String', num2str(P.freqStart / 1e9));
                set(fldF2, 'String', num2str(P.freqStop / 1e9));
            end
            if isgraphics(fig), set(mainButtons, 'Enable', 'on'); end

        %% --------------------------------------------- Move robot (click on the map)
        case 'goto'
            % The clicked point is where the TARGET centre goes (geometry frame).
            if ~robotOk
                say('Robot position lost: close the window and run again (the robot is homed again).');
                continue;
            end
            target = getappdata(fig, 'gotoXY');
            dev = toDevice(target);
            if any(dev < 0 | dev > cfg.limit_mm)
                say(sprintf('(%.1f, %.1f) mm is outside the robot travel limits: not moved.', target));
                continue;
            end
            set(hGoto, 'XData', target(1), 'YData', target(2));
            % Real track (45 degrees, then along one axis): warn if it leaves the outline
            track = toOld(robotTrack([rob.total_steps / cfg.step_per_mm; dev]));
            question = sprintf('Move the robot so that the target is at (%.1f, %.1f) mm?', target);
            if ~inpolygon(target(1), target(2), ref(:, 1), ref(:, 2))
                question = [question newline newline 'WARNING: this point is OUTSIDE the outline (wall!).'];
            elseif ~inpolygon(track(2, 1), track(2, 2), ref(:, 1), ref(:, 2))
                question = [question newline newline 'WARNING: the move leaves the outline (the robot moves ' ...
                    'at 45 degrees first, then along one axis).'];
            end
            answer = questdlg(question, 'Move robot', 'Move', 'Cancel', 'Cancel');
            if ~isgraphics(fig), break; end
            if ~strcmp(answer, 'Move')
                set(hGoto, 'XData', NaN, 'YData', NaN);
                say('Move cancelled: the robot did not move.');
                continue;
            end
            set(mainButtons, 'Enable', 'off');
            say(sprintf('Moving the target to (%.1f, %.1f) mm...', target));
            [rob, ok, msg] = robot_move_to(sp, rob, dev, cfg, logFcn);
            if ~isgraphics(fig), break; end
            if ok
                showRobot(hNow, toOld(rob.total_steps / cfg.step_per_mm));
                txt = sprintf('Robot moved: target at (%.1f, %.1f) mm.', toOld(rob.total_steps / cfg.step_per_mm));
                if started && nextNode <= size(mesh.old, 1)
                    txt = sprintf('%s Start dataset continues from node %d.', txt, nextNode);
                end
                say(txt);
            else
                robotOk = all(rob.homed);
                say(['Robot move failed: ' msg]);
            end
            set(hGoto, 'XData', NaN, 'YData', NaN);
            set(mainButtons, 'Enable', 'on');
    end
end
if ~isempty(fileName), fprintf('Last data file: %s\n', fileName); end
end

function [S, ecalDone, measSinceCal] = measureS(P, measSinceCal, logFcn)
% Full numAntennas x numAntennas x numPoints S-matrix: every antenna on
% switch A against every antenna on switch B (as simple_measure_S).
% If P.calEvery measurements were done since the last ECal, the ECal runs
% first (both switches to P.calPort). measSinceCal is the counter.
ecalDone = false;
if P.calEvery > 0 && measSinceCal >= P.calEvery
    logFcn('ECal running...');
    P.swA.Send_SCPI(sprintf(':SP8T:STATE:%d', P.calPort), '');
    P.swB.Send_SCPI(sprintf(':SP8T:STATE:%d', P.calPort), '');
    pause(P.switchWait);
    runECal(P.vna);
    measSinceCal = 0;
    ecalDone = true;
end

S = nan(P.numAntennas, P.numAntennas, P.numPoints) + 1i*nan;
n = 0; total = numel(P.portsA) * numel(P.portsB);
for pA = P.portsA
    P.swA.Send_SCPI(sprintf(':SP8T:STATE:%d', pA), '');
    for pB = P.portsB
        P.swB.Send_SCPI(sprintf(':SP8T:STATE:%d', pB), '');
        pause(P.switchWait);
        a = P.SW_A.antennas(pA);         % antenna on VNA port 1
        b = P.SW_B.antennas(pB);         % antenna on VNA port 2
        n = n + 1;
        logFcn(sprintf('pair %d/%d  antenna %d <-> antenna %d', n, total, a, b));

        s2 = measure2x2(P.vna, P.numPoints);
        S(a, a, :) = s2(1,1,:);          % S11
        S(b, a, :) = s2(2,1,:);          % S21: from a to b
        S(a, b, :) = s2(1,2,:);          % S12: from b to a
        S(b, b, :) = s2(2,2,:);          % S22
    end
end
measSinceCal = measSinceCal + 1;
end

function showMeshFields(popType, hSq, hTr)
% Shows the fields of the selected mesh type (1 = square, 2 = triangular).
isSquare = get(popType, 'Value') == 1;
set(hSq, 'Visible', isSquare);
set(hTr, 'Visible', ~isSquare);
end

function drawMesh(h, mesh)
% Mesh lines (grid segments or triangle sides) in the line object h.
if strcmp(mesh.type, 'square')
    set(h, 'XData', mesh.segments(:, 1), 'YData', mesh.segments(:, 2));
else
    t = mesh.triangles';  t = [t([1 2 3 1], :); nan(1, size(t, 2))];   % NaN = pen up
    xy = nan(numel(t), 2);
    ok = ~isnan(t(:));
    xy(ok, :) = mesh.old(t(ok), :);
    set(h, 'XData', xy(:, 1), 'YData', xy(:, 2));
end
end

function m = buildSquareMesh(ref, spacing, origin, margin, P)
% Square grid inside the outline (build_calibration_mesh, as movingdevice).
% One node falls on origin (the mesh start point of the calibration window).
% Nodes on the outline are only used if P.useBoundaryNodes.
% margin (mm): nodes closer than margin to the wall are removed (the grid
% stays aligned with origin; the outline is shrunk by margin, as the
% triangular mesh does).
g = build_calibration_mesh(ref, spacing, origin);
keep = ~g.is_boundary | P.useBoundaryNodes;
boundary = g.boundary_old_xy;
if margin > 0
    pg = shrinkOutline(ref, margin);
    keep = keep & isinterior(pg, g.points_old_xy(:, 1), g.points_old_xy(:, 2));
    boundary = pg.Vertices;
end
if ~any(keep), error('no nodes inside the outline: reduce the spacing or the wall margin.'); end
m.type = 'square';
m.old = g.points_old_xy(keep, :);
m.triangles = zeros(0, 3);
m.segments = g.segments_old_xy;
m.boundary = boundary;
m.spacing = spacing;
m.origin = origin;
m.margin = margin;
end

function pg = shrinkOutline(ref, margin)
% Outline of the geometry as a polyshape, shrunk by margin (mm).
% (polyshape only removes collinear/duplicate points of the outline: no warning)
warnState = warning('off', 'MATLAB:polyshape:repairedBySimplify');
pg = polyshape(ref(:, 1), ref(:, 2));
warning(warnState);
if margin > 0, pg = polybuffer(pg, -margin); end
if pg.NumRegions ~= 1 || pg.NumHoles ~= 0 || area(pg) <= 0
    error('The wall margin (%g mm) is too large for this geometry.', margin);
end
end

function m = selectNodes(m, idx)
% Keeps the nodes idx of the mesh, in that order. The triangles that lose a
% node are removed and the rest are renumbered.
newIndex = zeros(size(m.old, 1), 1);
newIndex(idx) = 1:numel(idx);
m.old = m.old(idx, :);
m.device = m.device(idx, :);
tri = reshape(newIndex(m.triangles), [], 3);
m.triangles = tri(all(tri > 0, 2), :);
end

function mm = pathLength(robotXY, device)
% Path length (mm) from the robot through the nodes, max(|dx|,|dy|) per move.
mm = sum(max(abs(diff([robotXY; device], 1, 1)), [], 2));
end

function [accepted, order, algo] = previewPath(mesh, first, locked, robotXY, ref, toOld, cfg, P, mainFig)
% Window with the trajectory of the robot, from its current position, to be
% accepted or cancelled (closing the window = cancel).
%   mesh    : nodes (.old geometry frame, .device robot frame)
%   first   : first node to measure (> 1 when a stopped dataset continues)
%   locked  : true -> the order was already accepted and saved: cannot change
%   robotXY : current robot position, device frame (mm)
% Returns the accepted measuring order (rows of mesh.old) and its algorithm.
n = size(mesh.old, 1);
accepted = false;
if locked
    algos = {mesh.algorithm};
    orders = {(first:n)'};
elseif strcmp(mesh.type, 'square')
    algos = {'serpentine'};
    orders = {serpentine(mesh.old, mesh.origin, mesh.spacing)};
else
    algos = {'tsp', 'greedy', 'none'};
    orders = cellfun(@(a) planPath(mesh.device, robotXY, a), algos, 'UniformOutput', false);
end
sel = max([1, find(strcmp(algos, P.pathAlgorithm))]);
lengths = cellfun(@(o) pathLength(robotXY, mesh.device(o, :)), orders);
minutes = lengths * cfg.step_per_mm * cfg.step_time_s / 60;      % movement only

fig = figure('Name', 'Trajectory preview', 'NumberTitle', 'off', 'Color', 'w', ...
    'MenuBar', 'none', 'Units', 'normalized', 'OuterPosition', [0.10 0.10 0.80 0.82]);
setappdata(fig, 'action', '');
ax = axes(fig, 'Position', [0.06 0.22 0.52 0.73], 'FontSize', 10);

% Order of the nodes: one option per algorithm, with its length and time
names = struct('tsp', 'tsp', 'greedy', 'greedy', 'none', 'none (mesh order)', 'serpentine', 'serpentine (rows)');
pOrder = uipanel(fig, 'Title', 'Order of the nodes', 'FontSize', 11, 'FontWeight', 'bold', ...
    'BackgroundColor', 'w', 'Position', [0.68 0.69 0.305 0.27]);
hOpt = gobjects(1, numel(algos));
for k = 1:numel(algos)
    hOpt(k) = uicontrol(pOrder, 'Style', 'radiobutton', 'Units', 'normalized', ...
        'Position', [0.04 0.96 - 0.31*k 0.94 0.28], 'BackgroundColor', 'w', 'FontSize', 11, ...
        'String', sprintf('%s: %.0f mm, %.1f min', names.(algos{k}), lengths(k), minutes(k)), ...
        'Callback', @(~, ~) setappdata(fig, 'action', algos{k}));
end
pInfo = uipanel(fig, 'Title', 'Trajectory', 'FontSize', 11, 'FontWeight', 'bold', ...
    'BackgroundColor', 'w', 'Position', [0.68 0.28 0.305 0.39]);
info = uicontrol(pInfo, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 0.03 0.92 0.92], ...
    'BackgroundColor', 'w', 'FontSize', 11, 'HorizontalAlignment', 'left');
uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.68 0.155 0.305 0.10], ...
    'String', 'Accept trajectory', 'FontSize', 14, 'FontWeight', 'bold', ...
    'BackgroundColor', [0.80 0.93 0.80], 'Callback', @(~, ~) setappdata(fig, 'action', 'accept'));
uicontrol(fig, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.68 0.045 0.305 0.09], ...
    'String', 'Cancel', 'FontSize', 13, 'Callback', @(~, ~) setappdata(fig, 'action', 'cancel'));

redraw = true;
while isgraphics(fig) && isgraphics(mainFig)
    if redraw
        order = orders{sel};
        algo = algos{sel};
        for k = 1:numel(algos), set(hOpt(k), 'Value', k == sel); end
        try
            nOut = drawPath(ax, mesh, order, first, robotXY, ref, toOld, cfg, P);
        catch err
            if ~isgraphics(fig), break; end    % window closed while drawing = cancel
            rethrow(err);
        end
        moves = max(abs(diff([robotXY; mesh.device(order, :)], 1, 1)), [], 2);
        txt = {sprintf('Nodes to measure: %d', numel(order)), ...
               sprintf('Path length: %.0f mm', lengths(sel)), ...
               sprintf('Movement time (no measuring): %.1f min', minutes(sel)), ...
               sprintf('Move to the first node: %.1f mm', moves(1)), ...
               sprintf('Longest move: %.1f mm', max([moves(2:end); 0]))};
        if locked, txt{end + 1} = 'Dataset already started: the order is fixed.'; end
        set(info, 'ForegroundColor', 'k');
        if nOut > 0
            txt{end + 1} = sprintf('WARNING: %d moves leave the outline (red circles).', nOut);
            set(info, 'ForegroundColor', [0.75 0 0]);
        end
        set(info, 'String', txt);
        redraw = false;
    end
    pause(0.05);
    if ~isgraphics(fig) || ~isgraphics(mainFig), break; end
    action = getappdata(fig, 'action');
    setappdata(fig, 'action', '');
    switch action
        case 'accept', accepted = true;  break;
        case 'cancel', break;
        case algos,    sel = find(strcmp(algos, action));  redraw = true;
    end
end
if isgraphics(fig), delete(fig); end
end

function nOut = drawPath(ax, mesh, order, first, robotXY, ref, toOld, cfg, P)
% Draws the path that the robot will follow. Both motors start together at
% the same speed, so a move is first at 45 degrees (robot axes) and then
% straight along the axis that is left: that real track is what is drawn.
% Returns the number of moves whose track leaves the outline.
track = robotTrack([robotXY; mesh.device(order, :)]);    % a, corner, b, corner, c ...
xy = toOld(track);
nodes = mesh.old(order, :);
number = (first:first + numel(order) - 1)';               % measuring number of each node

delete(findobj(ancestor(ax, 'figure'), 'Type', 'colorbar'));
cla(ax); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
plot(ax, ref([1:end 1], 1), ref([1:end 1], 2), '-', 'Color', [0 0.5 0.25], 'LineWidth', 2);
drawMesh(plot(ax, NaN, NaN, '-', 'Color', [0.88 0.90 0.95]), mesh);
if first > 1
    plot(ax, mesh.old(1:first - 1, 1), mesh.old(1:first - 1, 2), 'o', ...
        'Color', [0 0.5 0], 'MarkerFaceColor', [0.2 0.8 0.2]);
end

% Path between nodes, coloured by measuring number (xy(3:end) starts at node 1)
p = xy(3:end, :);
c = first + (0:size(p, 1) - 1)' / 2;
if size(p, 1) > 1                                         % (only one node left: no path)
    surface(ax, p(:, [1 1]), p(:, [2 2]), zeros(size(p, 1), 2), [c c], ...
        'FaceColor', 'none', 'EdgeColor', 'interp', 'LineWidth', 2.2);
end
scatter(ax, nodes(:, 1), nodes(:, 2), 22, number, 'filled', 'MarkerEdgeColor', [0.3 0.3 0.3]);
colormap(ax, parula);
caxis(ax, [number(1), max(number(end), number(1) + 1)]);
cb = colorbar(ax);  cb.Label.String = 'Measuring order (node number)';  cb.Label.FontSize = 11;

% First move, return to park, robot, first and last node
hFirst = plot(ax, xy(1:3, 1), xy(1:3, 2), 'r-', 'LineWidth', 2);
h = hFirst;  names = {'First move'};
if P.parkAtEnd
    back = toOld(robotTrack([mesh.device(order(end), :); cfg.park_mm]));
    h(end + 1) = plot(ax, back(:, 1), back(:, 2), ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.8);
    names{end + 1} = 'Return to park';
end
h(end + 1) = plot(ax, xy(1, 1), xy(1, 2), 'rx', 'MarkerSize', 16, 'LineWidth', 2.5);
h(end + 1) = plot(ax, nodes(1, 1), nodes(1, 2), '^', 'MarkerSize', 12, 'Color', 'k', 'MarkerFaceColor', [0.2 0.8 0.2]);
h(end + 1) = plot(ax, nodes(end, 1), nodes(end, 2), 's', 'MarkerSize', 12, 'Color', 'k', 'MarkerFaceColor', [0.9 0.2 0.2]);
names = [names, {'Robot now', 'First node', 'Last node'}];
for k = unique(round(linspace(1, numel(order), min(12, numel(order)))))
    text(ax, nodes(k, 1), nodes(k, 2), sprintf(' %d', number(k)), 'FontSize', 10, 'FontWeight', 'bold', ...
        'VerticalAlignment', 'bottom');
end

% Corners of the moves outside the outline (corners = node are not checked)
corner = track(2:2:end, :);
isCorner = max(abs(corner - track(1:2:end - 1, :)), [], 2) > 0.01 & ...
           max(abs(corner - track(3:2:end, :)), [], 2) > 0.01;
c = xy(2:2:end, :);
out = isCorner & ~inpolygon(c(:, 1), c(:, 2), ref(:, 1), ref(:, 2));
nOut = nnz(out);
if nOut > 0
    h(end + 1) = plot(ax, c(out, 1), c(out, 2), 'o', 'Color', [0.85 0 0], 'MarkerSize', 11, 'LineWidth', 1.8);
    names{end + 1} = 'Leaves outline';
end
legend(ax, h, names, 'Location', 'southoutside', 'NumColumns', 3, 'FontSize', 10, 'AutoUpdate', 'off');
xlabel(ax, 'X (mm, geometry frame)'); ylabel(ax, 'Y (mm, geometry frame)');
hold(ax, 'off');
end

function track = robotTrack(dev)
% Real track of the robot (robot frame) through the points dev: the points
% plus the corner of every move -> dev1, corner, dev2, corner, dev3 ...
d = diff(dev, 1, 1);
corner = dev(1:end - 1, :) + sign(d) .* min(abs(d), [], 2);
track = zeros(2 * size(dev, 1) - 1, 2);
track(1:2:end, :) = dev;
track(2:2:end, :) = corner;
end

function order = serpentine(xy, origin, spacing)
% Row by row (y upwards), alternating the direction of x.
row = round((xy(:, 2) - origin(2)) / spacing(2));
[~, ~, r] = unique(row);                    % 1, 2, 3... from bottom to top
direction = 1 - 2 * mod(r - 1, 2);          % +1 on odd rows, -1 on even rows
[~, order] = sortrows([r, direction .* xy(:, 1)]);
end

function m = buildTriMesh(ref, Hmax, margin, P)
% Triangular mesh (PDE Toolbox generateMesh) inside the calibrated outline.
%   ref    : outline of the geometry, N x 2 in perimeter order (old frame, mm)
%   Hmax   : max triangle side (mm) -> density of the nodes
%   margin : the outline is shrunk by this distance (mm) before meshing, so
%            no node is closer than margin to the wall
% m.old (nodes, n x 2), m.triangles (nTri x 3, rows of m.old), m.boundary
% (shrunk outline used for the mesh).
% (generateMesh is a method of the PDE model, so which('generateMesh') is
% empty even when installed: check createpde instead)
if isempty(which('createpde'))
    error(['the triangular mesh needs the Partial Differential Equation Toolbox: ' ...
        'install it (Home > Add-Ons) or use the square grid.']);
end
pg = shrinkOutline(ref, margin);
% generateMesh puts a node on every vertex of the geometry: resample the
% outline with points about Hmax apart, so the boundary is not denser
% than the inside.
v = pg.Vertices;
v = [v; v(1, :)];
s = [0; cumsum(vecnorm(diff(v), 2, 2))];     % arc length along the outline
[s, keep] = unique(s);  v = v(keep, :);
nb = max(12, ceil(s(end) / Hmax));
q = linspace(0, s(end), nb + 1)';  q(end) = [];
b = interp1(s, v, q);

model = createpde();
geometryFromEdges(model, decsg([2; nb; b(:, 1); b(:, 2)]));   % polygon
args = {'Hmax', Hmax, 'Hgrad', P.meshHgrad, 'GeometricOrder', 'linear'};
if ~isempty(P.meshHmin), args = [args, {'Hmin', P.meshHmin}]; end
msh = generateMesh(model, args{:});
m.type = 'triangular';
m.old = msh.Nodes';
m.triangles = double(msh.Elements');
m.boundary = b;
m.Hmax = Hmax;
m.margin = margin;
end

function order = planPath(pts, startXY, algo)
% Measuring order of the nodes pts (n x 2, robot frame, mm).
% The robot moves x and y at the same time, so the time of a move is set by
% the longest axis: distance = max(|dx|,|dy|) (Chebyshev), not Euclidean.
%   'none'   : order of generateMesh
%   'greedy' : start at the node nearest to startXY (the robot), then always
%              go to the nearest node not visited yet
%   'tsp'    : greedy, then 2-opt: reverse pieces of the path while that
%              makes it shorter (same idea as travelPlanning/scanTrajectory)
n = size(pts, 1);
order = (1:n)';
if n < 3 || strcmp(algo, 'none'), return; end
D = max(abs(pts(:, 1) - pts(:, 1)'), abs(pts(:, 2) - pts(:, 2)'));   % n x n distances

% Nearest neighbour
[~, first] = min(max(abs(pts - startXY), [], 2));
order = zeros(n, 1);  order(1) = first;
visited = false(n, 1);  visited(first) = true;
for k = 2:n
    d = D(order(k - 1), :)';
    d(visited) = Inf;
    [~, order(k)] = min(d);
    visited(order(k)) = true;
end
if strcmp(algo, 'greedy') || n > 3000, return; end   % 2-opt too heavy above ~3000 nodes

% 2-opt (the first node stays fixed: it is the one next to the robot).
% Reversing order(i:j) replaces the edges (i-1,i) and (j,j+1) by (i-1,j)
% and (i,j+1); for j = n only the edge (i-1,i) changes (open path).
improved = true;
while improved
    improved = false;
    for i = 2:n - 1
        a = order(i - 1);  b = order(i);
        j = (i + 1:n - 1)';
        c = order(j);  e = order(j + 1);
        delta = D(a, c)' + D(b, e)' - D(a, b) - D(sub2ind([n n], c, e));
        delta(end + 1) = D(a, order(n)) - D(a, b);   %#ok<AGROW> % j = n
        j(end + 1) = n;                              %#ok<AGROW>
        [best, k] = min(delta);
        if best < -1e-9
            order(i:j(k)) = flipud(order(i:j(k)));
            improved = true;
        end
    end
end
end

function fileName = createH5(P, fit)
% New .h5 file with the frequency vector and the settings as attributes.
if ~isfolder(P.saveFolder), mkdir(P.saveFolder); end
fileName = fullfile(P.saveFolder, sprintf('%s_%s.h5', P.saveName, datestr(now, 'yyyymmdd_HHMMSS')));
h5create(fileName, '/freq', [P.numPoints 1]);
h5write(fileName, '/freq', P.freq);
att = @(name, value) h5writeatt(fileName, '/', name, value);
att('created', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
att('power_dBm', P.power_dBm);
att('IFBW_Hz', P.IFBW);
att('numPoints', P.numPoints);
att('freqStart_Hz', P.freqStart);
att('freqStop_Hz', P.freqStop);
att('numAntennas', P.numAntennas);
att('visaAddress', char(P.visaAddress));
att('switchA_serial', P.SW_A.serial);
att('switchA_antennas', double(P.SW_A.antennas));
att('switchB_serial', P.SW_B.serial);
att('switchB_antennas', double(P.SW_B.antennas));
att('calEvery', P.calEvery);     % when the file was created (per measurement: */calEvery)
att('calPort', P.calPort);
att('settleTime_s', P.settleTime);
att('calibration_rms_mm', fit.rms_error_mm);
att('device_to_old_rotation', fit.rotation_matrix);
att('device_to_old_translation_mm', fit.new_origin_mm);
att('target_offset_mm', P.targetOffset_mm);
att('frames', ['old (target centre) = device * rotation'' + translation (rows [x y], mm); ' ...
    'translation already includes target_offset_mm; device 0 = distance sensors']);
att('S_convention', 'S(i,j,f): i = receiving antenna, j = transmitting antenna; NaN = not measured (same switch)');
fprintf('Created %s\n', fileName);
end

function saveMesh(fileName, mesh, P)
% Writes the mesh of the dataset to /mesh. Points are stored as 2 x n
% (row 1 = x) in measuring order; triangles as 3 x nTri (columns of points).
writeMatrix(fileName, '/mesh/points_old_xy', mesh.old');
writeMatrix(fileName, '/mesh/points_device_xy', mesh.device');
if ~isempty(mesh.triangles)
    writeMatrix(fileName, '/mesh/triangles', mesh.triangles');
end
writeMatrix(fileName, '/mesh/boundary_old_xy', mesh.boundary');
att = @(name, value) h5writeatt(fileName, '/mesh', name, value);
att('type', mesh.type);
if strcmp(mesh.type, 'square')
    att('spacing_mm', mesh.spacing);
    att('origin_old_xy', mesh.origin);
    att('useBoundaryNodes', double(P.useBoundaryNodes));
    att('wallMargin_mm', mesh.margin);
else
    att('Hmax_mm', mesh.Hmax);
    att('wallMargin_mm', mesh.margin);
    att('Hgrad', P.meshHgrad);
    if isempty(P.meshHmin)
        att('Hmin_mm', 'generateMesh default');
    else
        att('Hmin_mm', P.meshHmin);
    end
end
att('pathAlgorithm', mesh.algorithm);
att('path_length_mm', mesh.pathLength);
att('path_start_device_mm', mesh.startXY);
att('path_metric', 'max(|dx|,|dy|) in the robot frame');
end

function writeMatrix(fileName, name, value)
h5create(fileName, name, size(value));
h5write(fileName, name, value);
end

function h5_append(fileName, name, value)
% Appends "value" as one new slice along the last (growing) dimension of
% dataset "name". The dataset is created the first time:
%   scalar -> 1 x n,  vector -> numel x n,  N x N x F array -> N x N x F x n
value = double(value);
if isvector(value), value = value(:); end
sz = size(value);
if numel(sz) == 2 && sz(2) == 1, sz = sz(1); end
try
    info = h5info(fileName, name);
    n = info.Dataspace.Size(end);            % slices already stored
catch
    h5create(fileName, name, [sz Inf], 'ChunkSize', [sz 1], 'Deflate', 4);
    n = 0;
end
h5write(fileName, name, reshape(value, [sz 1]), [ones(1, numel(sz)) n+1], [sz 1]);
end

function n = readCalEvery(chk, fld, old)
% ECal setting of the window: 0 = off, N = ECal after every N measurements.
% A value that is not a positive integer is replaced (field corrected).
if ~isgraphics(chk) || strcmp(get(chk, 'Enable'), 'off'), n = old; return; end
if ~get(chk, 'Value'), n = 0; return; end
n = str2double(get(fld, 'String'));
if ~(n >= 1) || n ~= round(n)
    n = max(old, 1);
    set(fld, 'String', num2str(n));
end
end

function showLast(fig, ax, pc, P, S, label)
% Keeps S as the last measurement of the window and plots it.
setappdata(fig, 'lastS', struct('S', S, 'label', label, 'freq', P.freq));
redrawS(fig, ax, pc, P.numAntennas);
end

function plotControlsChanged(fig, ax, pc, numAntennas)
% A plot control changed. Auto colorbar off -> min/max fields editable,
% filled with the limits shown now if they are empty.
if ~isgraphics(fig), return; end
if get(pc.auto, 'Value')
    set([pc.cmin pc.cmax], 'Enable', 'off');
else
    set([pc.cmin pc.cmax], 'Enable', 'on');
    lim = get(ax, 'CLim');
    if isnan(str2double(get(pc.cmin, 'String'))), set(pc.cmin, 'String', sprintf('%.1f', lim(1))); end
    if isnan(str2double(get(pc.cmax, 'String'))), set(pc.cmax, 'String', sprintf('%.1f', lim(2))); end
end
redrawS(fig, ax, pc, numAntennas);
end

function redrawS(fig, ax, pc, numAntennas)
% 20log10 of |S| or of |Delta S| = |S - first background of the dataset| of
% the last measurement, at the frequency of the field pc.f (GHz, nearest
% point). Not-measured pairs (and the diagonal if pc.diag) are blank.
% Colorbar automatic, or pc.cmin..pc.cmax dB.
if ~isgraphics(fig) || ~isgraphics(ax), return; end
D = getappdata(fig, 'lastS');
if isempty(D), return; end
fPlot = str2double(get(pc.f, 'String')) * 1e9;
if ~(fPlot > 0), fPlot = mean(D.freq([1 end])); end
[~, k] = min(abs(D.freq - fPlot));
S = D.S(:, :, k);
what = 'S_{ij}';
if get(pc.pop, 'Value') == 2
    bg = getappdata(fig, 'bgRef');
    if isempty(bg) || size(bg, 3) ~= numel(D.freq)
        S = nan(size(S));
        what = '\DeltaS_{ij} (no background in this dataset)';
    else
        S = S - bg(:, :, k);
        what = '\DeltaS_{ij}';
    end
end
if get(pc.diag, 'Value')
    S(logical(eye(size(S, 1)))) = NaN;  % Sii blank
end
M = 20*log10(abs(S));
M(isinf(M)) = NaN;                      % exact zero (background 1 minus itself)
cla(ax);
h = imagesc(ax, M);
set(h, 'AlphaData', ~isnan(M));
axis(ax, 'square'); colorbar(ax); colormap(ax, parula);
lim = [str2double(get(pc.cmin, 'String')), str2double(get(pc.cmax, 'String'))];
if ~get(pc.auto, 'Value') && all(isfinite(lim)) && lim(2) > lim(1)
    set(ax, 'CLim', lim);
else
    set(ax, 'CLimMode', 'auto');
end
xticks(ax, 1:numAntennas); yticks(ax, 1:numAntennas);
xlabel(ax, 'Transmitting antenna j'); ylabel(ax, 'Receiving antenna i');
title(ax, sprintf('%s: 20log_{10}|%s| (dB) @ %.3f GHz', D.label, what, D.freq(k)/1e9));
drawnow limitrate;
end

function showMoveToggle(h)
% Text and colour of the "Move robot by clicking the map" toggle.
if get(h, 'Value')
    set(h, 'String', 'Move robot by clicking the map: ON', 'BackgroundColor', [1 0.85 0.6]);
else
    set(h, 'String', 'Move robot by clicking the map: OFF', 'BackgroundColor', [0.94 0.94 0.94]);
end
end

function mapClicked(fig, ax, tglMove, btnBg, status)
% Click on the map: if the toggle is ON and the window is idle, ask the
% main loop to move the robot there (action 'goto', point in appdata).
if ~get(tglMove, 'Value'), return; end
if strcmp(get(btnBg, 'Enable'), 'off') || ~isempty(getappdata(fig, 'action'))
    showStatus(status, 'Busy (measuring or moving): the robot can be moved by clicking only when the window is idle.');
    return;
end
cp = get(ax, 'CurrentPoint');
setappdata(fig, 'gotoXY', cp(1, 1:2));
setappdata(fig, 'action', 'goto');
end

function showRobot(hNow, oldXY)
if isgraphics(hNow), set(hNow, 'XData', oldXY(1), 'YData', oldXY(2)); end
end

function showStatus(status, msg)
fprintf('%s\n', msg);
if isgraphics(status), set(status, 'String', msg); end
drawnow limitrate;
end

%% ---------- VNA functions (unchanged from simple_measure_S) ----------
function setupVNA(vna, power, numPoints, fStart, fStop, IFBW)
writeline(vna, "*CLS");
writeline(vna, "SENS1:SWE:MODE HOLD");
writeline(vna, "TRIG:SOUR IMM");
writeline(vna, "FORM REAL,64");
writeline(vna, "FORM:BORD SWAP");
writeline(vna, sprintf("SOUR1:POW %g", power));
writeline(vna, "SENS1:AVER:STAT OFF");
writeline(vna, "SENS1:SWE:TYPE LIN");
writeline(vna, sprintf("SENS1:BWID %g", IFBW));
writeline(vna, sprintf("SENS1:SWE:POIN %d", numPoints));
writeline(vna, sprintf("SENS1:FREQ:STAR %.15g", fStart));
writeline(vna, sprintf("SENS1:FREQ:STOP %.15g", fStop));
writeline(vna, "CALC:PAR:DEL:ALL");
names = ["s11" "s21" "s12" "s22"];
for k = 1:4
    writeline(vna, sprintf("CALC1:PAR:DEF:EXT '%s','%s'", names(k), upper(names(k))));
end
writeline(vna, "DISP:WIND1:STAT ON");
writeline(vna, "DISP:WIND1:TRAC1:FEED 's11'");
writeline(vna, "DISP:WIND1:TRAC2:FEED 's21'");
writeline(vna, "DISP:WIND1:TRAC3:FEED 's12'");
writeline(vna, "DISP:WIND1:TRAC4:FEED 's22'");
writeline(vna, "OUTP:STAT ON");
writeread(vna, "*OPC?");
err = strtrim(writeread(vna, "SYST:ERR?"));
if ~startsWith(err, "+0") && ~startsWith(err, "0")
    error('VNA setup error: %s', err);
end
end

function runECal(vna)
% Full 2-port ECal (VNA ports 1 and 2) with the module found on USB.
% Connectors and ECal port mapping are detected automatically by the VNA.
% The result is applied to channel 1 and stored as a cal set on the VNA.
% The end of the cal is detected with *OPC + the status byte (serial poll,
% visastatus), with pause() in between: MATLAB is not blocked waiting for
% the VNA, so the window keeps working (plot, buttons) during the ECal.
% If visastatus is not available, it waits the old way (*OPC?, blocking).
fprintf('Running ECal (N7551A) on VNA ports 1-2... ');
writeline(vna, "OUTP:STAT ON");
writeline(vna, "*CLS");
writeline(vna, "*ESE 1");                           % OPC -> ESB bit (32) of the status byte
writeline(vna, "SENS1:CORR:COLL:GUID:ECAL:ACQ SOLT,1,2");
writeline(vna, "*OPC");                             % sets OPC when the cal is finished
t0 = tic;
while true
    pause(0.2);                                     % the window works here
    try
        [~, stb] = visastatus(vna);             % 2nd output = status byte
        stb = double(stb);
    catch
        oldTimeout = vna.Timeout;
        vna.Timeout = max(1, 600 - toc(t0));        % a cal can take minutes
        writeread(vna, "*OPC?");
        vna.Timeout = oldTimeout;
        break;
    end
    if bitand(stb, 32), break; end
    if toc(t0) > 600, error('ECal not finished after 600 s.'); end
end
writeread(vna, "*ESR?");                            % clears the event status register
err = strtrim(writeread(vna, "SYST:ERR?"));
if ~startsWith(err, "+0") && ~startsWith(err, "0")
    error('ECal failed: %s', err);
end
writeline(vna, "SENS1:CORR:STAT ON");
fprintf('done. Correction ON = %s\n', strtrim(writeread(vna, "SENS1:CORR:STAT?")));
end

function s2 = measure2x2(vna, numPoints)
% One single sweep, then read S11, S21, S12, S22 as complex vectors.
writeline(vna, "SENS1:SWE:MODE SING");
writeread(vna, "*OPC?");                 % wait for the sweep to finish
s2 = complex(zeros(2, 2, numPoints));
names = ["s11" "s21" "s12" "s22"];
idx   = [1 1; 2 1; 1 2; 2 2];
for k = 1:4
    writeline(vna, sprintf("CALC1:PAR:SEL '%s'", names(k)));
    writeline(vna, "CALC1:DATA? SDATA");
    raw = readbinblock(vna, "double");
    read(vna, 1, "uint8");               % trailing LF after the block
    s2(idx(k,1), idx(k,2), :) = complex(raw(1:2:end), raw(2:2:end));
end
end
