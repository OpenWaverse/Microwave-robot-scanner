function cfg = robot_config()
% ROBOT_CONFIG  Single place for the robot (Arduino + steppers) settings.
%
%   cfg = robot_config();
%
% Used by mover_robot_manual and, after the homing integration, by
% movingdevice3_0, movingdevice_mesh3_0 and MWI_mesh_panel.
%
% Axes are the x,y axes of movingdevice3_0 (mm). The controller receives
% "-dy,dx" steps:
%   x -> Arduino channel Y (pins 12/13), sensor on A1
%   y -> Arduino channel X (pins 2/3),   sensor on A0, inverted sign
%
% IMPORTANT: limit_mm must match MAX_TRAVEL_STEPS in Controller.cpp
% (index 1 = x = 240 mm, index 0 = y = 200 mm). The firmware enforces its
% own copy of the limits even if this file is changed.

%% Serial connection
cfg.port        = "COM6";   % Arduino Uno (CH340) on this PC
cfg.baud_rate   = 9600;
cfg.terminator  = "LF";
cfg.boot_wait_s = 2;        % the Uno resets when the port is opened

%% Motion
cfg.step_per_mm = 6400;
cfg.step_time_s = 50e-6;    % one step in the firmware (2 x 25 us toggle)

%% Homing (firmware V2, KTP-15-L sensors)
% Direction of each sensor [x, y] (+1 or -1): the robot moves this way
% until it touches the sensor, and that point becomes 0 of the axis.
cfg.home_dir       = [-1, -1];
cfg.home_timeout_s = 300;   % search of up to 400 mm + slow approach

%% Travel limits and park position (mm from the homed 0)
cfg.limit_mm = [240, 200];  % allowed range: 0 .. limit_mm, per axis [x, y]
cfg.park_mm  = [120, 100];  % position reached automatically after homing

%% Scan mounting offset
% Distance from the calibration pointer to the centre of the target
% cylinder, in the device frame [x, y] (mm). They currently coincide.
cfg.scan_offset_mm = [0, 0];

validateConfig(cfg);
end

function validateConfig(cfg)
if any(abs(cfg.home_dir) ~= 1)
    error('robot_config:HomeDir', 'home_dir must contain +1 or -1 for each axis.');
end
if any(cfg.limit_mm <= 0)
    error('robot_config:Limit', 'limit_mm must be positive.');
end
if any(cfg.park_mm < 0 | cfg.park_mm > cfg.limit_mm)
    error('robot_config:Park', 'park_mm must lie between 0 and limit_mm.');
end
end
