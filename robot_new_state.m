function state = robot_new_state(cfg)
% ROBOT_NEW_STATE  Position bookkeeping of the robot, in the x,y axes of
% movingdevice3_0.
%   total_steps : steps moved [x, y] (from the homed 0 once homed)
%   homed       : [x, y] true once that axis has been homed
%   home_dir    : [x, y] direction (+1/-1) of the sensor used for homing
state.total_steps = [0, 0];
state.homed = [false, false];
state.home_dir = cfg.home_dir;
end
