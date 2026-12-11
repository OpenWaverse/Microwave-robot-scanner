function [state, ok, message] = robot_move_to(sp, state, targetMm, cfg, logFcn)
% ROBOT_MOVE_TO  Absolute move to targetMm = [x, y] (mm from the homed 0,
% x,y axes of movingdevice3_0). Same clipping and error handling as
% robot_move.
if nargin < 5, logFcn = []; end
steps = round(double(targetMm(:)') * cfg.step_per_mm) - state.total_steps;
[state, ok, message] = robot_move(sp, state, steps, cfg, logFcn);
end
