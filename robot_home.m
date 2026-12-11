function [state, ok, message] = robot_home(sp, state, cfg, logFcn)
% ROBOT_HOME  Homes x and then y (directions cfg.home_dir) and moves the
% robot to cfg.park_mm. logFcn(text) receives progress messages
% (default: print to the Command Window).
if nargin < 4 || isempty(logFcn), logFcn = @(text) fprintf('%s\n', text); end
names = 'xy';
for axisIndex = 1:2
    direction = cfg.home_dir(axisIndex);
    logFcn(sprintf('Homing axis %s towards %+d. May take up to %d s...', ...
        names(axisIndex), direction, cfg.home_timeout_s));
    [state, ok, message] = robot_home_axis(sp, state, axisIndex, direction, cfg);
    if ~ok
        message = sprintf('Homing of axis %s failed: %s', names(axisIndex), message);
        logFcn(message);
        return;
    end
    logFcn(sprintf('Axis %s at the sensor: now %s = 0.', names(axisIndex), names(axisIndex)));
end
logFcn(sprintf('Going to the park position x = %g mm, y = %g mm...', cfg.park_mm));
[state, ok, message] = robot_move_to(sp, state, cfg.park_mm, cfg, logFcn);
end
