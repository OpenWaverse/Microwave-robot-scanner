function [state, ok, message] = robot_home_axis(sp, state, axisIndex, direction, cfg)
% ROBOT_HOME_AXIS  Homes one axis (1 = x, 2 = y). direction (+1/-1) is the
% direction towards the sensor, in the x,y axes of movingdevice3_0. On
% success that axis is at 0 and limited to 0..cfg.limit_mm.
%
% Mapping to the Arduino channels, as for moves:
%   x -> channel Y (same sign), y -> channel X (inverted sign)
if axisIndex == 1
    channel = 'Y'; arduinoPositive = direction > 0;
else
    channel = 'X'; arduinoPositive = direction < 0;
end
signChar = '-';
if arduinoPositive, signChar = '+'; end
command = sprintf('H%c%c', channel, signChar);
state.homed(axisIndex) = false;
try
    robot_flush(sp);
    writeline(sp, command);
    robot_wait_done(sp, cfg.home_timeout_s);
    state.total_steps(axisIndex) = 0;
    state.homed(axisIndex) = true;
    state.home_dir(axisIndex) = direction;
    ok = true;
    message = "";
catch exception
    ok = false;
    message = string(exception.message);
end
end
