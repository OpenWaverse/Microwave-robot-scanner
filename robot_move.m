function [state, ok, message] = robot_move(sp, state, steps, cfg, logFcn)
% ROBOT_MOVE  Relative move of [dx, dy] steps (x,y axes of movingdevice3_0).
%
% On homed axes the target is clipped to 0..cfg.limit_mm, so the robot
% moves up to the limit and stops there. The command is sent as "-dy,dx",
% as in movingdevice3_0. state.total_steps is updated only after "DONE".
%
% ok = false with a message on failure. If the firmware rejected the move
% (OUT_OF_RANGE) nothing moved and the position stays valid; for any other
% failure the position is unknown and both axes are marked as not homed.
if nargin < 5 || isempty(logFcn), logFcn = @(text) fprintf('%s\n', text); end
names = 'xy';
stepPerMm = cfg.step_per_mm;
limitSteps = round(cfg.limit_mm * stepPerMm);
steps = round(double(steps(:)'));
target = state.total_steps + steps;
away = -state.home_dir .* target;            % distance from the sensor (steps)
outside = state.homed & (away < 0 | away > limitSteps);
for axisIndex = find(outside)
    clampedAway = min(max(away(axisIndex), 0), limitSteps(axisIndex));
    requested = target(axisIndex);
    target(axisIndex) = -state.home_dir(axisIndex) * clampedAway;
    logFcn(sprintf('Limit: %s = %.4f mm clipped to %s = %.4f mm.', names(axisIndex), ...
        requested/stepPerMm, names(axisIndex), target(axisIndex)/stepPerMm));
end
steps = target - state.total_steps;
ok = true;
message = "";
if all(steps == 0)
    message = "Nothing to move.";
    logFcn(char(message));
    return;
end
if any(abs(steps) > double(intmax('int32')))
    ok = false;
    message = "Displacement out of range.";
    logFcn(char(message));
    return;
end

% Expected time: both axes start together, the longest one rules.
timeoutS = max(abs(steps)) * cfg.step_time_s * 1.5 + 10;
logFcn(sprintf('Moving x = %.4f mm, y = %.4f mm, ~%.1f s...', ...
    steps(1)/stepPerMm, steps(2)/stepPerMm, max(abs(steps))*cfg.step_time_s));
try
    robot_flush(sp);
    writeline(sp, sprintf('%d,%d', -steps(2), steps(1)));
    robot_wait_done(sp, timeoutS);
    state.total_steps = target;
catch exception
    ok = false;
    message = string(exception.message);
    if contains(message, "OUT_OF_RANGE")
        message = "The Arduino rejected the move (out of limits): " + message;
    else
        state.homed = [false, false];
        message = message + " The position is no longer reliable: home again.";
    end
    logFcn(char(message));
end
end
