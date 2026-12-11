function [sp, identity] = robot_open(cfg, port)
% ROBOT_OPEN  Opens the serial port of the robot controller.
%
%   [sp, identity] = robot_open(cfg)        % port from robot_config
%   [sp, identity] = robot_open(cfg, "COM5")
%
% Waits for the Arduino reset (opening the port resets the Uno, which also
% clears its homing state), discards the boot message and sends "ID?".
% identity is the reply (e.g. "MOVINGDEVICE_V2"), or "" if none arrived.
% Close it with robot_close(sp).
if nargin < 2 || strlength(string(port)) == 0
    port = cfg.port;
end
port = upper(string(port));
available = string(serialportlist("available"));
if ~any(strcmpi(port, available))
    if isempty(available)
        availableText = "(none)";
    else
        availableText = strjoin(available, ", ");
    end
    error('robot:PortUnavailable', ...
        'Port %s is not available (is it open in another program?). Available ports: %s', ...
        port, availableText);
end
try
    sp = serialport(port, cfg.baud_rate, "Timeout", 1);
catch exception
    error('robot:PortOpenFailed', 'Could not open %s: %s', port, exception.message);
end
try
    configureTerminator(sp, cfg.terminator);
    pause(cfg.boot_wait_s);     % the Uno resets and sends "READY"
    robot_flush(sp);
    writeline(sp, "ID?");
    identity = robot_read_reply(sp, 1.5);
    robot_flush(sp);
catch exception
    robot_close(sp);
    rethrow(exception);
end
end
