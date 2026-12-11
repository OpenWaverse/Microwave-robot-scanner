function robot_close(sp)
% ROBOT_CLOSE  Closes the robot serial port without raising errors.
try
    if ~isempty(sp) && isvalid(sp), delete(sp); end
catch
end
end
