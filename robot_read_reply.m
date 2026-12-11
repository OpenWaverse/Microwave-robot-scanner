function reply = robot_read_reply(sp, timeoutS)
% ROBOT_READ_REPLY  Reads one reply line from the controller, or "" if
% nothing arrives within timeoutS seconds.
reply = "";
buffer = '';
started = tic;
while toc(started) < timeoutS
    pause(0.01);
    if sp.NumBytesAvailable > 0
        buffer = [buffer, char(read(sp, sp.NumBytesAvailable, 'uint8'))]; %#ok<AGROW>
        boundary = find(buffer == newline, 1);
        if ~isempty(boundary)
            reply = string(strtrim(buffer(1:boundary-1)));
            return;
        end
    end
end
end
