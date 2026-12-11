function robot_wait_done(sp, timeoutS)
% ROBOT_WAIT_DONE  Waits for "RECEIVED" and then "DONE" from the controller.
% Any other line (e.g. "ERROR: OUT_OF_RANGE X") raises robot:Protocol with
% that line in the message; no reply in time raises robot:Timeout.
accepted = false;
buffer = '';
started = tic;
while toc(started) < timeoutS
    pause(0.01);
    if sp.NumBytesAvailable == 0, continue; end
    buffer = [buffer, char(read(sp, sp.NumBytesAvailable, 'uint8'))]; %#ok<AGROW>
    boundary = find(buffer == newline, 1);
    while ~isempty(boundary)
        reply = string(strtrim(buffer(1:boundary-1)));
        buffer = buffer(boundary+1:end);
        if reply == "RECEIVED" && ~accepted
            accepted = true;
        elseif reply == "DONE" && accepted
            return;
        elseif reply ~= ""
            error('robot:Protocol', 'Unexpected reply from the Arduino: %s', reply);
        end
        boundary = find(buffer == newline, 1);
    end
end
if accepted
    error('robot:Timeout', 'The Arduino received the command but did not reply DONE in time.');
else
    error('robot:Timeout', 'The Arduino did not acknowledge the command (no RECEIVED).');
end
end
