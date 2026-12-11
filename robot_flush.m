function robot_flush(sp)
% ROBOT_FLUSH  Discards pending serial data. Objects without flush (for
% example the test double TestMovingController) are left untouched.
try
    flush(sp);
catch
end
end
