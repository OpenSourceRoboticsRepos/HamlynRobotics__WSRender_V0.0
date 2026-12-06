function J = jacob0(robot, q)
% Octave shim: forwards to SerialLink.jacob0 (see SerialLink.m)
  J = robot.jacob0(q);
end
