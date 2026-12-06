function T = transl(x, y, z)
% minimal RTB transl (homogeneous translation)
  if nargin == 1, v = x(:); else, v = [x; y; z]; end
  T = [eye(3) v; 0 0 0 1];
end
