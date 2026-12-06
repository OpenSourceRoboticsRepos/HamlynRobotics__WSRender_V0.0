function p = libpointer(type, value)
% Octave shim for MATLAB libpointer: WSRender only uses it to wrap numeric arrays that are
% later read back with get(p,'value') in Joint_Limitation (only when the joint-limit penalty
% is enabled). Returns the value itself.
  p = value;
end
