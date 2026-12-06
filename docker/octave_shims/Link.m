function L = Link(varargin)
% Minimal Octave port of Peter Corke RTB 10 Link, returned as a struct (kinematics + m, r, I, Jm, G).
% Supports Link('d',..,'a',..,'alpha',..,'theta',..,'offset',..,'qlim',..,'modified'|'standard',
%               'revolute'|'prismatic') and the vector form Link([theta d a alpha sigma offset], ...).
% As in RTB: specifying 'theta' (and not 'd') makes the joint prismatic.
  L = struct('theta',0,'d',0,'a',0,'alpha',0,'sigma',0,'offset',0,'qlim',[],'mdh',0, ...
             'm',[],'r',[],'I',[],'Jm',0,'G',1);
  args = varargin;
  if ~isempty(args) && isnumeric(args{1})
    v = args{1}; args = args(2:end);
    L.theta = v(1); L.d = v(2); L.a = v(3); L.alpha = v(4);
    if numel(v) >= 5, L.sigma = v(5); end
    if numel(v) >= 6, L.offset = v(6); end
  end
  gotTheta = false; gotD = false; forced = '';
  i = 1;
  while i <= numel(args)
    k = args{i};
    switch lower(k)
      case 'modified',  L.mdh = 1; i = i + 1;
      case 'standard',  L.mdh = 0; i = i + 1;
      case 'revolute',  forced = 'R'; i = i + 1;
      case 'prismatic', forced = 'P'; i = i + 1;
      case 'theta', L.theta = args{i+1}; gotTheta = true; i = i + 2;
      case 'd',     L.d = args{i+1}; gotD = true; i = i + 2;
      case {'a','alpha','offset','qlim','sigma'}, L.(lower(k)) = args{i+1}; i = i + 2;
      case {'m','r','jm','g'}, f = struct('m','m','r','r','jm','Jm','g','G'); L.(f.(lower(k))) = args{i+1}; i = i + 2;
      case 'i', L.I = args{i+1}; i = i + 2;
      otherwise, i = i + 2;   % friction parameters (B, Tc) ignored (zero at qd = 0)
    end
  end
  if gotTheta && ~gotD, L.sigma = 1; end
  if strcmp(forced,'R'), L.sigma = 0; elseif strcmp(forced,'P'), L.sigma = 1; end
end
