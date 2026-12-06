classdef SerialLink
% Minimal Octave port of Peter Corke's Robotics Toolbox 10 SerialLink: kinematics only
% (fkine incl. per-link frames, jacob0, inertia, qlim, name, base, tool). Standard and modified DH.
% Written for the WSRender replication because RTB 10's classdef code (matlab.mixin.Copyable,
% classdef object arrays, SE3) does not run under GNU Octave.
  properties
    links = [];
    name = 'robot';
    base = eye(4);
    tool = eye(4);
    manufacturer = '';
    comment = '';
    dh = zeros(0, 7);   % cached [theta d a alpha sigma offset mdh] per link
  end
  properties (Dependent)
    n
    qlim
  end
  methods
    function r = SerialLink(L, varargin)
      if nargin == 0, return; end
      if isa(L, 'SerialLink'), r = L; return; end
      r.links = L(:).';
      r.dh = [[L.theta]' [L.d]' [L.a]' [L.alpha]' [L.sigma]' [L.offset]' [L.mdh]'];
      i = 1;
      while i <= numel(varargin)
        switch lower(varargin{i})
          case 'name', r.name = varargin{i+1};
          case 'base', r.base = varargin{i+1};
          case 'tool', r.tool = varargin{i+1};
          case 'manufacturer', r.manufacturer = varargin{i+1};
          case 'comment', r.comment = varargin{i+1};
        end
        i = i + 2;
      end
    end
    function v = get.n(r)
      v = numel(r.links);
    end
    function v = get.qlim(r)
      v = zeros(r.n, 2);
      for i = 1:r.n
        if isempty(r.links(i).qlim)
          if r.links(i).sigma == 0, v(i,:) = [-pi pi]; else, v(i,:) = [-Inf Inf]; end
        else
          v(i,:) = r.links(i).qlim;
        end
      end
    end
    function r = set.qlim(r, v)
      for i = 1:size(v,1), r.links(i).qlim = v(i,:); end
    end
    function [Tout, all] = fkine(r, q)
      % returns struct with field .T (like RTB's SE3), and per-link frames all(i).T
      [T, F] = SerialLink.chain(r.dh, r.base, q);
      Tout = struct('T', T * r.tool);
      if nargout > 1
        all = struct('T', F);
        all(end).T = all(end).T * r.tool;
      end
    end
    function J = jacob0(r, q)
      % geometric Jacobian in the base frame (6 x n), [v; w], as RTB jacob0
      dh = r.dh; n = size(dh, 1);
      [T, F, Z] = SerialLink.chain(dh, r.base, q);
      Te = T * r.tool; pe = Te(1:3,4);
      J = zeros(6, n);
      for i = 1:n
        z = Z{i}(1:3,3); o = Z{i}(1:3,4);
        if dh(i,5) == 0
          J(:,i) = [cross(z, pe - o); z];
        else
          J(:,i) = [z; 0; 0; 0];
        end
      end
    end
    function M = inertia(r, q)
      % joint-space inertia matrix at q, equal to RTB's rne-based inertia():
      % M = sum_i m_i Jv_ci' Jv_ci + Jw_i' R_i I_i R_i' Jw_i  + diag(G^2 Jm)  (armature)
      dh = r.dh; n = size(dh, 1); L = r.links;
      [~, F, Z] = SerialLink.chain(dh, r.base, q);
      M = zeros(n);
      for i = 1:n
        if isempty(L(i).m), error('SerialLink (Octave shim): dynamic parameters not set in link %d', i); end
        Ri = F{i}(1:3,1:3); c = F{i}(1:3,4) + Ri * L(i).r(:);
        Jv = zeros(3, n); Jw = zeros(3, n);
        for j = 1:i
          z = Z{j}(1:3,3); o = Z{j}(1:3,4);
          if dh(j,5) == 0
            Jv(:,j) = cross(z, c - o); Jw(:,j) = z;
          else
            Jv(:,j) = z;
          end
        end
        Ii = SerialLink.inertia3(L(i).I);
        M = M + L(i).m * (Jv' * Jv) + Jw' * (Ri * Ii * Ri') * Jw;
        M(i,i) = M(i,i) + L(i).G^2 * L(i).Jm;
      end
    end
  end
  methods (Static)
    function I = inertia3(v)
      if isequal(size(v), [3 3]), I = v;
      elseif numel(v) == 3, I = diag(v);
      elseif numel(v) == 6, I = [v(1) v(4) v(6); v(4) v(2) v(5); v(6) v(5) v(3)];
      else, I = zeros(3); end
    end
    function [T, F, Z] = chain(dh, base, q)
      % T: end frame; F: cell of link frames {T_0^1..T_0^n}; Z: frame whose z-axis is joint i axis
      n = size(dh, 1); T = base; F = cell(1, n); Z = cell(1, n);
      for i = 1:n
        if dh(i,5) == 0
          th = q(i) + dh(i,6); d = dh(i,2);
        else
          th = dh(i,1); d = q(i) + dh(i,6);
        end
        ct = cos(th); st = sin(th); ca = cos(dh(i,4)); sa = sin(dh(i,4)); a = dh(i,3);
        if dh(i,7)
          % Craig: Rx(alpha) Tx(a) Rz(theta) Tz(d)
          A = [ct, -st, 0, a; st*ca, ct*ca, -sa, -sa*d; st*sa, ct*sa, ca, ca*d; 0 0 0 1];
          T = T * A; Z{i} = T;
        else
          % standard: Rz(theta) Tz(d) Tx(a) Rx(alpha)
          A = [ct, -st*ca, st*sa, a*ct; st, ct*ca, -ct*sa, a*st; 0, sa, ca, d; 0 0 0 1];
          Z{i} = T; T = T * A;
        end
        F{i} = T;
      end
    end
  end
end
